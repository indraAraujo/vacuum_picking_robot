#!/usr/bin/env python3
"""
behaviour_server: o orquestrador do robô
----------------------------------------
Decide o que o robô está fazendo e publica em /myRobot/behaviour/mode, que
todos os nós ouvem. O lifecycle_manager só configura e ativa os nós; o
comportamento é daqui.

Estados (Mode)
--------------
- CLEANING: limpando. Sub-estados em /myRobot/behaviour/cleaning_state:
    VACUUMING  aspirando o chão (cleaning_server, varredura em faixas);
    PICKING    viu uma banana (Kinect -> vision -> picker): grava a pose e
               o picker vai pegá-la com a garra;
    DELIVERING o picker leva a banana segura até o cesto;
    RETURNING  o Nav2 traz o robô de volta à pose gravada, e a varredura
               continua.
  A limpeza acaba quando a cobertura do chão (coverage_tracker) passa de
  ``coverage_goal``: o robô fica IDLE onde terminou.
- AUTODOCKING / CHARGING (com UNDOCKING na saída): bateria abaixo de
  ``dock_battery_threshold``, checkbox DOCKING da cena ou "volta para a base".
  O autodocking_server grava a pose, encaixa, e depois da carga volta à pose;
  então o robô retoma o que fazia.
- LISTENING: ouviu a palavra de ativação ("aspirador") no microfone. Para e
  espera o comando por até ``listen_timeout`` s. Sem comando, retoma o que
  fazia.
- NAVIGATING: indo a um ponto comandado por voz ("vai para a cozinha",
  "mapear"). Ao chegar, volta à pose de antes do comando e retoma o que
  fazia.
- IDLE: parado até novas instruções.

Como o estado é montado
-----------------------
O robô tem uma **atividade** (limpar, navegar ou ficar ocioso), e duas coisas
podem interrompê-la por cima: o ciclo da base (AUTODOCKING, CHARGING,
UNDOCKING) e a escuta (LISTENING). O modo publicado é, nesta ordem: a fase do
ciclo da base, se houver; LISTENING, se estiver ouvindo; senão, a atividade.
Quando a interrupção acaba, a atividade continua de onde estava.

Enquanto o picker pega ou entrega uma banana, nada o interrompe: a bateria
baixa e a palavra de ativação esperam ele terminar, e um comando de voz que
chegue nessa hora fica na fila ("parar" e "pausar" valem na hora).

Comandos de voz (human_interaction, /myRobot/voice/command)
-----------------------------------------------------------
    ir_para <cômodo>   NAVIGATING até o cômodo, volta, retoma
    mapear             NAVIGATING por todos os cômodos, volta, retoma
    voltar_base        AUTODOCKING (carrega e retoma)
    limpar_tudo        limpeza nova da casa toda
    limpar_aqui        limpeza nova do cômodo onde está
    limpar_local <c.>  NAVIGATING até o cômodo e limpeza nova só dele
    parar              IDLE (a bateria baixa não tira dele)
    pausar/continuar   IDLE guardando a atividade / retoma a atividade
    status, ajuda      só no log

Serviço /myRobot/start_stop: "start" começa a limpeza, "stop" deixa IDLE.
"""
import json
import math
import threading
import time
import unicodedata

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import Node as LifecycleNode
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, Empty, Float32, Float32MultiArray, Int32, String
from std_srvs.srv import Trigger
import tf2_ros
from vacuum_cleaner_interfaces.srv import StartStop

from human_interaction import commands, rooms

from .modes import CleaningState, Mode

#: Comandos que valem mesmo com o robô ocupado (pegando banana, na base).
URGENT = ('parar', 'pausar')


def normalize(text):
    """Minúsculas e sem acentos: 'Robô' -> 'robo'."""
    text = unicodedata.normalize('NFKD', text.lower())
    return ''.join(c for c in text if not unicodedata.combining(c))


class Activity:
    """O que o robô está fazendo, por baixo das interrupções."""

    def __init__(self, kind, **kw):
        self.kind = kind                      # Mode.CLEANING, NAVIGATING ou IDLE
        self.area = kw.get('area')            # Room (limpar só um cômodo) ou None
        self.fresh = kw.get('fresh', False)   # limpeza nova: zera a cobertura
        self.hold = kw.get('hold', False)     # IDLE pedido: bateria não tira dele
        self.queue = list(kw.get('queue', ()))  # NAVIGATING: [(nome, x, y, yaw)]
        self.after = kw.get('after')          # NAVIGATING: atividade ao terminar
        self.back = kw.get('back')            # NAVIGATING: pose para voltar antes

    def __repr__(self):
        if self.kind == Mode.NAVIGATING:
            return 'NAVIGATING(' + ', '.join(q[0] for q in self.queue) + ')'
        if self.kind == Mode.CLEANING and self.area is not None:
            return f'CLEANING({self.area.name})'
        return self.kind.value


class BehaviourManager(LifecycleNode):
    def __init__(self):
        super().__init__('behaviour_server')
        p = lambda n, d: self.declare_parameter(n, d).value  # noqa: E731
        self._dock_threshold = float(p('dock_battery_threshold', 0.90))
        self._coverage_goal = float(p('coverage_goal', 0.90))
        self._listen_timeout = float(p('listen_timeout', 10.0))
        self._wake_word = normalize(p('wake_word', 'aspirador'))
        self._autostart = bool(p('autostart_cleaning', True))

        self._battery = 1.0
        self._coverage = 0.0
        self._candidates = 0
        self._docked = False
        # Atividade e interrupções.
        self._activity = Activity(Mode.IDLE)
        self._paused = None             # atividade guardada pelo "pausar"
        self._dock_phase = None         # None, AUTODOCKING, CHARGING ou UNDOCKING
        self._listen_until = None       # fim da escuta (relógio de parede)
        self._sub = CleaningState.VACUUMING
        self._pick_pose = None          # onde estava ao ver a banana
        self._pending = None            # comando de voz que esperou o picker
        self._last_mode = None
        self._last_sub = None
        self._started = False
        # Nav2 (NAVIGATING e RETURNING).
        self._goal = None
        self._goal_seq = 0

        self._mode_pub = None
        self._start_stop_srv = None
        self._tick_timer = None
        self._status_timer = None
        self._shutdown_event = threading.Event()
        self._shutdown_deadline = None

    # =====================================================================
    #  Lifecycle
    # =====================================================================
    def on_configure(self, _):
        qos = QoSProfile(depth=1)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(BatteryState, '/myRobot/battery_state', self._on_batt, qos)
        self.create_subscription(String, '/myRobot/docking/status', self._on_dock_status, 10)
        self.create_subscription(Bool, '/myRobot/docking/request', self._on_dock_request, 10)
        self.create_subscription(Float32, '/myRobot/cleaning/coverage', self._on_coverage, 10)
        self.create_subscription(Int32, '/picking/candidates', self._on_candidates, 10)
        self.create_subscription(String, '/picking/phase', self._on_pick_phase, latched)
        self.create_subscription(String, '/picking/result', self._on_pick_result, 10)
        self.create_subscription(String, '/myRobot/voice/partial', self._on_speech, 10)
        self.create_subscription(String, '/myRobot/voice/transcript', self._on_speech, 10)
        self.create_subscription(String, '/myRobot/voice/command', self._on_voice_command, 10)

        self._mode_pub = self.create_publisher(String, '/myRobot/behaviour/mode', qos)
        self._sub_pub = self.create_publisher(String, '/myRobot/behaviour/cleaning_state', qos)
        self._area_pub = self.create_publisher(Float32MultiArray, '/myRobot/cleaning/area', latched)
        self._reset_pub = self.create_publisher(Empty, '/myRobot/cleaning/coverage_reset', 10)
        self._start_stop_srv = self.create_service(
            StartStop, '/myRobot/start_stop', self._on_start_stop)
        self._pick_cli = self.create_client(Trigger, '/picking/pick_one')
        self._pick_stop_cli = self.create_client(Trigger, '/picking/stop')
        self._nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._tf = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf, self)

        self._tick_timer = self.create_timer(0.2, self._tick)
        self._status_timer = self.create_timer(5.0, self._log_status)
        self.get_logger().info(
            f'orquestrador pronto: autodocking abaixo de {self._dock_threshold * 100:.0f}% '
            f'de bateria, limpeza termina com {self._coverage_goal * 100:.0f}% do chão, '
            f'palavra de ativação "{self._wake_word}"')
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, _):
        for timer in (self._tick_timer, self._status_timer):
            if timer is not None and timer.is_canceled():
                timer.reset()
        self.get_logger().info('behaviour activated')
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, _):
        self._cancel_timers()
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, _):
        self._cancel_timers()
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, _):
        self._cancel_timers()
        self._shutdown_event.set()
        self._shutdown_deadline = time.monotonic() + 2.0
        return TransitionCallbackReturn.SUCCESS

    def _cancel_timers(self):
        for timer in (self._tick_timer, self._status_timer):
            if timer is not None and not timer.is_canceled():
                timer.cancel()

    def should_exit(self):
        return (self._shutdown_event.is_set() and self._shutdown_deadline is not None
                and time.monotonic() >= self._shutdown_deadline)

    # =====================================================================
    #  Estado publicado
    # =====================================================================
    def mode(self):
        if self._dock_phase is not None:
            return self._dock_phase
        if self._listen_until is not None:
            return Mode.LISTENING
        return self._activity.kind

    def busy_picking(self):
        return (self._activity.kind == Mode.CLEANING and self._dock_phase is None
                and self._sub in (CleaningState.PICKING, CleaningState.DELIVERING))

    def _publish(self):
        mode = self.mode()
        sub = self._sub if mode == Mode.CLEANING else CleaningState.NONE
        if mode != self._last_mode or sub != self._last_sub:
            detalhe = f' / {sub.value}' if mode == Mode.CLEANING else ''
            self.get_logger().info(
                f'estado: {self._last_mode.value if self._last_mode else "-"} -> '
                f'{mode.value}{detalhe} (atividade {self._activity})')
            self._last_mode, self._last_sub = mode, sub
        self._mode_pub.publish(String(data=mode.value))
        self._sub_pub.publish(String(data=sub.value))

    def _log_status(self):
        self.get_logger().info(
            f'bateria {self._battery * 100:.0f}% | modo {self.mode().value} | '
            f'atividade {self._activity} | limpeza {self._sub.value} | '
            f'cobertura {self._coverage * 100:.0f}% | bananas vistas {self._candidates}')

    # =====================================================================
    #  Atividades
    # =====================================================================
    def set_activity(self, activity, reason):
        """Troca a atividade (cancela o Nav2 da anterior) e a põe em marcha."""
        self.cancel_nav()
        if self.busy_picking():
            # O picker solta a banana e ergue o braço; a varredura recomeça
            # dali quando a limpeza voltar.
            self.call(self._pick_stop_cli)
            self._sub = CleaningState.VACUUMING
        elif self._sub == CleaningState.RETURNING and activity.kind == Mode.CLEANING:
            self._sub = CleaningState.VACUUMING
        self._activity = activity
        self.get_logger().info(f'atividade: {activity} ({reason})')
        self.start_activity()

    def start_activity(self):
        """Põe a atividade atual em marcha (no começo ou ao retomar)."""
        a = self._activity
        if a.kind == Mode.CLEANING:
            if a.fresh:
                a.fresh = False
                self._sub = CleaningState.VACUUMING
                self._coverage = 0.0
                flat = a.area.area_flat if a.area is not None else []
                self._area_pub.publish(Float32MultiArray(data=[float(v) for v in flat]))
                self._reset_pub.publish(Empty())
            if self._sub == CleaningState.RETURNING:
                self.go_back_to_pick_pose()
        elif a.kind == Mode.NAVIGATING:
            self.next_waypoint()

    def resume(self, reason):
        """Fim de uma interrupção: a atividade continua de onde parou."""
        self.get_logger().info(f'retomando {self._activity} ({reason})')
        self.start_activity()
        if self._pending is not None and not self.busy_picking():
            pendente, self._pending = self._pending, None
            self.handle_command(*pendente)

    def finish_cleaning(self):
        self.get_logger().info(
            f'limpeza terminada: {self._coverage * 100:.0f}% do chão coberto')
        self._area_pub.publish(Float32MultiArray(data=[]))
        self.set_activity(Activity(Mode.IDLE), 'limpeza terminada')

    # =====================================================================
    #  Regras (a cada 0,2 s)
    # =====================================================================
    def _tick(self):
        if not self._started:
            self._started = True
            if self._autostart:
                self.set_activity(Activity(Mode.CLEANING, fresh=True), 'simulação começou')

        agora = time.monotonic()
        if self._listen_until is not None and agora > self._listen_until:
            self._listen_until = None
            self.resume('nenhum comando depois da palavra de ativação')

        a = self._activity
        livre = self._dock_phase is None and self._listen_until is None
        if (livre and self._battery < self._dock_threshold and not self.busy_picking()
                and not (a.kind == Mode.IDLE and a.hold)):
            self.start_docking(f'bateria {self._battery * 100:.1f}% < '
                               f'{self._dock_threshold * 100:.0f}%')
        elif livre and a.kind == Mode.CLEANING and self._sub == CleaningState.VACUUMING:
            if self._coverage >= self._coverage_goal:
                self.finish_cleaning()
            elif self._candidates > 0 and self._pick_cli.service_is_ready():
                self.start_picking()
        self._publish()

    # =====================================================================
    #  Base: autodocking e carga
    # =====================================================================
    def start_docking(self, reason):
        self.cancel_nav()
        self._listen_until = None
        self._dock_phase = Mode.AUTODOCKING
        self.get_logger().info(f'indo para a base: {reason}')

    def _on_batt(self, msg):
        self._battery = float(msg.percentage)
        if self._dock_phase == Mode.CHARGING and self._battery >= 0.999:
            self._dock_phase = Mode.UNDOCKING
            self.get_logger().info('bateria cheia: saindo da base')

    def _on_dock_status(self, msg):
        # docked / undocked / undock_failed (autodocking_server)
        if msg.data == 'docked':
            self._docked = True
            if self._dock_phase == Mode.AUTODOCKING:
                self._dock_phase = Mode.CHARGING
        elif msg.data in ('undocked', 'undock_failed'):
            self._docked = False
            if self._dock_phase == Mode.UNDOCKING:
                self._dock_phase = None
                self.resume('de volta à pose de antes da base')

    def _on_dock_request(self, msg):
        """Checkbox DOCKING da cena: marcado vai à base; desmarcado antes de
        encaixar desiste e fica IDLE."""
        if msg.data:
            if self._dock_phase is None and not self.busy_picking():
                self.start_docking('checkbox DOCKING da cena')
        elif self._dock_phase == Mode.AUTODOCKING:
            self._dock_phase = None
            self.set_activity(Activity(Mode.IDLE, hold=True), 'checkbox DOCKING desmarcado')

    # =====================================================================
    #  Limpeza: bananas e cobertura
    # =====================================================================
    def _on_coverage(self, msg):
        self._coverage = float(msg.data)

    def _on_candidates(self, msg):
        self._candidates = int(msg.data)

    def start_picking(self):
        self._pick_pose = self.robot_pose()
        if self._pick_pose is None:
            return
        self._sub = CleaningState.PICKING
        x, y, yaw = self._pick_pose
        self.get_logger().info(
            f'banana à vista: guardo a pose ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°) '
            'e vou pegá-la')
        self.call(self._pick_cli)

    def _on_pick_phase(self, msg):
        if msg.data == 'delivering' and self._sub == CleaningState.PICKING:
            self._sub = CleaningState.DELIVERING

    def _on_pick_result(self, msg):
        if self._sub not in (CleaningState.PICKING, CleaningState.DELIVERING):
            return
        self.get_logger().info(f'banana: {msg.data}')
        if msg.data == 'none' or self._pick_pose is None:
            self._sub = CleaningState.VACUUMING
        else:
            self._sub = CleaningState.RETURNING
            if self._dock_phase is None and self._listen_until is None:
                self.go_back_to_pick_pose()
        if self._pending is not None:
            pendente, self._pending = self._pending, None
            self.handle_command(*pendente)

    def go_back_to_pick_pose(self):
        x, y, yaw = self._pick_pose
        self.get_logger().info(f'voltando para onde vi a banana ({x:.2f}, {y:.2f})')

        def chegou(ok):
            if self._sub != CleaningState.RETURNING:
                return
            if not ok:
                self.get_logger().warn('não consegui voltar; continuo a varredura daqui')
            self._sub = CleaningState.VACUUMING
        self.send_nav(x, y, yaw, chegou)

    # =====================================================================
    #  Navegação comandada
    # =====================================================================
    def next_waypoint(self):
        a = self._activity
        if a.queue:
            nome, x, y, yaw = a.queue[0]
            self.get_logger().info(f'indo para {nome} ({x:.2f}, {y:.2f})')

            def chegou(ok):
                if self._activity is not a:
                    return
                if not ok:
                    self.get_logger().warn(f'não consegui chegar em {nome}; sigo em frente')
                a.queue.pop(0)
                self.next_waypoint()
            self.send_nav(x, y, yaw, chegou)
            return
        if a.back is not None:
            x, y, yaw = a.back
            a.back = None
            a.queue = [('a pose de antes do comando', x, y, yaw)]
            self.next_waypoint()
            return
        depois = a.after or Activity(Mode.IDLE)
        self._activity = depois
        self.get_logger().info(f'comando cumprido: retomando {depois}')
        self.start_activity()

    def send_nav(self, x, y, yaw, done):
        self.cancel_nav()
        self._goal_seq += 1
        seq = self._goal_seq
        if not self._nav.server_is_ready():
            self.get_logger().warn('Nav2 ainda não está pronto; tento de novo em 2 s')
            timer = None

            def again():
                timer.cancel()
                if seq == self._goal_seq:
                    self.send_nav(x, y, yaw, done)
            timer = self.create_timer(2.0, again)
            return
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        def aceito(fut):
            handle = fut.result()
            if seq != self._goal_seq:
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            if not handle.accepted:
                done(False)
                return
            self._goal = handle
            handle.get_result_async().add_done_callback(terminou)

        def terminou(fut):
            if seq != self._goal_seq:
                return
            self._goal = None
            done(fut.result().status == 4)      # SUCCEEDED
        self._nav.send_goal_async(goal).add_done_callback(aceito)

    def cancel_nav(self):
        self._goal_seq += 1
        if self._goal is not None:
            self._goal.cancel_goal_async()
            self._goal = None

    # =====================================================================
    #  Voz
    # =====================================================================
    def _on_speech(self, msg):
        """Palavra de ativação no que o microfone está ouvindo: LISTENING."""
        if self._wake_word not in normalize(msg.data).split():
            return
        if self._listen_until is not None:
            self._listen_until = time.monotonic() + self._listen_timeout
            return
        if self._dock_phase is not None or self.busy_picking():
            return              # o comando, se vier, espera (ver handle_command)
        self.cancel_nav()
        self._listen_until = time.monotonic() + self._listen_timeout
        self.get_logger().info(f'ouvi "{self._wake_word}": parado, esperando o comando')

    def _on_voice_command(self, msg):
        try:
            comando = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warn(f'comando ilegível: {msg.data!r}')
            return
        intent = comando.get('intent')
        local = (comando.get('args') or {}).get('local')
        self.get_logger().info(f'comando de voz: {intent}' + (f' {local}' if local else ''))
        ocupado = self._dock_phase is not None or self.busy_picking()
        if ocupado and intent not in URGENT:
            self._pending = (intent, local)
            self.get_logger().info('ocupado agora: faço depois')
            return
        escutando = self._listen_until is not None
        self._listen_until = None
        if not self.handle_command(intent, local) and escutando:
            self.resume('comando sem efeito')

    def handle_command(self, intent, local):
        """Executa um comando; devolve se mudou a atividade."""
        a = self._activity
        if intent == 'parar':
            if self._dock_phase is not None:
                self._dock_phase = None
            self._paused = None
            self.set_activity(Activity(Mode.IDLE, hold=True), 'comando: parar')
            return True
        if intent == 'pausar':
            if self._dock_phase is not None:
                self._dock_phase = None
            self._paused = a
            self.set_activity(Activity(Mode.IDLE, hold=True), 'comando: pausar')
            return True
        if intent == 'continuar':
            if self._paused is None:
                self.get_logger().info('continuar: nada pausado')
                return False
            pausada, self._paused = self._paused, None
            self.set_activity(pausada, 'comando: continuar')
            return True
        if intent == 'voltar_base':
            self.start_docking('comando: voltar para a base')
            return True
        if intent in ('ir_para', 'mapear', 'limpar_local'):
            return self.command_navigation(intent, local)
        if intent == 'limpar_tudo':
            self.set_activity(Activity(Mode.CLEANING, fresh=True), 'comando: limpar tudo')
            return True
        if intent == 'limpar_aqui':
            pose = self.robot_pose()
            nome = rooms.room_at(*pose[:2]) if pose else None
            room = rooms.BY_NAME.get(nome) if nome else None
            self.set_activity(Activity(Mode.CLEANING, fresh=True, area=room),
                              f'comando: limpar aqui ({nome or "fora dos cômodos"})')
            return True
        if intent == 'status':
            self._log_status()
        elif intent == 'ajuda':
            for linha in commands.help_lines():
                self.get_logger().info(linha)
        else:
            self.get_logger().info(f'{intent}: entendi, mas não muda o que faço')
        return False

    def command_navigation(self, intent, local):
        a = self._activity
        if intent == 'mapear':
            destinos = list(rooms.ROOMS)
        else:
            if local == 'casa toda':
                return self.handle_command('limpar_tudo', None)
            room = rooms.BY_NAME.get(local) if local else None
            if room is None:
                self.get_logger().warn(
                    f'"{local}" não é um cômodo desta casa: ' + ', '.join(rooms.room_names()))
                return False
            destinos = [room]
        pose = self.robot_pose()
        fila = []
        de = pose[:2] if pose else (0.0, 0.0)
        for room in destinos:
            x, y = room.goal
            fila.append((room.name, x, y, rooms.heading(de, (x, y))))
            de = (x, y)
        if intent == 'limpar_local':
            nova = Activity(Mode.NAVIGATING, queue=fila,
                            after=Activity(Mode.CLEANING, fresh=True, area=destinos[0]))
        else:
            # Já navegando: troca o destino, mas volta à mesma pose e retoma o
            # mesmo de antes.
            if a.kind == Mode.NAVIGATING:
                depois, volta = a.after, a.back
            else:
                depois, volta = a, pose
            nova = Activity(Mode.NAVIGATING, queue=fila, after=depois, back=volta)
        self.set_activity(nova, f'comando: {intent} {local or ""}'.strip())
        return True

    # =====================================================================
    #  Serviço start/stop
    # =====================================================================
    def _on_start_stop(self, req, resp):
        cmd = (req.command or '').strip().lower()
        if cmd == 'start':
            self.set_activity(Activity(Mode.CLEANING, fresh=True), 'start')
        elif cmd == 'stop':
            self.set_activity(Activity(Mode.IDLE, hold=True), 'stop')
        else:
            resp.accepted = False
            resp.message = 'Use "start" or "stop".'
            return resp
        resp.accepted = True
        resp.message = f'Command {cmd} accepted.'
        return resp

    # =====================================================================
    #  Utilidades
    # =====================================================================
    def robot_pose(self):
        try:
            t = self._tf.lookup_transform('map', 'base_link', Time())
        except tf2_ros.TransformException:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def call(self, client):
        if client.service_is_ready():
            client.call_async(Trigger.Request())
        else:
            self.get_logger().warn(f'serviço {client.srv_name} indisponível')


def main():
    rclpy.init()
    node = BehaviourManager()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
            if node.should_exit():
                break
    except KeyboardInterrupt:
        node.get_logger().info('Keyboard interrupt received, shutting down early')
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
