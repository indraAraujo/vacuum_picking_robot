#!/usr/bin/env python3
import math, random
import threading
import time

import rclpy
import tf2_ros
from rclpy.lifecycle import Node as LifecycleNode
from rclpy.lifecycle import State, TransitionCallbackReturn
from rclpy.qos import QoSProfile
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Bool, Float32, String
from sensor_msgs.msg import BatteryState, LaserScan, Range
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist, TransformStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from std_srvs.srv import SetBool
from rclpy.time import Time
from .modes import MODE_CODES, Mode
from . import proximity
from . import vision_scan
from coppeliasim_zmqremoteapi_client import *

WHEEL_BASE = 0.30
WHEEL_RADIUS = 0.05
# Na cena, a frente do robô é o eixo +Y do objeto /myRobot; em base_link é +X.
FORWARD_YAW_OFFSET = math.pi / 2.0
# As juntas giram ao contrário do sentido de avanço do robô.
MOTOR_SIGN = -1.0
# Tempo de simulação sem comando até parar as rodas.
CMD_TIMEOUT = 0.6
# Período do scan vazio publicado com o laser desligado [s de simulação].
EMPTY_SCAN_PERIOD = 0.1
LASER_FRAME = 'laser_link'

class MyRobot(LifecycleNode):
    def __init__(self):
        super().__init__('myrobot')

        # Porta da ZeroMQ Remote API. Outra porta permite rodar uma segunda
        # instância do CoppeliaSim (por exemplo, sem janela, para testes).
        self.declare_parameter('sim_port', 23000)
        self.sim_port = int(self.get_parameter('sim_port').value)
        self.client = RemoteAPIClient(port=self.sim_port)
        self.sim = self.client.getObject('sim')

        self._battery = 1.0
        self._battery_t = None
        self._charging = False
        # Descarga limpando e carga na base, em fração por segundo de simulação.
        # Sem descarga por padrão: a limpeza não para por bateria (não há
        # autodocking). battery_drain > 0 faz a bateria cair limpando.
        self.declare_parameter('battery_drain', 0.0)
        self.declare_parameter('battery_charge', 0.02)
        self.battery_drain = float(self.get_parameter('battery_drain').value)
        self.battery_charge = float(self.get_parameter('battery_charge').value)
        self._near_base = False
        self._last_cmd = Twist()
        self._mode = Mode.IDLE
        self._timer = None
        self._motor_timer = None
        self.pub_strength = None
        self.pub_angle = None
        self.pub_batt = None
        self.sub_cmd = None
        self.sub_mode = None
        self._shutdown_event = threading.Event()
        self._shutdown_deadline = None
        self._shutdown_grace = 2.0

        self.robotHandle = self.sim.getObject('/myRobot')
        self.sim.setInt32Signal(f'{self.robotHandle}Mode', MODE_CODES[Mode.IDLE])

        # Sensores de proximidade DESATIVADOS: o proximitySensor saiu da cena.
        # Só o script snapshot é criado (lê pose e tempo de uma vez para a
        # odometria), sem nenhum sensor.
        restos = proximity.remove_leftovers(self.sim)
        if restos:
            self.get_logger().info(f'tirei {restos} sensores de uma execução anterior')
        self.prox_script, self.prox_handles = proximity.create(self.sim, self.robotHandle, -1)
        # self.prox_script, self.prox_handles = proximity.create(
        #     self.sim, self.robotHandle, self.sim.getObject('/myRobot/proximitySensor'))
        # self.prox_publishers = {
        #     nome: self.create_publisher(Range, f'/myRobot/proximity/{nome}', 10)
        #     for nome in proximity.NAMES}
        # self.range_msg = Range()
        # self.range_msg.header.frame_id = 'base_link'
        # self.range_msg.radiation_type = Range.INFRARED
        # self.range_msg.field_of_view = 0.0
        # self.range_msg.max_range = proximity.SENSOR_RANGE

        self.left_motor = self.sim.getObject('/myRobot/leftMotor')
        self.right_motor = self.sim.getObject('/myRobot/rightMotor')
        self.wheel_base = math.dist(
            self.sim.getObjectPosition(self.left_motor, self.robotHandle),
            self.sim.getObjectPosition(self.right_motor, self.robotHandle)) or WHEEL_BASE
        self.get_logger().info(f'distância entre as rodas: {self.wheel_base:.3f} m')
        self._wheel_cmd = (None, None)
        self.last_cmd_time = None

        beam = self.sim.getObject('/chargingBase/ir_beam', {'noError': True})
        docking_sensor = self.sim.getObject('/myRobot/dockingSensor', {'noError': True})
        if beam >= 0 and docking_sensor >= 0:
            self.sim.setObjectInt32Param(
                beam, self.sim.proxintparam_entity_to_detect, docking_sensor)

        self.bumper_sensor = self.sim.getObject('/myRobot/forceSensor', {'noError': True})
        self.declare_parameter('bumper_force', 0.5)
        self.bumper_force = float(self.get_parameter('bumper_force').value)
        self._bumper = False
        base = self.sim.getObject('/chargingBase', {'noError': True})
        if base >= 0:
            self.sim.setObjectInt32Param(base, self.sim.shapeintparam_respondable, 1)

        if self.sim.getSimulationState() == self.sim.simulation_stopped:
            self.sim.startSimulation()

        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        position = self.sim.getObjectPosition(self.robotHandle, -1)
        orientation = self.sim.getObjectOrientation(self.robotHandle, -1)
        self.declare_parameter('map_origin', [3.55, 0.775, 0.0])
        self.declare_parameter('odom_from_start', False)
        if self.get_parameter('odom_from_start').value:
            self.x0, self.y0 = position[0], position[1]
            self.yaw0 = orientation[2] + FORWARD_YAW_OFFSET
        else:
            self.x0, self.y0, self.yaw0 = (
                float(v) for v in self.get_parameter('map_origin').value)

        self.lock = threading.Lock()
        self.x, self.y, self.theta = self._to_odom(position, orientation)
        self.get_logger().info(
            f'odometria com origem na cena em ({self.x0:.3f}, {self.y0:.3f}, '
            f'{math.degrees(self.yaw0):.0f}°); robô começa em ({self.x:.2f}, '
            f'{self.y:.2f}, {math.degrees(self.theta):.0f}°) no odom')
        self.v = 0.0
        self.w = 0.0
        self.last_sim_time = self.sim.getSimulationTime()
        self.running = True

        self.sim_time = self.last_sim_time

        self.odom_publisher = self.create_publisher(Odometry, '/myRobot/odom', 10)
        self.laserscan_publisher = self.create_publisher(LaserScan, '/scan', 10)
        # A simulação pode rodar bem abaixo do tempo real, então todo o ROS
        # (SLAM e Nav2) segue o relógio dela.
        self.clock_publisher = self.create_publisher(Clock, '/clock', 10)

        self.declare_parameter('scanning_density', 1.0)
        self.declare_parameter('scan_rate', 10.0)
        self.declare_parameter('scan_beam_deg', 1.0)
        self.density = min(5.0, max(
            0.1, float(self.get_parameter('scanning_density').value)))
        self.scan_period = 1.0 / max(
            0.1, float(self.get_parameter('scan_rate').value))
        restos = vision_scan.remove_leftovers(self.sim)
        if restos:
            self.get_logger().info(f'tirei {restos} script(s) do scan de uma execução anterior')
        self.scan_script, self.scan_handles, self.scan_builder = vision_scan.create(
            self.sim, self.robotHandle, self.density,
            math.radians(float(self.get_parameter('scan_beam_deg').value)))
        b = self.scan_builder
        lacunas = b.coverage_gaps()
        self.get_logger().info(
            f'scan com {", ".join(s.name for s in b.sensors)}: {b.n} feixes, '
            f'laser_link a z={b.origin[2]:.3f} m'
            + (f'; sem cobertura em {lacunas} graus (NaN)' if lacunas else ''))

        self.laserscan_msg = LaserScan()
        self.laserscan_msg.header.frame_id = LASER_FRAME
        self.laserscan_msg.angle_min = b.angle_min
        self.laserscan_msg.angle_max = b.angle_max
        self.laserscan_msg.angle_increment = b.angle_increment
        self.laserscan_msg.scan_time = self.scan_period
        self.laserscan_msg.range_min = b.range_min
        self.laserscan_msg.range_max = b.range_max

        # TF base_link -> laser_link: o centro do robô, na altura dos sensores.
        laser_tf = TransformStamped()
        laser_tf.header.stamp = self.get_clock().now().to_msg()
        laser_tf.header.frame_id = 'base_link'
        laser_tf.child_frame_id = LASER_FRAME
        laser_tf.transform.translation.z = float(b.origin[2])
        laser_tf.transform.rotation.w = 1.0
        self.static_tf = tf2_ros.StaticTransformBroadcaster(self)
        self.static_tf.sendTransform(laser_tf)

        # Renderizar os sensores é o que mais pesa na simulação. Este serviço
        # liga e desliga o scan (o modo de voz desliga); desligado, sai um
        # scan vazio no lugar (ver _on_publish_empty_scan).
        self.lidar_enabled = True
        self.create_service(SetBool, '/myRobot/lidar/enable', self._on_lidar_enable)

        # O cliente ZMQ não pode ser compartilhado entre threads: um para a
        # pose e outro para o scan, que demora mais.
        self.reader_client = RemoteAPIClient(port=self.sim_port)
        self.reader_sim = self.reader_client.getObject('sim')
        self.reader = threading.Thread(target=self._on_robot_pose, daemon=True)
        self.reader.start()
        self.scanner_sim = RemoteAPIClient(port=self.sim_port).getObject('sim')
        self.scanner = threading.Thread(target=self._scan_loop, daemon=True)
        self.scanner.start()

    # ---------------- Lidar (sensores de visão) ----------------
    def _on_lidar_enable(self, req, resp):
        self.lidar_enabled = req.data
        estado = 'ligado' if req.data else 'desligado'
        self.get_logger().info(f'lidar {estado}')
        resp.success = True
        resp.message = f'lidar {estado}'
        return resp

    # ---------------- Lifecycle Callbacks ----------------
    def on_configure(self, state: State):
        self.get_logger().info('myrobot configured')
        qos = QoSProfile(depth=1)
        self.pub_strength = self.create_publisher(Float32, '/myRobot/charging_base/strengthSignal', qos)
        self.pub_angle = self.create_publisher(Float32, '/myRobot/charging_base/relativeAngle', qos)
        self.pub_batt = self.create_publisher(BatteryState, '/myRobot/battery_state', qos)
        self.pub_bumper = self.create_publisher(Bool, '/myRobot/bumper', qos)
        self.pub_dock_request = self.create_publisher(Bool, '/myRobot/docking/request', 10)
        self.sub_cmd = self.create_subscription(Twist, '/myRobot/cmd_vel', self._on_cmd, qos)
        # Operational mode subscription (2nd state)
        self.sub_mode = self.create_subscription(String, '/myRobot/behaviour/mode', self._on_mode, qos)
        # Sim loop
        self._timer = self.create_timer(0.1, self._on_timer)
        # SLAM em modo localização no mapa salvo: diz a ele onde o robô
        # começa (a odometria já está no frame do mapa, ver map_origin).
        self.initialpose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        self._initialpose_left = 3
        self._initialpose_timer = self.create_timer(3.0, self._send_initialpose)
        self._motor_timer = self.create_timer(0.05, self._on_send_velocity)
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: State):
        for timer in (self._timer, self._motor_timer):
            if timer is not None and timer.is_canceled():
                timer.reset()
        self.get_logger().info('myrobot activated')
        return TransitionCallbackReturn.SUCCESS

    def _cancel_timer(self):
        for timer in (self._timer, self._motor_timer):
            if timer is not None and not timer.is_canceled():
                timer.cancel()
        self._set_wheels(0.0, 0.0)

    def _destroy_resources(self):
        for attr in ('_timer', '_motor_timer'):
            timer = getattr(self, attr)
            if timer is not None:
                self.destroy_timer(timer)
                setattr(self, attr, None)
        for attr in ('pub_strength', 'pub_angle', 'pub_batt'):
            pub = getattr(self, attr)
            if pub is not None:
                self.destroy_publisher(pub)
                setattr(self, attr, None)
        for attr in ('sub_cmd', 'sub_mode'):
            sub = getattr(self, attr)
            if sub is not None:
                self.destroy_subscription(sub)
                setattr(self, attr, None)

    def on_deactivate(self, state: State):
        self.get_logger().info('myrobot deactivating: cancelling timers')
        self._cancel_timer()
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, state: State):
        self.get_logger().info('myrobot cleaning up resources')
        self._cancel_timer()
        self._destroy_resources()
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: State):
        self.get_logger().info('myrobot shutting down')
        self._cancel_timer()
        self._destroy_resources()
        self._shutdown_event.set()
        self._shutdown_deadline = time.monotonic() + self._shutdown_grace
        return TransitionCallbackReturn.SUCCESS

    def should_exit(self):
        if not self._shutdown_event.is_set():
            return False
        if self._shutdown_deadline is None:
            return False
        return time.monotonic() >= self._shutdown_deadline

    # ---------------- Operational Logic ----------------
    def _on_mode(self, msg: String):
        anterior = getattr(self, '_mode', None)
        try:
            self._mode = Mode(msg.data)
        except Exception:
            self._mode = Mode.IDLE
        if self._mode != anterior:
            # Estado do ROS na cena: IDLE 0, CLEANING 1, AUTODOCKING 2,
            # CHARGING 3, UNDOCKING 4, CHARGED 5 (ver modes.MODE_CODES).
            self.sim.setInt32Signal(f'{self.robotHandle}Mode', MODE_CODES[self._mode])
            self.get_logger().info(
                f'sinal {self.robotHandle}Mode = {MODE_CODES[self._mode]} ({self._mode.value})')
        if self._mode == Mode.UNDOCKING and anterior != Mode.UNDOCKING:
            self.sim.setInt32Signal(f'{self.robotHandle}Charging', 0)   # saiu da base

    def _on_cmd(self, msg: Twist):
        self._last_cmd = msg
        with self.lock:
            self.last_cmd_time = self.sim_time
        # Aplica já, sem esperar o timer: o timer é de relógio (50 ms), e com a
        # simulação mais rápida que o tempo real isso virava 0,25 s ou mais de
        # simulação com a velocidade antiga, o bastante para o robô passar do
        # ponto de parada e raspar na parede. O timer fica para o timeout.
        self._on_send_velocity()

    def _set_wheels(self, left, right):
        if (left, right) == self._wheel_cmd:
            return
        self.sim.setJointTargetVelocity(self.left_motor, left)
        self.sim.setJointTargetVelocity(self.right_motor, right)
        self._wheel_cmd = (left, right)

    def _to_odom(self, position, orientation):
        """Pose do /myRobot na cena -> (x, y, theta) de base_link no odom."""
        dx = position[0] - self.x0
        dy = position[1] - self.y0
        c = math.cos(self.yaw0)
        s = math.sin(self.yaw0)
        heading = orientation[2] + FORWARD_YAW_OFFSET
        return (c * dx + s * dy, -s * dx + c * dy,
                math.atan2(math.sin(heading - self.yaw0), math.cos(heading - self.yaw0)))

    def _on_send_velocity(self):
        with self.lock:
            stale = (self.last_cmd_time is None
                     or self.sim_time - self.last_cmd_time > CMD_TIMEOUT)
        linear = 0.0 if stale else self._last_cmd.linear.x
        angular = 0.0 if stale else self._last_cmd.angular.z

        left = MOTOR_SIGN * (linear - angular * self.wheel_base / 2.0) / WHEEL_RADIUS
        right = MOTOR_SIGN * (linear + angular * self.wheel_base / 2.0) / WHEEL_RADIUS
        self._set_wheels(left, right)

    def _on_robot_pose(self):
        sim = self.reader_sim
        while self.running and rclpy.ok():
            try:
                # Uma chamada só: pose e tempo (lista de proximidade vazia).
                position, orientation, sim_time, prox = sim.callScriptFunction(
                    'snapshot', self.prox_script, self.robotHandle, self.prox_handles)
            except Exception as e:
                self.get_logger().error(f'Failed to read CoppeliaSim state: {e}')
                time.sleep(0.5)
                continue

            dt = sim_time - self.last_sim_time
            if dt <= 0.0:
                time.sleep(0.01)
                continue

            with self.lock:
                x, y, theta = self._to_odom(position, orientation)

                dtheta = math.atan2(
                    math.sin(theta - self.theta),
                    math.cos(theta - self.theta))
                self.v = (
                    (x - self.x) * math.cos(self.theta)
                    + (y - self.y) * math.sin(self.theta)) / dt
                self.w = dtheta / dt

                self.x = x
                self.y = y
                self.theta = theta
                self.last_sim_time = sim_time
                self.sim_time = sim_time

            stamp = Time(nanoseconds=int(sim_time * 1e9)).to_msg()
            clock = Clock()
            clock.clock = stamp
            try:
                self.clock_publisher.publish(clock)
                self._on_publish_odometry(stamp)
                # self._on_publish_proximity(stamp, prox)   # proximidade desativada
            except Exception:
                # No Ctrl+C o contexto do ROS fecha enquanto esta thread ainda
                # publica: aí é só sair.
                if not rclpy.ok():
                    break
                raise

    def _on_publish_odometry(self, stamp):
        with self.lock:
            x = self.x
            y = self.y
            theta = self.theta
            v = self.v
            w = self.w

        qz = math.sin(theta / 2.0)
        qw = math.cos(theta / 2.0)

        odom_msg = Odometry()
        odom_msg.header.stamp = stamp
        odom_msg.header.frame_id = 'odom'
        odom_msg.child_frame_id = 'base_link'

        odom_msg.pose.pose.position.x = x
        odom_msg.pose.pose.position.y = y
        odom_msg.pose.pose.orientation.z = qz
        odom_msg.pose.pose.orientation.w = qw

        odom_msg.twist.twist.linear.x = v
        odom_msg.twist.twist.angular.z = w

        self.odom_publisher.publish(odom_msg)

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw

        self.tf_broadcaster.sendTransform(t)

    def _send_initialpose(self):
        with self.lock:
            x, y, theta = self.x, self.y, self.theta
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(theta / 2.0)
        msg.pose.pose.orientation.w = math.cos(theta / 2.0)
        self.initialpose_pub.publish(msg)
        self._initialpose_left -= 1
        if self._initialpose_left <= 0:
            self._initialpose_timer.cancel()
            self.get_logger().info(f'pose inicial no mapa salvo: ({x:.2f}, {y:.2f}, {math.degrees(theta):.0f}°)')

    def _on_publish_proximity(self, stamp, raw):
        msg = self.range_msg
        msg.header.stamp = stamp
        for nome, dist in proximity.readings(raw).items():
            msg.min_range = proximity.OFFSETS[nome]
            msg.range = dist          # +inf: nada no alcance (REP 117)
            self.prox_publishers[nome].publish(msg)

    def remove_proximity(self):
        """Tira da cena as cópias do sensor, os scripts (não o sensor frontal)
        e devolve os sensores de visão ao modo normal."""
        client = RemoteAPIClient(port=self.sim_port)   # a do nó pode ter ficado no meio de uma chamada
        sim = client.getObject('sim')
        sim.removeObjects(self.prox_handles[1:] + [self.prox_script])
        vision_scan.remove(sim, self.scan_script, self.scan_handles)

    def _scan_loop(self):
        """Um scan a cada scan_period de simulação, na thread e cliente próprios."""
        sim = self.scanner_sim
        regions = [s.region for s in self.scan_builder.sensors]
        last = -1e9
        while self.running and rclpy.ok():
            with self.lock:
                now = self.sim_time
            period = self.scan_period if self.lidar_enabled else EMPTY_SCAN_PERIOD
            if now - last < period:
                time.sleep(0.005)
                continue
            last = now
            try:
                if not self.lidar_enabled:
                    self._on_publish_empty_scan(Time(nanoseconds=int(now * 1e9)).to_msg())
                    continue
                try:
                    t, strips = sim.callScriptFunction(
                        'scan', self.scan_script, self.scan_handles, regions)
                except Exception as e:
                    if not self.running or not rclpy.ok():
                        break
                    self.get_logger().error(f'não consegui ler os sensores de visão: {e}')
                    time.sleep(0.5)
                    continue
                self._on_publish_laserscan(Time(nanoseconds=int(t * 1e9)).to_msg(), strips)
            except Exception:
                if not rclpy.ok():
                    break
                raise

    def _on_publish_laserscan(self, stamp, strips):
        msg = self.laserscan_msg
        msg.header.stamp = stamp
        msg.ranges = self.scan_builder.ranges(strips)
        self.laserscan_publisher.publish(msg)

    def _on_publish_empty_scan(self, stamp):
        """Scan sem nenhum eco, enquanto o scan está desligado.

        Não marca nem limpa nada nos costmaps (todas as leituras são infinitas)
        e o SLAM está pausado, mas o horário dele mantém viva a TF map -> odom,
        que o SLAM carimba com o horário do último scan.
        """
        msg = self.laserscan_msg
        msg.header.stamp = stamp
        msg.ranges = [float('inf')] * self.scan_builder.n
        self.laserscan_publisher.publish(msg)

    def _on_publish_docking(self):
        strength = Float32()
        angle = Float32()
        
        try:
            # Lê os sinais flutuantes diretamente do CoppeliaSim usando a API do leitor ou cliente principal
            # Exemplo considerando que o script Lua gravou com esses nomes exatos:
            sig_strength = self.sim.getFloatSignal(f'{self.robotHandle}StrengthSignal')
            rel_angle = self.sim.getFloatSignal(f'{self.robotHandle}RelativeAngle')
            
            strength.data = sig_strength if sig_strength is not None else 0.0
            angle.data = rel_angle if rel_angle is not None else 0.0
            
            # Define se está próximo o suficiente com base na força do sinal (ex: > 0.5)
            self._near_base = strength.data > 0.5
            
        except Exception as e:
            # Fallback seguro caso o sinal não exista na cena ainda
            strength.data = 0.0
            angle.data = 0.0
            self._near_base = False

        self.pub_strength.publish(strength)
        self.pub_angle.publish(angle)

    def _on_publish_battery(self):
        """Publica a bateria do script /myRobot/battery da cena.

        O script grava a carga (0 a 100) no sinal ``<handle>Battery`` uma vez
        por segundo de simulação. Ele também lê e apaga na hora o sinal
        ``<handle>Charging`` que o beacon da base grava, então daqui não dá
        para ler esse sinal com segurança: a carga subindo é o que diz que o
        robô está carregando.
        """
        valor = self.sim.getFloatSignal(f'{self.robotHandle}Battery')
        if valor is None:
            return      # o script ainda não gravou (simulação começando)
        nivel = min(1.0, max(0.0, float(valor) / 100.0))   # REP: 0 a 1

        if self._battery_t is not None and nivel != self._battery:
            self._charging = nivel > self._battery
        self._battery_t = True
        self._battery = nivel

        bs = BatteryState()
        bs.present = True
        bs.percentage = nivel
        if self._charging and nivel >= 1.0:
            bs.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_FULL
        elif self._charging:
            bs.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_CHARGING
        else:
            bs.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        # O docking do Nav2 (use_battery_status) considera "carregando" uma
        # corrente acima de charging_threshold (0,5 A por padrão).
        bs.current = 1.0 if self._charging and nivel < 1.0 else -1.0
        self.pub_batt.publish(bs)

    def _on_publish_bumper(self):
        """Bumper traseiro apertado = força horizontal acima de bumper_force.

        O peso do bumper aparece em z (uns 0,5 N), por isso só x e y contam.
        Quando o bumper aperta a placa, o robô começa a carregar: liga o sinal
        ``<handle>Charging`` que o script da bateria lê (o beacon só liga com
        o dockingSensor a 0,1 m, o que não acontece de ré). Parado, o robô
        não empurra mais e a força some, então a carga só desliga quando ele
        sai da base (modo UNDOCKING, ver _on_mode).
        """
        if self.bumper_sensor < 0:
            return
        res, force, _ = self.sim.readForceSensor(self.bumper_sensor)
        if not res & 1:
            return
        pressed = math.hypot(force[0], force[1]) > self.bumper_force
        if pressed != self._bumper:
            self._bumper = pressed
            self.get_logger().info(f'bumper {"apertado" if pressed else "solto"}')
            if pressed:
                self.sim.setInt32Signal(f'{self.robotHandle}Charging', 1)
        self.pub_bumper.publish(Bool(data=pressed))

    def _on_dock_request(self):
        """Checkbox DOCKING da cena -> /myRobot/docking/request (ver proximity.py)."""
        pedido = self.sim.getInt32Signal(proximity.DOCKING_SIGNAL)
        if pedido is None:
            return
        self.sim.clearInt32Signal(proximity.DOCKING_SIGNAL)
        self.get_logger().info(
            f'[ZMQ] mensagem dockingMode recebida da cena: {bool(pedido)} '
            f'(checkbox DOCKING {"marcado" if pedido else "desmarcado"})')
        self.pub_dock_request.publish(Bool(data=bool(pedido)))

    def _on_timer(self):
        self._on_dock_request()
        self._on_publish_docking()
        self._on_publish_bumper()
        self._on_publish_battery()


def main():
    rclpy.init()
    node = MyRobot()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
            if node.should_exit():
                break
    except KeyboardInterrupt:
        node.get_logger().info('Keyboard interrupt received, shutting down early')
    finally:
        node.running = False
        try:
            node.remove_proximity()
        except Exception as e:
            node.get_logger().warn(f'não consegui tirar os sensores da cena: {e}')
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
