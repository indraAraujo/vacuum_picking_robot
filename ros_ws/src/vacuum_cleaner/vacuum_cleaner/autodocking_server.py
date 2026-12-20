#!/usr/bin/env python3
import math

from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
import tf2_ros
from std_msgs.msg import Bool, Float32, String

from .modes import Mode


def approach_pose(dock_x, dock_y, dock_yaw, distance):
    """Pose (x, y, yaw) ``distance`` à frente da base, virada para ela.

    ``dock_yaw`` é para onde o robô aponta encaixado: a frente da base (e o
    feixe) fica no sentido oposto.
    """
    return (dock_x - distance * math.cos(dock_yaw),
            dock_y - distance * math.sin(dock_yaw),
            dock_yaw)


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def behind_error(angle):
    """Quanto falta para a base ficar exatamente atrás (relativeAngle = ±π)."""
    return wrap(angle - math.pi)


def turn_rate(angle, gain, max_rate):
    """Velocidade angular que leva o relativeAngle a zero."""
    return max(-max_rate, min(max_rate, gain * angle))


class AutoDocking(Node):
    (IDLE, NAVIGATING, ALIGNING, APPROACHING, TURNING, REVERSING, DOCKED,
     UNDOCKING, RETURNING) = ('IDLE', 'NAVIGATING', 'ALIGNING', 'APPROACHING',
                              'TURNING', 'REVERSING', 'DOCKED', 'UNDOCKING',
                              'RETURNING')

    def __init__(self):
        super().__init__('autodocking_server')
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        # Base no frame map: [x, y, yaw do robô encaixado].
        self.dock_pose = [float(v) for v in p('dock_pose', [1.475, -0.77, -1.5708])]
        self.approach_distance = float(p('approach_distance', 0.6))
        self.align_tolerance = math.radians(float(p('align_tolerance_deg', 3.0)))
        self.angle_gain = float(p('angle_gain', 1.5))
        self.max_turn = float(p('max_turn', 0.5))
        self.approach_speed = float(p('approach_speed', 0.05))
        self.turn_strength = float(p('turn_strength', 0.85))
        self.turn_timeout = float(p('turn_timeout', 20.0))
        self.reverse_speed = float(p('reverse_speed', 0.03))
        self.reverse_timeout = float(p('reverse_timeout', 15.0))
        self.signal_timeout = float(p('signal_timeout', 1.0))
        self.signal_wait = float(p('signal_wait', 3.0))
        self.undock_speed = float(p('undock_speed', 0.1))
        self.undock_time = float(p('undock_time', 4.0))
        self.return_attempts = int(p('return_attempts', 3))

        self.mode = Mode.IDLE
        self.state = self.IDLE
        self.strength = 0.0
        self.angle = 0.0
        self.signal_t = None
        self.bumper = False
        self.state_t = self.now()
        self.nav_goal = None
        self.saved_pose = None      # (x, y, yaw) no map ao começar o autodocking
        self.return_tries = 0
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.cmd_pub = self.create_publisher(Twist, '/myRobot/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/myRobot/docking/status', 10)
        self.create_subscription(String, '/myRobot/behaviour/mode', self.on_mode, 1)
        self.create_subscription(
            Float32, '/myRobot/charging_base/strengthSignal', self.on_strength, 10)
        self.create_subscription(
            Float32, '/myRobot/charging_base/relativeAngle', self.on_angle, 10)
        self.create_subscription(Bool, '/myRobot/bumper', self.on_bumper, 10)
        self.create_timer(0.1, self.tick)
        x, y, yaw = self.dock_pose
        self.get_logger().info(
            f'autodocking pronto: base em ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°) no map')

    # ------------------------------------------------------------ entradas
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_strength(self, msg):
        self.strength = float(msg.data)
        if self.strength > 0.0:          # 0 = robô fora do feixe
            self.signal_t = self.now()

    def on_angle(self, msg):
        self.angle = float(msg.data)

    def on_bumper(self, msg):
        self.bumper = bool(msg.data)

    def has_signal(self):
        return self.signal_t is not None and self.now() - self.signal_t <= self.signal_timeout

    def on_mode(self, msg):
        try:
            mode = Mode(msg.data)
        except ValueError:
            mode = Mode.IDLE
        if mode == self.mode:
            return
        self.mode = mode
        if mode == Mode.AUTODOCKING:
            self.save_pose()
            self.navigate()
        elif mode == Mode.UNDOCKING:
            self.cancel_nav()
            self.set_state(self.UNDOCKING)
        elif self.state != self.IDLE:
            self.cancel_nav()
            self.stop()
            self.set_state(self.IDLE)

    # ---------------------------------------------------------------- laço
    def set_state(self, state):
        if state != self.state:
            self.get_logger().info(f'autodocking: {self.state} -> {state}')
        self.state = state
        self.state_t = self.now()

    def tick(self):
        if self.state == self.ALIGNING:
            self.align()
        elif self.state == self.APPROACHING:
            self.approach()
        elif self.state == self.TURNING:
            self.turn()
        elif self.state == self.REVERSING:
            self.reverse()
        elif self.state == self.UNDOCKING:
            if self.now() - self.state_t < self.undock_time:
                self.drive(self.undock_speed, 0.0)     # a base está atrás
            else:
                self.stop()
                self.return_tries = 0
                self.go_back()

    def align(self):
        if not self.has_signal():
            # Recém-chegado: a primeira leitura pode demorar um pouco.
            if self.now() - self.state_t < self.signal_wait:
                self.stop()
            else:
                self.lost_signal()
            return
        if abs(self.angle) <= self.align_tolerance:
            self.get_logger().info(
                f'de frente para a base (ângulo {math.degrees(self.angle):.1f}°, '
                f'força {self.strength:.2f})')
            self.set_state(self.APPROACHING)
            return
        self.drive(0.0, turn_rate(self.angle, self.angle_gain, self.max_turn))

    def approach(self):
        if not self.has_signal():
            self.lost_signal()
            return
        if self.strength >= self.turn_strength:
            self.get_logger().info(f'perto da placa (força {self.strength:.2f}); girando 180°')
            self.set_state(self.TURNING)
            return
        self.drive(self.approach_speed, turn_rate(self.angle, self.angle_gain, self.max_turn))

    def turn(self):
        # O feixe tem só 5 cm de largura e o robô gira em torno do eixo das
        # rodas, 4 cm à frente do dockingSensor: no meio do giro o sensor sai
        # do feixe. Então gira às cegas para um lado e só usa o sinal quando
        # ele volta, já com a base quase atrás.
        if self.has_signal():
            error = behind_error(self.angle)
            if abs(error) <= self.align_tolerance:
                self.get_logger().info(
                    f'de costas para a base (erro {math.degrees(error):.1f}°); dando ré')
                self.set_state(self.REVERSING)
                return
            if abs(error) < math.radians(60):
                self.drive(0.0, turn_rate(error, self.angle_gain, self.max_turn))
                return
        if self.now() - self.state_t > self.turn_timeout:
            self.lost_signal()
            return
        self.drive(0.0, self.max_turn)

    def reverse(self):
        if self.bumper:
            self.stop()
            self.get_logger().info(f'bumper na placa (força {self.strength:.2f})')
            self.set_state(self.DOCKED)
            self.status('docked')
            return
        if not self.has_signal() or self.now() - self.state_t > self.reverse_timeout:
            self.lost_signal()
            return
        # De ré, girar para a esquerda também diminui o erro (ver turn()).
        self.drive(-self.reverse_speed,
                   turn_rate(behind_error(self.angle), self.angle_gain, self.max_turn))

    def lost_signal(self):
        self.stop()
        self.get_logger().warn(
            f'sem sinal da base (ou bumper não apertou) em {self.state}; voltando para a frente dela')
        self.navigate()

    # ------------------------------------------------- pose antes da base
    def save_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except tf2_ros.TransformException as e:
            self.get_logger().warn(f'não consegui gravar a pose antes do autodocking: {e}')
            self.saved_pose = None
            return
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.saved_pose = (t.transform.translation.x, t.transform.translation.y, yaw)
        x, y, yaw = self.saved_pose
        self.get_logger().info(
            f'pose gravada antes do autodocking: ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°)')

    def go_back(self):
        """Depois de sair da base, volta à pose gravada."""
        if self.saved_pose is None or self.return_tries >= self.return_attempts:
            if self.saved_pose is not None:
                self.get_logger().warn('não consegui voltar à pose gravada; seguindo daqui')
            self.set_state(self.IDLE)
            self.status('undocked')
            return
        self.return_tries += 1
        self.set_state(self.RETURNING)
        x, y, yaw = self.saved_pose
        self.get_logger().info(
            f'voltando para ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°)')
        self.send_goal(x, y, yaw)

    # ------------------------------------------------------- navegação Nav2
    def navigate(self):
        """Manda o Nav2 até a frente da base (tenta de novo até conseguir)."""
        self.set_state(self.NAVIGATING)
        x, y, yaw = approach_pose(*self.dock_pose, self.approach_distance)
        self.get_logger().info(f'indo para a frente da base: ({x:.2f}, {y:.2f})')
        self.send_goal(x, y, yaw)

    def send_goal(self, x, y, yaw):
        if not self.nav.wait_for_server(timeout_sec=0.5):
            self.get_logger().warn('esperando o Nav2 (navigate_to_pose)', throttle_duration_sec=5.0)
            self.retry_nav()
            return
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.nav.send_goal_async(goal).add_done_callback(self.on_nav_accepted)

    def on_nav_accepted(self, future):
        handle = future.result()
        if self.state not in (self.NAVIGATING, self.RETURNING):
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:          # o bt_navigator ainda está ativando
            self.retry_nav()
            return
        self.nav_goal = handle
        handle.get_result_async().add_done_callback(self.on_nav_done)

    def on_nav_done(self, future):
        self.nav_goal = None
        if self.state == self.RETURNING:
            if future.result().status == 4:
                self.get_logger().info('de volta à pose de antes do autodocking')
                self.set_state(self.IDLE)
                self.status('undocked')
                return
            self.go_back()
            return
        if self.state != self.NAVIGATING:
            return
        if future.result().status == 4:  # SUCCEEDED
            self.set_state(self.ALIGNING)
        else:
            self.get_logger().warn('o Nav2 não chegou à frente da base; tentando de novo')
            self.retry_nav()

    def retry_nav(self):
        timer = None

        def again():
            timer.cancel()
            if self.state == self.NAVIGATING:
                self.navigate()
            elif self.state == self.RETURNING:
                self.return_tries -= 1      # o Nav2 não estava pronto: não conta
                self.go_back()
        timer = self.create_timer(2.0, again)

    def cancel_nav(self):
        if self.nav_goal is not None:
            self.nav_goal.cancel_goal_async()
            self.nav_goal = None

    # -------------------------------------------------------------- saídas
    def drive(self, v, w):
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.cmd_pub.publish(msg)

    def stop(self):
        self.drive(0.0, 0.0)

    def status(self, text):
        self.status_pub.publish(String(data=text))


def main():
    rclpy.init()
    node = AutoDocking()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.cancel_nav()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
