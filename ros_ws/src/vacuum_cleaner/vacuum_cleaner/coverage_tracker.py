#!/usr/bin/env python3
"""coverage_tracker: quanto do chão a limpeza já cobriu.

O chão a limpar são as células livres do mapa salvo da casa (maps/casa.yaml)
com folga de pelo menos ``min_clearance`` das paredes e alcançáveis a partir
do robô (o chão debaixo dos móveis e as bordas rentes às paredes não contam:
o robô não chega lá). Se houver uma área de limpeza (/myRobot/cleaning/area,
"limpar a cozinha"), só as células dentro dela contam.

Enquanto o robô aspira (modo CLEANING, sub-estado VACUUMING), as células a até
``brush_radius`` do centro dele viram limpas. Publica a fração limpa (0 a 1)
em /myRobot/cleaning/coverage (std_msgs/Float32) a cada segundo; o
behaviour_server encerra a limpeza quando ela passa da meta.

/myRobot/cleaning/coverage_reset (std_msgs/Empty) zera a contagem: o
behaviour_server manda quando começa uma limpeza nova.
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Empty, Float32, Float32MultiArray, String
import tf2_ros

from .debris import FloorMap
from .modes import CleaningState, Mode


def cells_in_rects(floor, cells, rects):
    """As células de ``cells`` cujo centro cai em algum retângulo do map."""
    if not rects:
        return set(cells)
    dentro = set()
    for i, j in cells:
        x, y = floor.center(i, j)
        if any(x0 <= x <= x1 and y0 <= y <= y1 for x0, x1, y0, y1 in rects):
            dentro.add((i, j))
    return dentro


def disk(floor, x, y, radius):
    """Células do mapa a até ``radius`` de (x, y)."""
    i0, j0 = floor.cell(x, y)
    n = int(math.ceil(radius / floor.res))
    out = []
    for j in range(j0 - n, j0 + n + 1):
        for i in range(i0 - n, i0 + n + 1):
            cx, cy = floor.center(i, j)
            if math.hypot(cx - x, cy - y) <= radius:
                out.append((i, j))
    return out


class CoverageTracker(Node):

    def __init__(self):
        super().__init__('coverage_tracker')
        share = get_package_share_directory('vacuum_cleaner')
        p = lambda n, d: self.declare_parameter(n, d).value  # noqa: E731
        self.floor = FloorMap.from_yaml(p('map', os.path.join(share, 'maps', 'casa.yaml')))
        self.min_clearance = float(p('min_clearance', 0.15))
        self.brush_radius = float(p('brush_radius', 0.15))

        self.mode = Mode.IDLE
        self.sub = CleaningState.VACUUMING
        self.rects = []
        self.target = None        # células a limpar (calculadas na 1ª pose)
        self.clean = set()
        self.tf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf, self)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(Float32, '/myRobot/cleaning/coverage', 10)
        self.create_subscription(String, '/myRobot/behaviour/mode', self.on_mode, 10)
        self.create_subscription(
            String, '/myRobot/behaviour/cleaning_state', self.on_sub, 10)
        self.create_subscription(
            Float32MultiArray, '/myRobot/cleaning/area', self.on_area, latched)
        self.create_subscription(
            Empty, '/myRobot/cleaning/coverage_reset', self.on_reset, 10)
        self.create_timer(0.2, self.mark)
        self.create_timer(1.0, self.publish)

    def on_mode(self, msg):
        try:
            self.mode = Mode(msg.data)
        except ValueError:
            pass

    def on_sub(self, msg):
        try:
            self.sub = CleaningState(msg.data)
        except ValueError:
            pass

    def on_area(self, msg):
        d = list(msg.data)
        self.rects = [tuple(d[k:k + 4]) for k in range(0, len(d) - 3, 4)]
        self.target = None            # recalcula na próxima pose

    def on_reset(self, _msg):
        self.clean = set()
        self.target = None
        self.get_logger().info('cobertura zerada: limpeza nova')

    def pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time())
        except tf2_ros.TransformException:
            return None
        return t.transform.translation.x, t.transform.translation.y

    def mark(self):
        if self.mode != Mode.CLEANING or self.sub != CleaningState.VACUUMING:
            return
        xy = self.pose()
        if xy is None:
            return
        if self.target is None:
            alcance = self.floor.reachable(xy, self.min_clearance)
            self.target = cells_in_rects(self.floor, alcance, self.rects)
            self.get_logger().info(
                f'chão a limpar: {len(self.target)} células '
                f'({len(self.target) * self.floor.res ** 2:.1f} m²)')
        self.clean.update(c for c in disk(self.floor, *xy, self.brush_radius)
                          if c in self.target)

    def fraction(self):
        if not self.target:
            return 0.0
        return len(self.clean) / len(self.target)

    def publish(self):
        self.pub.publish(Float32(data=float(self.fraction())))


def main():
    rclpy.init()
    node = CoverageTracker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
