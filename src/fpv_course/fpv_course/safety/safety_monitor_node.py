"""Вузол контролю безпеки: мінімальна відстань за LiDAR і свіжість даних.

Публікує:
  /fpv/min_obstacle_distance (Float32, NaN якщо немає коректних значень)
  /fpv/obstacle_too_close    (Bool)  - FR-10, відстань < critical_distance
  /fpv/data_ok               (Bool)  - FR-12, одометрія, LiDAR і карта свіжі
"""
import time

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32

from ..core.metrics import min_valid_range
from ..core.watchdog import DataWatchdog


class SafetyMonitor(Node):
    def __init__(self) -> None:
        super().__init__('safety_monitor')
        self.declare_parameter('critical_distance', 0.35)
        self.declare_parameter('data_timeout', 2.0)
        self.declare_parameter('map_timeout', 5.0)
        self.critical = self.get_parameter('critical_distance').value
        self.fast = DataWatchdog(['odometry', 'scan'], self.get_parameter('data_timeout').value)
        self.slow = DataWatchdog(['map'], self.get_parameter('map_timeout').value)
        self._was_ok = None
        self._was_close = False

        self.create_subscription(LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odometry',
                                 lambda _: self.fast.update('odometry', time.monotonic()), 10)
        self.create_subscription(OccupancyGrid, '/map',
                                 lambda _: self.slow.update('map', time.monotonic()),
                                 QoSProfile(depth=1))
        self.distance_pub = self.create_publisher(Float32, '/fpv/min_obstacle_distance', 10)
        self.close_pub = self.create_publisher(Bool, '/fpv/obstacle_too_close', 10)
        self.ok_pub = self.create_publisher(Bool, '/fpv/data_ok', 10)
        self.create_timer(0.2, self.check)
        self.get_logger().info(f'Safety monitor started, critical distance {self.critical} m')

    def scan_callback(self, msg: LaserScan) -> None:
        self.fast.update('scan', time.monotonic())
        d = min_valid_range(msg.ranges, msg.range_min, msg.range_max)
        self.distance_pub.publish(Float32(data=float('nan') if d is None else float(d)))
        close = d is not None and d < self.critical
        if close and not self._was_close:
            self.get_logger().warn(f'Obstacle too close: {d:.2f} m')
        self._was_close = close
        self.close_pub.publish(Bool(data=close))

    def check(self) -> None:
        now = time.monotonic()
        stale = self.fast.stale(now) + self.slow.stale(now)
        ok = not stale
        if ok != self._was_ok:
            if ok:
                self.get_logger().info('All critical data is available')
            else:
                self.get_logger().warn('Missing or stale data: ' + ', '.join(stale))
            self._was_ok = ok
        self.ok_pub.publish(Bool(data=ok))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SafetyMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
