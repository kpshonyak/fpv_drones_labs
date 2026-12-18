import rclpy

from .mission_node import MissionNode
from .states import MissionState


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionNode()
    try:
        while rclpy.ok() and node.state not in (MissionState.FINISHED, MissionState.ERROR):
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.get_logger().warn('Interrupted by user')
        if node.state not in (MissionState.FINISHED, MissionState.ERROR):
            node.metrics.failure_reason = 'interrupted by user'
            try:
                node.stop()
                node.finish()
            except Exception:       # контекст ROS міг уже завершитися
                pass
    finally:
        node.destroy_node()        # NFR-4: після завершення команди більше не надсилаються
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
