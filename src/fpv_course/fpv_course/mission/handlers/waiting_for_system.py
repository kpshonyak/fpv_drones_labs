from typing import TYPE_CHECKING

from ..states import MissionState
from .base import StateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class WaitingForSystemHandler(StateHandler):
    """FR-1: чекаємо статус ArduPilot, сервіси, одометрію, карту й LiDAR."""

    def __init__(self) -> None:
        self._last_report = 0.0

    def handle(self, node: 'MissionNode') -> None:
        missing = []
        if node.status is None:
            missing.append('/ap/v1/status')
        if not node.services_ready():
            missing.append('ArduPilot services')
        if node.odometry is None:
            missing.append('/odometry')
        if node.grid is None:
            missing.append('/map')
        if not node.data_ok:
            missing.append('safety monitor data_ok')
        if missing:
            now = node.get_clock().now().nanoseconds * 1e-9
            if now - self._last_report > 5.0:
                self._last_report = now
                node.get_logger().info('Waiting for: ' + ', '.join(missing))
            return
        node.get_logger().info('ArduPilot, services, odometry, map and LiDAR are available')
        node.set_state(MissionState.PREARM_CHECK)
