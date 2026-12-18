import time
from typing import TYPE_CHECKING

from ..states import MissionState
from .base import StateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class FollowingHandler(StateHandler):
    """FR-7, FR-9, FR-10: рух за шляхом і реакція на перешкоди."""

    def handle(self, node: 'MissionNode') -> None:
        now = time.monotonic()
        position = node.position_xy()

        # FR-10: LiDAR бачить перешкоду ближче за критичну відстань.
        # Перший раз - зупинка й перебудова; якщо за close_obstacle_grace секунд
        # це повторилось, карта не відповідає реальності - безпечне завершення.
        if node.obstacle_too_close:
            if now - node.last_close_replan <= node.p['close_obstacle_grace']:
                node.failsafe(f'LiDAR: obstacle closer than critical distance again '
                              f'({node.min_distance}) - map does not match reality')
                return
            node.last_close_replan = now
            node.request_replan(f'LiDAR: obstacle closer than critical distance '
                                f'({node.min_distance})')
            return

        # FR-9: карта оновилась - чи не перекрито залишок шляху
        if node.map_version != node.checked_map_version:
            node.checked_map_version = node.map_version
            if not node.current_path_free():
                node.request_replan('map changed: current path is blocked')
                return

        if node.route.distance_to_current(position) <= node.p['arrival_radius']:
            node.stop()
            node.hold_started_at = now
            node.set_state(MissionState.HOLDING)
            return

        if now - node.segment_started_at > node.p['segment_timeout']:
            node.failsafe(f'segment timeout on the way to P{node.route.index + 1}')
            return

        vx, vy = node.follower.command(position)
        node.send_velocity(vx, vy)
