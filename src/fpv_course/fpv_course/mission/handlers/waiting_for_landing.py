from typing import TYPE_CHECKING

from ..states import MissionState
from .base import StateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class WaitingForLandingHandler(StateHandler):
    def handle(self, node: 'MissionNode') -> None:
        if node.status is None or node.status.flying:
            return
        node.get_logger().info(f'Landing completed, altitude {node.position_z():.2f} m')
        node.set_state(MissionState.FINISHED)
        node.finish()
