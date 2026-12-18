from functools import partial
from typing import TYPE_CHECKING

from ..states import MissionState
from .base import StateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class LandingHandler(StateHandler):
    def handle(self, node: 'MissionNode') -> None:
        if not node.request_in_progress:
            node.call_mode_switch(node.LAND_MODE, partial(self.callback, node))

    def callback(self, node: 'MissionNode', future) -> None:
        node.request_in_progress = False
        try:
            response = future.result()
        except Exception as error:
            node.get_logger().error(f'LAND mode request failed: {error}, retrying')
            return
        if not response.status or response.curr_mode != node.LAND_MODE:
            node.get_logger().error(f'Could not enable LAND mode (current {response.curr_mode}), retrying')
            return
        node.get_logger().info('LAND mode enabled')
        node.set_state(MissionState.WAITING_FOR_LANDING)
