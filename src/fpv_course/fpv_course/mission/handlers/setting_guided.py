from functools import partial
from typing import TYPE_CHECKING

from ..states import MissionState
from .base import StateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class SettingGuidedHandler(StateHandler):
    def handle(self, node: 'MissionNode') -> None:
        if not node.request_in_progress:
            node.call_mode_switch(node.GUIDED_MODE, partial(self.callback, node))

    def callback(self, node: 'MissionNode', future) -> None:
        node.request_in_progress = False
        try:
            response = future.result()
        except Exception as error:
            node.fail(f'GUIDED mode request failed: {error}')
            return
        if not response.status or response.curr_mode != node.GUIDED_MODE:
            node.fail(f'Could not enable GUIDED mode, current mode: {response.curr_mode}')
            return
        node.get_logger().info('GUIDED mode enabled')
        node.set_state(MissionState.ARMING)
