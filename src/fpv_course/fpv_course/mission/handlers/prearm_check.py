import time
from functools import partial
from typing import TYPE_CHECKING

from std_srvs.srv import Trigger

from ..states import MissionState
from .base import StateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class PrearmCheckHandler(StateHandler):
    RETRY_PERIOD = 2.0

    def __init__(self) -> None:
        self._last_try = 0.0

    def handle(self, node: 'MissionNode') -> None:
        if not node.request_in_progress and time.monotonic() - self._last_try >= self.RETRY_PERIOD:
            self._last_try = time.monotonic()
            node.request_in_progress = True
            future = node.prearm_client.call_async(Trigger.Request())
            future.add_done_callback(partial(self.callback, node))
            node.get_logger().info('Running pre-arm check')

    def callback(self, node: 'MissionNode', future) -> None:
        node.request_in_progress = False
        try:
            response = future.result()
        except Exception as error:
            node.fail(f'Pre-arm service failed: {error}')
            return
        if not response.success:
            # після старту SITL перевірка деякий час не проходить - пробуємо знову
            node.get_logger().warn(f'Not armable yet: {response.message}')
            return
        node.get_logger().info(f'Pre-arm check passed: {response.message}')
        node.set_state(MissionState.SETTING_GUIDED)
