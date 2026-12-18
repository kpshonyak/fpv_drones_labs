import time
from functools import partial
from typing import TYPE_CHECKING

from ardupilot_msgs.srv import ArmMotors

from ..states import MissionState
from .base import StateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class ArmingHandler(StateHandler):
    def handle(self, node: 'MissionNode') -> None:
        if not node.request_in_progress:
            node.request_in_progress = True
            request = ArmMotors.Request()
            request.arm = True
            future = node.arm_client.call_async(request)
            future.add_done_callback(partial(self.callback, node))
            node.get_logger().info('Requesting motor arming')

    def callback(self, node: 'MissionNode', future) -> None:
        node.request_in_progress = False
        try:
            response = future.result()
        except Exception as error:
            node.fail(f'Arming service failed: {error}')
            return
        if not response.result:
            node.fail('ArduPilot rejected the arming request')
            return
        node.get_logger().info('Motors armed')
        node.armed_at = time.monotonic()     # статус armed перевіряємо лише після цього моменту
        node.set_state(MissionState.TAKING_OFF)
