import time
from functools import partial
from typing import TYPE_CHECKING

from ardupilot_msgs.srv import Takeoff

from ..states import MissionState
from .base import StateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class TakingOffHandler(StateHandler):
    def handle(self, node: 'MissionNode') -> None:
        if not node.request_in_progress:
            if node.route is None:
                node.init_route()            # фіксуємо старт до зльоту
            node.request_in_progress = True
            request = Takeoff.Request()
            request.alt = float(node.p['takeoff_altitude'])
            future = node.takeoff_client.call_async(request)
            future.add_done_callback(partial(self.callback, node))
            node.get_logger().info(f"Requesting takeoff to {request.alt:.1f} m")

    def callback(self, node: 'MissionNode', future) -> None:
        node.request_in_progress = False
        try:
            response = future.result()
        except Exception as error:
            node.fail(f'Takeoff service failed: {error}')
            return
        if not response.status:
            node.fail('ArduPilot rejected the takeoff request')
            return
        node.get_logger().info('Takeoff command accepted')
        node.mission_started_at = time.monotonic()
        node.set_state(MissionState.CLIMBING)
