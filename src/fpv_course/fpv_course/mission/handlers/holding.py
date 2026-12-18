import time
from typing import TYPE_CHECKING

from ..states import MissionState
from .base import StateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class HoldingHandler(StateHandler):
    """FR-8: нульова команда, стабілізація, фіксація похибки, перехід далі."""

    def handle(self, node: 'MissionNode') -> None:
        node.stop()
        if time.monotonic() - node.hold_started_at < node.p['hold_time']:
            return
        position = node.position_xy()
        if not node.route.is_reached(position):
            # дрон знесло за межі допуску під час зупинки - під'їжджаємо ще раз
            node.get_logger().warn(
                f'Drifted out of tolerance ({node.route.distance_to_current(position):.2f} m), '
                'approaching again')
            node.set_state(MissionState.FOLLOWING)
            return
        result = node.route.mark_reached(position)
        node.metrics.add_point_error(result.error)
        msg = (f'P{result.index + 1} reached: target ({result.target[0]:.2f}; '
               f'{result.target[1]:.2f}), actual ({result.actual[0]:.2f}; '
               f'{result.actual[1]:.2f}), error {result.error:.3f} m')
        node.get_logger().info(msg)
        node.recorder.event('waypoint_reached', msg)
        if node.route.finished:
            node.metrics.success = True
            node.get_logger().info('All waypoints reached, landing')
            node.set_state(MissionState.LANDING)
        else:
            node.segment_started_at = time.monotonic()
            node.set_state(MissionState.PLANNING)
