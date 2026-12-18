import time
from typing import TYPE_CHECKING

from ..states import MissionState
from .base import StateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode

STABILIZE_TIME = 2.0      # с зависання після набору висоти


class ClimbingHandler(StateHandler):
    """Чекаємо 85 % заданої висоти відносно старту (замість фіксованого зависання з ЛР2)."""

    def handle(self, node: 'MissionNode') -> None:
        now = time.monotonic()
        if now - node.state_entered_at > node.p['takeoff_timeout']:
            node.failsafe('takeoff timeout')
            return
        altitude = node.position_z() - node.start_z
        if node.reached_altitude_at is None:
            if altitude >= 0.85 * node.p['takeoff_altitude']:
                node.reached_altitude_at = now
                node.get_logger().info(f'Altitude {altitude:.2f} m reached')
            return
        if now - node.reached_altitude_at >= STABILIZE_TIME:
            node.segment_started_at = now
            node.set_state(MissionState.PLANNING)
