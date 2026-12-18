import time
from typing import TYPE_CHECKING

from ..states import MissionState
from .base import StateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode

STOP_TIME = 1.0


class FailsafeHandler(StateHandler):
    """Безпечне завершення: секунда нульових команд, потім посадка."""

    def handle(self, node: 'MissionNode') -> None:
        node.stop()
        if time.monotonic() - node.failsafe_started_at >= STOP_TIME:
            node.metrics.success = False
            node.set_state(MissionState.LANDING)
