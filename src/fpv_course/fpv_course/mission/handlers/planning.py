import time
from typing import TYPE_CHECKING

from ..states import MissionState
from .base import StateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode

RETRY_PERIOD = 1.0        # с між спробами, якщо шлях не знайдено


class PlanningHandler(StateHandler):
    """FR-6, FR-9: шлях від поточного положення до поточної контрольної точки."""

    def handle(self, node: 'MissionNode') -> None:
        node.stop()                          # під час планування дрон стоїть
        now = time.monotonic()
        if node.plan_attempt_started_at is None:
            node.plan_attempt_started_at = now
            node.last_plan_try = 0.0
        if now - node.last_plan_try < RETRY_PERIOD:
            return
        node.last_plan_try = now

        plan = node.plan_to_current_target()
        if plan.result.success:
            node.accept_plan(plan)
            node.plan_attempt_started_at = None
            node.set_state(MissionState.FOLLOWING)
            return

        waited = now - node.plan_attempt_started_at
        node.get_logger().warn(
            f'No path to P{node.route.index + 1}: {plan.result.message} '
            f'(waiting {waited:.0f}/{node.p["replan_timeout"]:.0f} s)')
        if waited > node.p['replan_timeout']:
            node.failsafe(f'no path to P{node.route.index + 1}: {plan.result.message}')
