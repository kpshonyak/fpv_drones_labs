from typing import Dict

from ..states import MissionState
from .arming import ArmingHandler
from .base import StateHandler
from .climbing import ClimbingHandler
from .failsafe import FailsafeHandler
from .following import FollowingHandler
from .holding import HoldingHandler
from .landing import LandingHandler
from .planning import PlanningHandler
from .prearm_check import PrearmCheckHandler
from .setting_guided import SettingGuidedHandler
from .taking_off import TakingOffHandler
from .waiting_for_landing import WaitingForLandingHandler
from .waiting_for_system import WaitingForSystemHandler

HANDLERS: Dict[MissionState, StateHandler] = {
    MissionState.WAITING_FOR_SYSTEM: WaitingForSystemHandler(),
    MissionState.PREARM_CHECK: PrearmCheckHandler(),
    MissionState.SETTING_GUIDED: SettingGuidedHandler(),
    MissionState.ARMING: ArmingHandler(),
    MissionState.TAKING_OFF: TakingOffHandler(),
    MissionState.CLIMBING: ClimbingHandler(),
    MissionState.PLANNING: PlanningHandler(),
    MissionState.FOLLOWING: FollowingHandler(),
    MissionState.HOLDING: HoldingHandler(),
    MissionState.FAILSAFE: FailsafeHandler(),
    MissionState.LANDING: LandingHandler(),
    MissionState.WAITING_FOR_LANDING: WaitingForLandingHandler(),
}
