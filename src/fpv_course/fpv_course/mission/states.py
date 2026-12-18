from enum import Enum, auto


class MissionState(Enum):
    """Стани місії. Перші стани (до TAKING_OFF) - з лабораторної роботи 2."""

    WAITING_FOR_SYSTEM = auto()
    PREARM_CHECK = auto()
    SETTING_GUIDED = auto()
    ARMING = auto()
    TAKING_OFF = auto()
    CLIMBING = auto()          # очікування висоти після команди зльоту
    PLANNING = auto()          # побудова шляху до поточної контрольної точки
    FOLLOWING = auto()         # рух за шляхом
    HOLDING = auto()           # зупинка в контрольній точці, фіксація похибки
    FAILSAFE = auto()          # безпечне завершення: зупинка і посадка
    LANDING = auto()
    WAITING_FOR_LANDING = auto()
    FINISHED = auto()
    ERROR = auto()


# Стани, у яких дрон у повітрі і діють загальні перевірки безпеки
AIRBORNE_STATES = {
    MissionState.CLIMBING,
    MissionState.PLANNING,
    MissionState.FOLLOWING,
    MissionState.HOLDING,
}
