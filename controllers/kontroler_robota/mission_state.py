from enum import Enum, auto


# ============================================================
# STANY MISJI
# ============================================================

class RobotState(Enum):
    FOLLOW_LINE = auto()

    STOP_AFTER_ARUCO = auto()
    TURN_RIGHT = auto()

    PICKUP_WAIT = auto()
    BACKUP_AFTER_PICKUP = auto()
    BACKUP_AFTER_DROPOFF = auto()
    TURN_180 = auto()
    RECOVER_LINE = auto()

    STOP_BEFORE_ROUTE_TURN = auto()
    ROUTE_TURN_LEFT = auto()
    ROUTE_TURN_RIGHT = auto()

    DROPOFF_PUSH = auto()
    DROPOFF_RETRACT = auto()
    STOP_ON_ARUCO = auto()

