# ============================================================
# POMOCNICZA LOGIKA RUCHU I ODZYSKIWANIA LINII
# ============================================================

from drive_base import DriveBase
from mission_config import *


def clamp(value, min_value, max_value):
    return max(min_value, min(max_value, value))


def follow_line_or_stop(drive: DriveBase, down_result):
    if down_result.line_error is not None:
        drive.follow_line(down_result.line_error, down_result.detected_line_bands)
    else:
        drive.stop(command="STOP_NO_LINE")


def pivot_right(drive: DriveBase):
    drive.set_speed_raw(
        RIGHT_TURN_LEFT_WHEEL_SPEED,
        RIGHT_TURN_RIGHT_WHEEL_SPEED,
        command="PIVOT_RIGHT",
    )


def pivot_left(drive: DriveBase):
    drive.set_speed_raw(
        LEFT_TURN_LEFT_WHEEL_SPEED,
        LEFT_TURN_RIGHT_WHEEL_SPEED,
        command="PIVOT_LEFT",
    )


def pivot_180(drive: DriveBase):
    drive.set_speed_raw(
        TURN_180_LEFT_WHEEL_SPEED,
        TURN_180_RIGHT_WHEEL_SPEED,
        command="PIVOT_180",
    )


def backup_after_pickup(drive: DriveBase):
    drive.set_forward_speed(-BACKUP_SPEED_SCALE, command="BACKUP_AFTER_PICKUP")


def backup_after_dropoff(drive: DriveBase):
    drive.set_forward_speed(-BACKUP_SPEED_SCALE, command="BACKUP_AFTER_DROPOFF")


def recover_line_slow(drive: DriveBase, line_error):
    if line_error is None:
        drive.stop(command="RECOVER_STOP_NO_LINE")
        return

    error = clamp(line_error, -0.8, 0.8)

    turn = LINE_TURN_SIGN * RECOVER_TURN_GAIN * error
    turn = clamp(turn, -RECOVER_MAX_TURN, RECOVER_MAX_TURN)

    left_speed = RECOVER_BASE_SPEED - turn
    right_speed = RECOVER_BASE_SPEED + turn

    drive.set_speed_raw(left_speed, right_speed, command="RECOVER_LINE_SLOW")

