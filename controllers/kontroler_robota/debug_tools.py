# ============================================================
# NARZĘDZIA DEBUGOWANIA
# ============================================================

from mission_config import *
from aruco_logic import (
    get_marker_y_ratio,
    get_line_angle_from_vertical,
    marker_name,
)


def format_float(value, digits=3):
    if value is None:
        return "None"
    return f"{value:.{digits}f}"


def print_state_change(step_counter, new_state, reason):
    print(f"[STATE_CHANGE] step={step_counter} -> {new_state.name} | reason={reason}")


def print_aruco_frame(
    step_counter,
    state,
    down_result,
    aruco_allowed,
    turn_right_marker_used,
    ignored_aruco_id,
    picked_package_color,
    picked_dropoff_marker_id,
    route_marker_2_done,
    route_marker_0_done,
    action_candidate,
    action_stable,
):
    y_ratio = get_marker_y_ratio(down_result)
    aruco_ids = getattr(down_result, "aruco_ids", None)

    print(
        "[ARUCO_FRAME] "
        f"step={step_counter}, "
        f"state={state.name}, "
        f"selected_id={down_result.aruco_id}, "
        f"all_ids={aruco_ids}, "
        f"name={marker_name(down_result.aruco_id)}, "
        f"center={down_result.aruco_center}, "
        f"y_ratio={format_float(y_ratio, 3)}, "
        f"aruco_allowed={aruco_allowed}, "
        f"turn_right_marker_used={turn_right_marker_used}, "
        f"ignored_aruco_id={ignored_aruco_id}, "
        f"picked_color={picked_package_color}, "
        f"target_dropoff_marker={picked_dropoff_marker_id}, "
        f"route_2_done={route_marker_2_done}, "
        f"route_0_done={route_marker_0_done}, "
        f"action_candidate={action_candidate}, "
        f"action_stable={action_stable}"
    )


def print_turn_180_check(
    step_counter,
    elapsed,
    remaining,
    down_result,
    can_check_line,
    line_good,
    reason,
    stable_counter,
):
    line_angle = get_line_angle_from_vertical(down_result)

    print(
        "[TURN_180_CHECK] "
        f"step={step_counter}, "
        f"elapsed={elapsed}, "
        f"remaining={remaining}, "
        f"can_check_line={can_check_line}, "
        f"line_error={format_float(down_result.line_error, 4)}, "
        f"angleV={format_float(line_angle, 1)}, "
        f"line_good={line_good}, "
        f"stable={stable_counter}/{TURN_180_LINE_STABLE_FRAMES}, "
        f"reason={reason}"
    )


def print_debug(
    step_counter,
    state,
    drive,
    down_result,
    up_result,
    last_aruco_id,
    stopped_on_aruco_id,
    action_aruco_candidate_id,
    action_aruco_stable_counter,
    stop_timer,
    turn_timer,
    pickup_wait_timer,
    backup_timer,
    turn_180_timer,
    turn_180_elapsed_steps,
    turn_180_line_stable_counter,
    recover_timer,
    recover_stable_counter,
    dropoff_empty_stable_counter,
    dropoff_retract_timer,
    ignore_aruco_timer,
    ignored_aruco_id,
    aruco_allowed,
    turn_right_marker_used,
    route_marker_2_done,
    route_marker_0_done,
    pending_route_turn,
    pickup_color_candidate,
    pickup_color_stable_counter,
    picked_package_color,
    picked_dropoff_marker_id,
):
    drive_debug = drive.get_debug_status()
    y_ratio = get_marker_y_ratio(down_result)
    line_angle = get_line_angle_from_vertical(down_result)
    aruco_ids = getattr(down_result, "aruco_ids", None)

    print(
        "[DEBUG] "
        f"step={step_counter}, "
        f"state={state.name}, "
        f"drive_cmd={drive_debug['command']}, "
        f"left_speed={drive_debug['left_speed']:+.3f}, "
        f"right_speed={drive_debug['right_speed']:+.3f}, "
        f"line_error={format_float(down_result.line_error, 4)}, "
        f"line_angleV={format_float(line_angle, 1)}, "
        f"bands={down_result.detected_line_bands}, "
        f"aruco_id={down_result.aruco_id}, "
        f"aruco_ids={aruco_ids}, "
        f"aruco_name={marker_name(down_result.aruco_id)}, "
        f"aruco_y_ratio={format_float(y_ratio, 3)}, "
        f"aruco_allowed={aruco_allowed}, "
        f"ignored_aruco_id={ignored_aruco_id}, "
        f"last_aruco_id={last_aruco_id}, "
        f"stopped_on_aruco_id={stopped_on_aruco_id}, "
        f"action_candidate={action_aruco_candidate_id}, "
        f"action_stable={action_aruco_stable_counter}, "
        f"stop_timer={stop_timer}, "
        f"turn_timer={turn_timer}, "
        f"pickup_wait_timer={pickup_wait_timer}, "
        f"backup_timer={backup_timer}, "
        f"turn_180_timer={turn_180_timer}, "
        f"turn_180_elapsed={turn_180_elapsed_steps}, "
        f"turn_180_line_stable={turn_180_line_stable_counter}, "
        f"recover_timer={recover_timer}, "
        f"recover_stable_counter={recover_stable_counter}, "
        f"dropoff_empty_stable={dropoff_empty_stable_counter}, "
        f"dropoff_retract_timer={dropoff_retract_timer}, "
        f"ignore_aruco_timer={ignore_aruco_timer}, "
        f"turn_right_marker_used={turn_right_marker_used}, "
        f"route_2_done={route_marker_2_done}, "
        f"route_0_done={route_marker_0_done}, "
        f"pending_route_turn={pending_route_turn}, "
        f"camera_up_color={up_result.detected_color}, "
        f"color_area={up_result.object_area:.1f}, "
        f"pickup_color_candidate={pickup_color_candidate}, "
        f"pickup_color_stable={pickup_color_stable_counter}, "
        f"picked_package_color={picked_package_color}, "
        f"picked_dropoff_marker_id={picked_dropoff_marker_id}"
    )


# ============================================================
# MAIN
# ============================================================

