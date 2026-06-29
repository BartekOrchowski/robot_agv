from controller import Robot
import cv2 as cv

from camera_wrapper import CameraWrapper
from vision_down import VisionDown
from vision_up import VisionUp
from drive_base import DriveBase
from package_actuator import PackageActuator
from lidar import (
    LidarSafety,
    SAFE_ZONE_MARKER_IDS,
    CONDITIONAL_SAFE_ZONE_MARKER_ID,
    SAFE_ZONE_ARUCO_MIN_CENTER_Y_RATIO,
)

from mission_config import *
from mission_state import RobotState
from aruco_logic import (
    select_aruco_for_mission,
    apply_selected_aruco,
    is_action_aruco_close_enough,
    is_line_good_for_180_stop,
    get_line_angle_from_vertical,
    marker_name,
)
from route_logic import (
    follow_line_or_stop,
    pivot_right,
    pivot_left,
    pivot_180,
    backup_after_pickup,
    backup_after_dropoff,
    recover_line_slow,
)
from debug_tools import (
    format_float,
    print_state_change,
    print_aruco_frame,
    print_turn_180_check,
    print_debug,
)


# ============================================================
# POMOCNICZA LOGIKA LIDARA / STREFY BEZPIECZNEJ
# ============================================================

# W tych stanach przeszkoda z lidara zatrzymuje robota.
# Timery wtedy stoją, bo cała logika stanu jest pomijana do czasu zniknięcia przeszkody.
LIDAR_BLOCKING_STATES = {
    RobotState.FOLLOW_LINE,
    RobotState.STOP_AFTER_ARUCO,
    RobotState.TURN_RIGHT,

    # Nie blokujemy tych stanów LiDAR-em.
    # Po odebraniu paczki LiDAR może widzieć paczkę albo element robota,
    # przez co zatrzymywał cofnięcie i obrót 180 stopni.
    # RobotState.BACKUP_AFTER_PICKUP,
    # RobotState.TURN_180,

    RobotState.BACKUP_AFTER_DROPOFF,
    RobotState.RECOVER_LINE,
    RobotState.STOP_BEFORE_ROUTE_TURN,
    RobotState.ROUTE_TURN_LEFT,
    RobotState.ROUTE_TURN_RIGHT,
}


def get_aruco_detections_for_lidar(down_result):
    """
    Lidar powinien reagować na markery 7/8/9 nawet wtedy,
    gdy selektor misji wybierze inny marker jako główny marker akcji.
    Dlatego do strefy bezpiecznej patrzymy na wszystkie wykryte markery.
    """

    detections = getattr(down_result, "aruco_detections", None)

    if detections:
        return detections

    if down_result.aruco_id is not None and down_result.aruco_center is not None:
        return {down_result.aruco_id: down_result.aruco_center}

    return {}


def is_safe_zone_marker_close_enough(down_result, marker_id):
    detections = get_aruco_detections_for_lidar(down_result)
    center = detections.get(marker_id)

    if center is None:
        return False

    if down_result.debug_image is None:
        return True

    height = down_result.debug_image.shape[0]

    if height <= 0:
        return True

    y_ratio = center[1] / height
    return y_ratio >= SAFE_ZONE_ARUCO_MIN_CENTER_Y_RATIO


def select_safe_zone_marker_for_lidar(
    down_result,
    lidar_safety,
    allow_marker_0_entry,
):
    """
    Wybiera marker, który ma przełączyć lidar.

    Zasada:
    - 7/8/9 mogą wprowadzać/wyprowadzać ze strefy,
    - ale jeśli np. 8 wyłączył lidar, to tylko 8 może go włączyć,
    - 0 może wejść do strefy tylko przy czerwonej trasie i skręcie w lewo,
    - 0 może wyjść ze strefy, jeśli wcześniej to 0 ją aktywował.
    """

    detections = get_aruco_detections_for_lidar(down_result)

    if not detections:
        return None

    active_marker = lidar_safety.active_safe_zone_marker_id

    # Jeżeli jesteśmy w strefie bezpiecznej, priorytet ma marker,
    # który wcześniej wyłączył lidar. Tylko on może go włączyć.
    if (
        lidar_safety.safe_zone_active
        and active_marker in detections
        and active_marker != CONDITIONAL_SAFE_ZONE_MARKER_ID
    ):
        return active_marker

    # Marker 0 jako wejście do czerwonej bezpiecznej odnogi.
    if (
        allow_marker_0_entry
        and CONDITIONAL_SAFE_ZONE_MARKER_ID in detections
    ):
        return CONDITIONAL_SAFE_ZONE_MARKER_ID

    # Normalne markery strefy bezpiecznej.
    for marker_id in sorted(SAFE_ZONE_MARKER_IDS):
        if marker_id in detections:
            return marker_id

    return None


# ============================================================
# MAIN
# ============================================================

def main():
    robot = Robot()
    timestep = int(robot.getBasicTimeStep())

    camera_down = CameraWrapper(robot.getDevice(CAMERA_DOWN_NAME), timestep)
    camera_up = CameraWrapper(robot.getDevice(CAMERA_UP_NAME), timestep)

    vision_down = VisionDown()
    vision_up = VisionUp()

    drive = DriveBase(robot)
    lidar_safety = LidarSafety(robot, timestep)

    package_actuator = PackageActuator(robot)
    package_actuator.disable_and_brake()

    if SHOW_WINDOWS:
        cv.namedWindow("camera_down_debug", cv.WINDOW_NORMAL)
        cv.namedWindow("camera_down_mask", cv.WINDOW_NORMAL)
        cv.namedWindow("camera_up_debug", cv.WINDOW_NORMAL)
        cv.namedWindow("camera_up_mask", cv.WINDOW_NORMAL)

    state = RobotState.FOLLOW_LINE

    stop_timer = 0
    turn_timer = 0
    pickup_wait_timer = 0
    backup_timer = 0

    turn_180_timer = 0
    turn_180_elapsed_steps = 0
    turn_180_line_stable_counter = 0

    recover_timer = 0
    recover_stable_counter = 0

    dropoff_empty_stable_counter = 0
    dropoff_retract_timer = 0

    ignore_aruco_timer = 0
    ignored_aruco_id = None

    step_counter = 0
    last_aruco_id = None

    action_aruco_candidate_id = None
    action_aruco_stable_counter = 0
    stopped_on_aruco_id = None

    pickup_color_candidate = None
    pickup_color_stable_counter = 0
    picked_package_color = None
    picked_dropoff_target = None
    picked_dropoff_marker_id = None

    turn_right_marker_used = False
    route_marker_2_done = False
    route_marker_0_done = False
    pending_route_turn = None
    pending_turn_steps = ROUTE_TURN_STEPS
    pending_turn_context = None
    pending_safe_zone_transition = None

    # Tryb powrotu po zrzucie.
    # Po oddaniu paczki robot ma obrócić się o 180 stopni,
    # wrócić po linii do markera 3 i czekać na kolejną paczkę.
    returning_to_pickup = False
    last_dropoff_marker_id = None
    return_marker_0_done = False
    return_marker_2_done = False

    print("[STATE] FOLLOW_LINE")
    print(f"[CONFIG] ARUCO_TURN_RIGHT_ID={ARUCO_TURN_RIGHT_ID}")
    print(f"[CONFIG] ARUCO_ROUTE_DECISION_ID={ARUCO_ROUTE_DECISION_ID}")
    print(f"[CONFIG] ARUCO_RED_SECOND_LEFT_ID={ARUCO_RED_SECOND_LEFT_ID}")
    print(f"[CONFIG] ARUCO_PICKUP_ID={ARUCO_PICKUP_ID}")
    print(f"[CONFIG] ARUCO_DROPOFF_IDS={sorted(ARUCO_DROPOFF_IDS)}")
    print(f"[CONFIG] COLOR_TO_DROPOFF_MARKER_ID={COLOR_TO_DROPOFF_MARKER_ID}")
    print(f"[CONFIG] ACTION_ARUCO_STABLE_FRAMES={ACTION_ARUCO_STABLE_FRAMES}")
    print(f"[CONFIG] DROPOFF_EMPTY_STABLE_FRAMES={DROPOFF_EMPTY_STABLE_FRAMES}")
    print(f"[CONFIG] DROPOFF_RETRACT_STEPS={DROPOFF_RETRACT_STEPS}")
    print(f"[CONFIG] ROUTE_TURN_STEPS={ROUTE_TURN_STEPS}")
    print(f"[CONFIG] TURN_180_TARGET_STEPS={TURN_180_TARGET_STEPS}")
    print(f"[CONFIG] SAFE_ZONE_MARKER_IDS={sorted(SAFE_ZONE_MARKER_IDS)}")
    print(f"[CONFIG] CONDITIONAL_SAFE_ZONE_MARKER_ID={CONDITIONAL_SAFE_ZONE_MARKER_ID}")
    print("[CONFIG] LIDAR_RULE=same marker disables and enables safe zone")
    print("[CONFIG] RETURN_AFTER_DROPOFF=True")

    while robot.step(timestep) != -1:
        step_counter += 1

        image_down = camera_down.get_image()
        image_up = camera_up.get_image()

        down_result = vision_down.analyze(image_down)
        up_result = vision_up.analyze(image_up)

        selected_aruco_id, selected_aruco_center = select_aruco_for_mission(
            down_result=down_result,
            picked_package_color=picked_package_color,
            picked_dropoff_marker_id=picked_dropoff_marker_id,
            turn_right_marker_used=turn_right_marker_used,
            route_marker_2_done=route_marker_2_done,
            route_marker_0_done=route_marker_0_done,
            returning_to_pickup=returning_to_pickup,
            last_dropoff_marker_id=last_dropoff_marker_id,
            return_marker_0_done=return_marker_0_done,
            return_marker_2_done=return_marker_2_done,
        )
        apply_selected_aruco(down_result, selected_aruco_id, selected_aruco_center)

        current_aruco_id = down_result.aruco_id
        line_error = down_result.line_error

        # ========================================================
        # Blokada ponownego złapania konkretnego markera
        # ========================================================

        aruco_allowed = True

        if ignore_aruco_timer > 0:
            ignore_aruco_timer -= 1

            if current_aruco_id == ignored_aruco_id:
                aruco_allowed = False

            if ignore_aruco_timer <= 0:
                ignored_aruco_id = None
        else:
            ignored_aruco_id = None

        # Marker 1 działa tylko raz na początku.
        if turn_right_marker_used and current_aruco_id == ARUCO_TURN_RIGHT_ID:
            aruco_allowed = False

        if DEBUG_PRINT_EVERY_ARUCO_FRAME and current_aruco_id is not None:
            print_aruco_frame(
                step_counter=step_counter,
                state=state,
                down_result=down_result,
                aruco_allowed=aruco_allowed,
                turn_right_marker_used=turn_right_marker_used,
                ignored_aruco_id=ignored_aruco_id,
                picked_package_color=picked_package_color,
                picked_dropoff_marker_id=picked_dropoff_marker_id,
                route_marker_2_done=route_marker_2_done,
                route_marker_0_done=route_marker_0_done,
                action_candidate=action_aruco_candidate_id,
                action_stable=action_aruco_stable_counter,
            )

        # ========================================================
        # LIDAR / STREFA BEZPIECZNA
        # ========================================================

        # Marker 0 może wprowadzić robota do strefy bezpiecznej tylko wtedy,
        # gdy robot jedzie z czerwoną paczką i właśnie ma wykonać drugi skręt w lewo.
        # ArUco 0 nie przełącza LiDAR-a automatycznie w momencie detekcji.
        # Dla czerwonej trasy LiDAR zmienimy ręcznie dopiero po wykonanym skręcie.
        allow_marker_0_safe_zone_entry = False

        safe_zone_marker_id = select_safe_zone_marker_for_lidar(
            down_result=down_result,
            lidar_safety=lidar_safety,
            allow_marker_0_entry=allow_marker_0_safe_zone_entry,
        )

        safe_zone_marker_close_enough = is_safe_zone_marker_close_enough(
            down_result,
            safe_zone_marker_id,
        )

        lidar_event = lidar_safety.update_safe_zone_from_aruco(
            marker_id=safe_zone_marker_id,
            allow_aruco0_as_safe_zone=allow_marker_0_safe_zone_entry,
            marker_close_enough=safe_zone_marker_close_enough,
        )

        if lidar_event is not None:
            print(
                "[LIDAR_SAFE_ZONE] "
                f"step={step_counter}, "
                f"event={lidar_event}, "
                f"marker={safe_zone_marker_id}, "
                f"active_marker={lidar_safety.active_safe_zone_marker_id}, "
                f"safe_zone_active={lidar_safety.safe_zone_active}"
            )

        lidar_result = lidar_safety.update()

        lidar_stop_active = (
            state in LIDAR_BLOCKING_STATES
            and lidar_result.stop_required
        )

        # ========================================================
        # BLOKADA RUCHU PRZEZ LIDAR
        # ========================================================

        if lidar_stop_active:
            drive.stop(command="LIDAR_STOP_OBSTACLE")

            if step_counter % DEBUG_EVERY_STEPS == 0:
                print(
                    "[LIDAR_STOP] "
                    f"step={step_counter}, "
                    f"state={state.name}, "
                    f"front={lidar_result.front_min:.2f}, "
                    f"front_wide={lidar_result.front_wide_min:.2f}, "
                    f"reason={lidar_result.reason}. "
                    "Robot czeka, aż przeszkoda zniknie."
                )
        else:
            # ========================================================
            # 1. Normalna jazda po linii
            # ========================================================

            if state == RobotState.FOLLOW_LINE:
                carrying_package = (
                    picked_package_color is not None
                    and picked_dropoff_marker_id is not None
                )

                if returning_to_pickup:
                    allowed_action_ids = {ARUCO_PICKUP_ID}

                    if not return_marker_2_done:
                        allowed_action_ids.add(ARUCO_ROUTE_DECISION_ID)

                    # Marker 0 podczas powrotu jest aktywny tylko po czerwonym zrzucie.
                    if (
                        last_dropoff_marker_id == ARUCO_DROPOFF_RED_ID
                        and not return_marker_0_done
                    ):
                        allowed_action_ids.add(ARUCO_RED_SECOND_LEFT_ID)

                elif carrying_package:
                    allowed_action_ids = {picked_dropoff_marker_id}

                    if not route_marker_2_done:
                        allowed_action_ids.add(ARUCO_ROUTE_DECISION_ID)

                    # Marker 0 podczas dojazdu jest aktywny tylko dla czerwonej paczki.
                    if (
                        picked_package_color == "red"
                        and route_marker_2_done
                        and not route_marker_0_done
                    ):
                        allowed_action_ids.add(ARUCO_RED_SECOND_LEFT_ID)

                else:
                    allowed_action_ids = {ARUCO_PICKUP_ID}

                action_marker_detected = (
                    aruco_allowed
                    and current_aruco_id in allowed_action_ids
                    and is_action_aruco_close_enough(down_result)
                )

                if action_marker_detected:
                    if action_aruco_candidate_id == current_aruco_id:
                        action_aruco_stable_counter += 1
                    else:
                        action_aruco_candidate_id = current_aruco_id
                        action_aruco_stable_counter = 1

                    print(
                        "[ACTION_CHECK] "
                        f"step={step_counter}, "
                        f"marker={current_aruco_id}, "
                        f"name={marker_name(current_aruco_id)}, "
                        f"stable={action_aruco_stable_counter}/{ACTION_ARUCO_STABLE_FRAMES}"
                    )
                else:
                    if action_aruco_candidate_id is not None:
                        print(
                            "[ACTION_CHECK_RESET] "
                            f"step={step_counter}, "
                            f"old_candidate={action_aruco_candidate_id}, "
                            f"current_aruco_id={current_aruco_id}"
                        )

                    action_aruco_candidate_id = None
                    action_aruco_stable_counter = 0

                # ----------------------------------------------------
                # 1A. Marker 3: odbiór paczki
                # ----------------------------------------------------

                if (
                    action_aruco_stable_counter >= ACTION_ARUCO_STABLE_FRAMES
                    and action_aruco_candidate_id == ARUCO_PICKUP_ID
                ):
                    last_aruco_id = ARUCO_PICKUP_ID

                    drive.stop(command="PICKUP_MARKER_STOP")
                    drive.reset_controller()
                    drive.stop(command="PICKUP_MARKER_STOP")

                    pickup_wait_timer = PICKUP_WAIT_STEPS
                    pickup_color_candidate = None
                    pickup_color_stable_counter = 0
                    picked_package_color = None
                    picked_dropoff_target = None
                    picked_dropoff_marker_id = None

                    route_marker_2_done = False
                    route_marker_0_done = False
                    pending_route_turn = None

                    returning_to_pickup = False
                    last_dropoff_marker_id = None
                    return_marker_0_done = False
                    return_marker_2_done = False

                    action_aruco_candidate_id = None
                    action_aruco_stable_counter = 0

                    state = RobotState.PICKUP_WAIT

                    print(
                        "[PICKUP] "
                        f"step={step_counter}, marker={ARUCO_PICKUP_ID}, "
                        f"center={down_result.aruco_center}. Robot stoi i czeka na paczkę."
                    )

                    print_state_change(step_counter, state, "wykryto marker odbioru paczki 3")

                # ----------------------------------------------------
                # 1A2. Powrót po czerwonym zrzucie: marker 0 -> skręt w prawo
                # ----------------------------------------------------

                elif (
                    action_aruco_stable_counter >= ACTION_ARUCO_STABLE_FRAMES
                    and returning_to_pickup
                    and last_dropoff_marker_id == ARUCO_DROPOFF_RED_ID
                    and not return_marker_0_done
                    and action_aruco_candidate_id == ARUCO_RED_SECOND_LEFT_ID
                ):
                    return_marker_0_done = True
                    last_aruco_id = ARUCO_RED_SECOND_LEFT_ID

                    action_aruco_candidate_id = None
                    action_aruco_stable_counter = 0

                    pending_route_turn = "right"

                    drive.stop(command="STOP_RETURN_RIGHT_ON_0")
                    drive.reset_controller()
                    drive.stop(command="STOP_RETURN_RIGHT_ON_0")

                    stop_timer = STOP_AFTER_ARUCO_STEPS
                    state = RobotState.STOP_BEFORE_ROUTE_TURN

                    print_state_change(
                        step_counter,
                        state,
                        "powrót po czerwonym zrzucie: marker 0, skręt w prawo",
                    )

                # ----------------------------------------------------
                # 1A3. Powrót po zrzucie: marker 2 -> skręt w stronę odbioru 3
                # ----------------------------------------------------

                elif (
                    action_aruco_stable_counter >= ACTION_ARUCO_STABLE_FRAMES
                    and returning_to_pickup
                    and not return_marker_2_done
                    and action_aruco_candidate_id == ARUCO_ROUTE_DECISION_ID
                ):
                    return_marker_2_done = True
                    last_aruco_id = ARUCO_ROUTE_DECISION_ID

                    action_aruco_candidate_id = None
                    action_aruco_stable_counter = 0

                    if last_dropoff_marker_id == ARUCO_DROPOFF_YELLOW_ID:
                        # Powrót z 5: na markerze 2 skręt w lewo do odbioru 3.
                        pending_route_turn = "left"

                    elif last_dropoff_marker_id in (
                        ARUCO_DROPOFF_BLUE_ID,
                        ARUCO_DROPOFF_RED_ID,
                    ):
                        # Powrót z 6 albo 4: na markerze 2 skręt w prawo do odbioru 3.
                        pending_route_turn = "right"

                    else:
                        pending_route_turn = None

                    if pending_route_turn is not None:
                        drive.stop(command=f"STOP_RETURN_{pending_route_turn.upper()}_ON_2")
                        drive.reset_controller()
                        drive.stop(command=f"STOP_RETURN_{pending_route_turn.upper()}_ON_2")

                        stop_timer = STOP_AFTER_ARUCO_STEPS
                        state = RobotState.STOP_BEFORE_ROUTE_TURN

                        print_state_change(
                            step_counter,
                            state,
                            (
                                f"powrót po zrzucie {last_dropoff_marker_id}: "
                                f"marker 2, skręt {pending_route_turn} do odbioru 3"
                            ),
                        )
                    else:
                        follow_line_or_stop(drive, down_result)

                # ----------------------------------------------------
                # 1B. Marker 2: decyzja trasy po odbiorze paczki
                # ----------------------------------------------------

                elif (
                    action_aruco_stable_counter >= ACTION_ARUCO_STABLE_FRAMES
                    and picked_package_color is not None
                    and action_aruco_candidate_id == ARUCO_ROUTE_DECISION_ID
                    and not route_marker_2_done
                ):
                    route_marker_2_done = True
                    last_aruco_id = ARUCO_ROUTE_DECISION_ID

                    action_aruco_candidate_id = None
                    action_aruco_stable_counter = 0

                    if picked_package_color == "yellow":
                        # Żółta paczka -> marker 5.
                        # Z mapy: na markerze 2 skręt w prawo.
                        pending_route_turn = "right"

                    elif picked_package_color == "red":
                        # Czerwona paczka -> marker 4.
                        # Z mapy: na markerze 2 skręt w lewo,
                        # potem na markerze 0 drugi skręt w lewo.
                        pending_route_turn = "left"

                    elif picked_package_color == "blue":
                        # Niebieska paczka -> marker 6.
                        # Z mapy: na markerze 2 też skręt w lewo.
                        # Marker 0 ma być wtedy zignorowany jako akcja.
                        pending_route_turn = "left"

                    else:
                        pending_route_turn = None

                    if pending_route_turn is not None:
                        drive.stop(command=f"STOP_BEFORE_ROUTE_TURN_{pending_route_turn.upper()}_ON_2")
                        drive.reset_controller()
                        drive.stop(command=f"STOP_BEFORE_ROUTE_TURN_{pending_route_turn.upper()}_ON_2")

                        stop_timer = STOP_AFTER_ARUCO_STEPS
                        state = RobotState.STOP_BEFORE_ROUTE_TURN

                        print_state_change(
                            step_counter,
                            state,
                            f"marker 2: paczka {picked_package_color}, skręt {pending_route_turn}",
                        )
                    else:
                        follow_line_or_stop(drive, down_result)

                # ----------------------------------------------------
                # 1C. Marker 0: drugi skręt w lewo tylko dla czerwonej paczki
                # ----------------------------------------------------

                elif (
                    action_aruco_stable_counter >= ACTION_ARUCO_STABLE_FRAMES
                    and picked_package_color == "red"
                    and route_marker_2_done
                    and not route_marker_0_done
                    and action_aruco_candidate_id == ARUCO_RED_SECOND_LEFT_ID
                ):
                    route_marker_0_done = True
                    last_aruco_id = ARUCO_RED_SECOND_LEFT_ID

                    action_aruco_candidate_id = None
                    action_aruco_stable_counter = 0

                    pending_route_turn = "left"

                    drive.stop(command="STOP_BEFORE_ROUTE_TURN_LEFT_ON_0")
                    drive.reset_controller()
                    drive.stop(command="STOP_BEFORE_ROUTE_TURN_LEFT_ON_0")

                    stop_timer = STOP_AFTER_ARUCO_STEPS
                    state = RobotState.STOP_BEFORE_ROUTE_TURN

                    print_state_change(
                        step_counter,
                        state,
                        "marker 0: czerwona paczka, drugi skręt w lewo",
                    )

                # ----------------------------------------------------
                # 1D. Markery 4/5/6: zatrzymanie w strefie zrzutu
                # ----------------------------------------------------

                elif (
                    action_aruco_stable_counter >= ACTION_ARUCO_STABLE_FRAMES
                    and picked_package_color is not None
                    and picked_dropoff_marker_id is not None
                    and action_aruco_candidate_id == picked_dropoff_marker_id
                ):
                    stopped_on_aruco_id = action_aruco_candidate_id
                    last_aruco_id = stopped_on_aruco_id

                    drive.stop(command=f"STOP_ON_DROPOFF_{stopped_on_aruco_id}")
                    drive.reset_controller()
                    drive.stop(command=f"STOP_ON_DROPOFF_{stopped_on_aruco_id}")

                    # Popychacz działa tylko tutaj.
                    package_actuator.enable()
                    package_actuator.open()

                    dropoff_empty_stable_counter = 0
                    dropoff_retract_timer = 0

                    action_aruco_candidate_id = None
                    action_aruco_stable_counter = 0

                    state = RobotState.DROPOFF_PUSH

                    print(
                        "[DROPOFF_START] "
                        f"step={step_counter}, marker={stopped_on_aruco_id}, "
                        f"name={marker_name(stopped_on_aruco_id)}, "
                        f"picked_package_color={picked_package_color}, "
                        f"target={picked_dropoff_target}. "
                        "Robot stoi i wysuwa popychacz."
                    )

                    print_state_change(
                        step_counter,
                        state,
                        f"wykryto właściwy marker zrzutu {stopped_on_aruco_id}, start popychacza",
                    )

                # ----------------------------------------------------
                # 1E. Marker 1: skręt w prawo tylko raz na początku
                # ----------------------------------------------------

                elif aruco_allowed and current_aruco_id == ARUCO_TURN_RIGHT_ID:
                    turn_right_marker_used = True
                    last_aruco_id = current_aruco_id

                    drive.stop(command="STOP_BEFORE_RIGHT_TURN")
                    drive.reset_controller()
                    drive.stop(command="STOP_BEFORE_RIGHT_TURN")

                    stop_timer = STOP_AFTER_ARUCO_STEPS
                    state = RobotState.STOP_AFTER_ARUCO

                    action_aruco_candidate_id = None
                    action_aruco_stable_counter = 0

                    print(
                        "[ARUCO_TURN] "
                        f"step={step_counter}, marker={current_aruco_id}. "
                        "Stop, potem pivot w prawo."
                    )

                    print_state_change(step_counter, state, f"wykryto marker skrętu {current_aruco_id}")

                # ----------------------------------------------------
                # 1F. Zwykłe śledzenie linii
                # ----------------------------------------------------

                else:
                    follow_line_or_stop(drive, down_result)

            # ========================================================
            # 2. Krótki stop po ArUco 1
            # ========================================================

            elif state == RobotState.STOP_AFTER_ARUCO:
                drive.stop(command="STOP_AFTER_ARUCO_TIMER")

                if stop_timer > 0:
                    stop_timer -= 1
                else:
                    turn_timer = RIGHT_TURN_STEPS
                    state = RobotState.TURN_RIGHT

                    print_state_change(step_counter, state, "koniec STOP_AFTER_ARUCO, start pivotu w prawo")

            # ========================================================
            # 3. Pivot w prawo po markerze 1
            # ========================================================

            elif state == RobotState.TURN_RIGHT:
                if turn_timer > 0:
                    pivot_right(drive)
                    turn_timer -= 1
                else:
                    drive.stop(command="STOP_AFTER_RIGHT_TURN")
                    drive.reset_controller()
                    drive.stop(command="STOP_AFTER_RIGHT_TURN")

                    recover_timer = RECOVER_LINE_MAX_STEPS
                    recover_stable_counter = 0
                    state = RobotState.RECOVER_LINE

                    print_state_change(step_counter, state, "koniec pivotu w prawo, start odzyskiwania linii")

            # ========================================================
            # 4. Skręt trasy po markerze 2 albo 0
            # ========================================================

            elif state == RobotState.STOP_BEFORE_ROUTE_TURN:
                drive.stop(command="STOP_BEFORE_ROUTE_TURN")

                if stop_timer > 0:
                    stop_timer -= 1
                else:
                    turn_timer = ROUTE_TURN_STEPS

                    if pending_route_turn == "left":
                        state = RobotState.ROUTE_TURN_LEFT
                        print_state_change(step_counter, state, "start skrętu trasy w lewo")
                    elif pending_route_turn == "right":
                        state = RobotState.ROUTE_TURN_RIGHT
                        print_state_change(step_counter, state, "start skrętu trasy w prawo")
                    else:
                        state = RobotState.FOLLOW_LINE
                        print_state_change(step_counter, state, "brak pending_route_turn, wracam do FOLLOW_LINE")

            elif state == RobotState.ROUTE_TURN_LEFT:
                if turn_timer > 0:
                    pivot_left(drive)
                    turn_timer -= 1
                else:
                    drive.stop(command="STOP_AFTER_ROUTE_LEFT")
                    drive.reset_controller()
                    drive.stop(command="STOP_AFTER_ROUTE_LEFT")

                    pending_route_turn = None

                    recover_timer = RECOVER_LINE_MAX_STEPS
                    recover_stable_counter = 0
                    state = RobotState.RECOVER_LINE

                    print_state_change(step_counter, state, "koniec skrętu trasy w lewo, start RECOVER_LINE")

            elif state == RobotState.ROUTE_TURN_RIGHT:
                if turn_timer > 0:
                    pivot_right(drive)
                    turn_timer -= 1
                else:
                    drive.stop(command="STOP_AFTER_ROUTE_RIGHT")
                    drive.reset_controller()
                    drive.stop(command="STOP_AFTER_ROUTE_RIGHT")

                    pending_route_turn = None

                    recover_timer = RECOVER_LINE_MAX_STEPS
                    recover_stable_counter = 0
                    state = RobotState.RECOVER_LINE

                    print_state_change(step_counter, state, "koniec skrętu trasy w prawo, start RECOVER_LINE")

            # ========================================================
            # 5. Odbiór paczki: stop + detekcja koloru
            # ========================================================

            elif state == RobotState.PICKUP_WAIT:
                drive.stop(command="PICKUP_WAIT_STOP")

                detected_color = up_result.detected_color

                if detected_color in PACKAGE_COLORS:
                    if pickup_color_candidate == detected_color:
                        pickup_color_stable_counter += 1
                    else:
                        pickup_color_candidate = detected_color
                        pickup_color_stable_counter = 1

                    if pickup_color_stable_counter >= PICKUP_COLOR_STABLE_FRAMES:
                        picked_package_color = detected_color
                        picked_dropoff_target = COLOR_TO_DROPOFF.get(detected_color)
                        picked_dropoff_marker_id = COLOR_TO_DROPOFF_MARKER_ID.get(detected_color)

                    print(
                        "[PICKUP_COLOR] "
                        f"step={step_counter}, "
                        f"detected={detected_color}, "
                        f"candidate={pickup_color_candidate}, "
                        f"stable={pickup_color_stable_counter}/{PICKUP_COLOR_STABLE_FRAMES}, "
                        f"picked={picked_package_color}, "
                        f"target={picked_dropoff_target}, "
                        f"target_marker={picked_dropoff_marker_id}"
                    )
                else:
                    pickup_color_candidate = None
                    pickup_color_stable_counter = 0

                if pickup_wait_timer > 0:
                    pickup_wait_timer -= 1

                can_start_backup = (
                    pickup_wait_timer <= 0
                    and (
                        not REQUIRE_PACKAGE_COLOR_BEFORE_180
                        or picked_package_color is not None
                    )
                )

                if can_start_backup:
                    drive.stop(command="STOP_BEFORE_BACKUP")
                    drive.reset_controller()
                    drive.stop(command="STOP_BEFORE_BACKUP")

                    backup_timer = BACKUP_AFTER_PICKUP_STEPS
                    state = RobotState.BACKUP_AFTER_PICKUP

                    print(
                        "[PICKUP_DONE] "
                        f"step={step_counter}, "
                        f"picked_package_color={picked_package_color}, "
                        f"target={picked_dropoff_target}, "
                        f"target_marker={picked_dropoff_marker_id}. "
                        "Start krótkiego cofnięcia."
                    )

                    print_state_change(step_counter, state, "paczka odebrana, start krótkiego cofnięcia")

                elif pickup_wait_timer <= 0 and REQUIRE_PACKAGE_COLOR_BEFORE_180:
                    if step_counter % 20 == 0:
                        print(
                            "[PICKUP_WAIT] "
                            f"step={step_counter}, czekam na poprawny kolor paczki. "
                            f"camera_up_color={up_result.detected_color}, "
                            f"area={up_result.object_area:.1f}"
                        )

            # ========================================================
            # 6. Krótkie cofnięcie po odebraniu paczki
            # ========================================================

            elif state == RobotState.BACKUP_AFTER_PICKUP:
                if backup_timer > 0:
                    backup_after_pickup(drive)
                    backup_timer -= 1
                else:
                    drive.stop(command="STOP_AFTER_BACKUP")
                    drive.reset_controller()
                    drive.stop(command="STOP_AFTER_BACKUP")

                    turn_180_timer = TURN_180_TARGET_STEPS
                    turn_180_elapsed_steps = 0
                    turn_180_line_stable_counter = 0

                    state = RobotState.TURN_180

                    print(
                        "[BACKUP_DONE] "
                        f"step={step_counter}. Koniec cofnięcia, start obrotu 180."
                    )

                    print_state_change(step_counter, state, "koniec cofnięcia, start obrotu 180")

            # ========================================================
            # 6B. Krótkie cofnięcie po zrzucie paczki
            # ========================================================

            elif state == RobotState.BACKUP_AFTER_DROPOFF:
                if backup_timer > 0:
                    backup_after_dropoff(drive)
                    backup_timer -= 1
                else:
                    drive.stop(command="STOP_AFTER_DROPOFF_BACKUP")
                    drive.reset_controller()
                    drive.stop(command="STOP_AFTER_DROPOFF_BACKUP")

                    turn_180_timer = TURN_180_TARGET_STEPS
                    turn_180_elapsed_steps = 0
                    turn_180_line_stable_counter = 0

                    state = RobotState.TURN_180

                    print(
                        "[DROPOFF_BACKUP_DONE] "
                        f"step={step_counter}. Koniec cofnięcia po zrzucie, start obrotu 180."
                    )

                    print_state_change(step_counter, state, "po zrzucie: koniec cofnięcia, start obrotu 180")

            # ========================================================
            # 7. Obrót 180 stopni
            # ========================================================

            elif state == RobotState.TURN_180:
                if turn_180_timer > 0:
                    pivot_180(drive)

                    turn_180_timer -= 1
                    turn_180_elapsed_steps += 1

                    can_check_line = turn_180_elapsed_steps >= TURN_180_MIN_STEPS_BEFORE_LINE_CHECK
                    line_good, line_reason = is_line_good_for_180_stop(down_result)

                    if can_check_line and line_good:
                        turn_180_line_stable_counter += 1
                    else:
                        turn_180_line_stable_counter = 0

                    if DEBUG_PRINT_TURN_180_CHECK:
                        print_turn_180_check(
                            step_counter=step_counter,
                            elapsed=turn_180_elapsed_steps,
                            remaining=turn_180_timer,
                            down_result=down_result,
                            can_check_line=can_check_line,
                            line_good=line_good,
                            reason=line_reason,
                            stable_counter=turn_180_line_stable_counter,
                        )

                    if turn_180_line_stable_counter >= TURN_180_LINE_STABLE_FRAMES:
                        drive.stop(command="STOP_180_LINE_FOUND")
                        drive.reset_controller()
                        drive.stop(command="STOP_180_LINE_FOUND")

                        action_aruco_candidate_id = None
                        action_aruco_stable_counter = 0

                        recover_timer = RECOVER_LINE_MAX_STEPS
                        recover_stable_counter = 0
                        state = RobotState.RECOVER_LINE

                        print(
                            "[TURN_180_DONE_BY_LINE] "
                            f"step={step_counter}, "
                            f"elapsed={turn_180_elapsed_steps}, "
                            f"remaining={turn_180_timer}, "
                            f"line_error={format_float(down_result.line_error, 4)}, "
                            f"angleV={format_float(get_line_angle_from_vertical(down_result), 1)}."
                        )

                        print_state_change(
                            step_counter,
                            state,
                            "obrót 180 zakończony przez wykrycie poprawnie ustawionej linii, start RECOVER_LINE",
                        )
                else:
                    drive.stop(command="STOP_AFTER_180_TIMER")
                    drive.reset_controller()
                    drive.stop(command="STOP_AFTER_180_TIMER")

                    recover_timer = RECOVER_LINE_MAX_STEPS
                    recover_stable_counter = 0
                    state = RobotState.RECOVER_LINE

                    print_state_change(step_counter, state, "koniec obrotu 180 przez timer, start odzyskiwania linii")

                    # ========================================================
            # 8. Powolne łapanie linii po skręcie / obrocie
            # ========================================================

            elif state == RobotState.RECOVER_LINE:
                # ----------------------------------------------------
                # WAŻNE:
                # Po skręcie / obrocie robot może jeszcze być w stanie
                # RECOVER_LINE, ale fizycznie może już dojechać do markera
                # skrzyżowania. Dlatego markery trasy podczas powrotu
                # też muszą być obsłużone tutaj, a nie tylko w FOLLOW_LINE.
                # ----------------------------------------------------

                # ----------------------------------------------------
                # Powrót po czerwonym zrzucie:
                # marker 0 -> skręt w prawo.
                # To zabezpiecza sytuację, gdy marker 0 zostanie zauważony
                # jeszcze podczas RECOVER_LINE.
                # ----------------------------------------------------

                return_marker_0_detected_in_recover = (
                    returning_to_pickup
                    and last_dropoff_marker_id == ARUCO_DROPOFF_RED_ID
                    and not return_marker_0_done
                    and aruco_allowed
                    and current_aruco_id == ARUCO_RED_SECOND_LEFT_ID
                    and is_action_aruco_close_enough(down_result)
                )

                # ----------------------------------------------------
                # Powrót po zrzucie:
                # marker 2 -> skręt w stronę odbioru paczki, czyli markera 3.
                #
                # Dla powrotu z:
                # - markera 5, czyli żółta paczka -> skręt w lewo,
                # - markera 6, czyli niebieska paczka -> skręt w prawo,
                # - markera 4, czyli czerwona paczka -> skręt w prawo.
                #
                # Bez tego robot może przejechać marker 2 prosto, jeśli
                # jeszcze nie zdążył przejść z RECOVER_LINE do FOLLOW_LINE.
                # ----------------------------------------------------

                return_marker_2_detected_in_recover = (
                    returning_to_pickup
                    and not return_marker_2_done
                    and aruco_allowed
                    and current_aruco_id == ARUCO_ROUTE_DECISION_ID
                    and is_action_aruco_close_enough(down_result)
                )

                # ----------------------------------------------------
                # Zrzut paczki może wypaść jeszcze podczas RECOVER_LINE.
                # To jest poprawka ogólna dla markerów 4/5/6,
                # a nie specjalny wyjątek dla niebieskiej paczki.
                # ----------------------------------------------------

                dropoff_marker_detected_in_recover = (
                    picked_package_color is not None
                    and picked_dropoff_marker_id is not None
                    and aruco_allowed
                    and current_aruco_id == picked_dropoff_marker_id
                    and is_action_aruco_close_enough(down_result)
                )

                # ----------------------------------------------------
                # 8A. Powrót po czerwonym zrzucie: marker 0
                # ----------------------------------------------------

                if return_marker_0_detected_in_recover:
                    return_marker_0_done = True
                    last_aruco_id = ARUCO_RED_SECOND_LEFT_ID

                    action_aruco_candidate_id = None
                    action_aruco_stable_counter = 0

                    pending_route_turn = "right"

                    drive.stop(command="STOP_RETURN_RIGHT_ON_0_FROM_RECOVER")
                    drive.reset_controller()
                    drive.stop(command="STOP_RETURN_RIGHT_ON_0_FROM_RECOVER")

                    stop_timer = STOP_AFTER_ARUCO_STEPS
                    state = RobotState.STOP_BEFORE_ROUTE_TURN

                    print_state_change(
                        step_counter,
                        state,
                        "RECOVER_LINE: powrót po czerwonym zrzucie, marker 0, skręt w prawo",
                    )

                # ----------------------------------------------------
                # 8B. Powrót po zrzucie: marker 2
                # ----------------------------------------------------

                elif return_marker_2_detected_in_recover:
                    return_marker_2_done = True
                    last_aruco_id = ARUCO_ROUTE_DECISION_ID

                    action_aruco_candidate_id = None
                    action_aruco_stable_counter = 0

                    if last_dropoff_marker_id == ARUCO_DROPOFF_YELLOW_ID:
                        # Powrót z markera 5: skręt w lewo do odbioru 3.
                        pending_route_turn = "left"

                    elif last_dropoff_marker_id in (
                        ARUCO_DROPOFF_BLUE_ID,
                        ARUCO_DROPOFF_RED_ID,
                    ):
                        # Powrót z markera 6 albo 4: skręt w prawo do odbioru 3.
                        pending_route_turn = "right"

                    else:
                        pending_route_turn = None

                    if pending_route_turn is not None:
                        drive.stop(command=f"STOP_RETURN_{pending_route_turn.upper()}_ON_2_FROM_RECOVER")
                        drive.reset_controller()
                        drive.stop(command=f"STOP_RETURN_{pending_route_turn.upper()}_ON_2_FROM_RECOVER")

                        stop_timer = STOP_AFTER_ARUCO_STEPS
                        state = RobotState.STOP_BEFORE_ROUTE_TURN

                        print_state_change(
                            step_counter,
                            state,
                            (
                                f"RECOVER_LINE: powrót po zrzucie {last_dropoff_marker_id}, "
                                f"marker 2, skręt {pending_route_turn} do odbioru 3"
                            ),
                        )
                    else:
                        recover_line_slow(drive, line_error)

                # ----------------------------------------------------
                # 8C. Zrzut paczki wykryty jeszcze podczas RECOVER_LINE
                # ----------------------------------------------------

                elif dropoff_marker_detected_in_recover:
                    stopped_on_aruco_id = current_aruco_id
                    last_aruco_id = stopped_on_aruco_id

                    drive.stop(command=f"STOP_ON_DROPOFF_{stopped_on_aruco_id}_FROM_RECOVER")
                    drive.reset_controller()
                    drive.stop(command=f"STOP_ON_DROPOFF_{stopped_on_aruco_id}_FROM_RECOVER")

                    # Popychacz działa tylko tutaj, tak jak w normalnym zrzucie.
                    package_actuator.enable()
                    package_actuator.open()

                    dropoff_empty_stable_counter = 0
                    dropoff_retract_timer = 0

                    action_aruco_candidate_id = None
                    action_aruco_stable_counter = 0

                    state = RobotState.DROPOFF_PUSH

                    print(
                        "[DROPOFF_START_FROM_RECOVER] "
                        f"step={step_counter}, marker={stopped_on_aruco_id}, "
                        f"name={marker_name(stopped_on_aruco_id)}, "
                        f"picked_package_color={picked_package_color}, "
                        f"target={picked_dropoff_target}. "
                        "Marker zrzutu wykryty podczas RECOVER_LINE."
                    )

                    print_state_change(
                        step_counter,
                        state,
                        f"wykryto właściwy marker zrzutu {stopped_on_aruco_id} podczas RECOVER_LINE",
                    )

                # ----------------------------------------------------
                # 8D. Normalne odzyskiwanie linii
                # ----------------------------------------------------

                elif line_error is not None:
                    recover_line_slow(drive, line_error)

                    if abs(line_error) <= RECOVER_GOOD_ERROR:
                        recover_stable_counter += 1
                    else:
                        recover_stable_counter = 0

                    if recover_stable_counter >= RECOVER_STABLE_FRAMES:
                        drive.stop(command="STOP_AFTER_LINE_RECOVERED")
                        drive.reset_controller()
                        drive.stop(command="STOP_AFTER_LINE_RECOVERED")

                        ignore_aruco_timer = IGNORE_ARUCO_AFTER_TURN_STEPS
                        ignored_aruco_id = last_aruco_id

                        state = RobotState.FOLLOW_LINE

                        print_state_change(
                            step_counter,
                            state,
                            (
                                "linia złapana, "
                                f"ignore_aruco_timer={IGNORE_ARUCO_AFTER_TURN_STEPS}, "
                                f"ignored_aruco_id={ignored_aruco_id}"
                            ),
                        )

                # ----------------------------------------------------
                # 8E. Brak linii
                # ----------------------------------------------------

                else:
                    drive.stop(command="RECOVER_STOP_NO_LINE")
                    recover_stable_counter = 0

                # ----------------------------------------------------
                # 8F. Timeout odzyskiwania linii
                # ----------------------------------------------------

                if state == RobotState.RECOVER_LINE:
                    recover_timer -= 1

                    if recover_timer <= 0:
                        drive.stop(command="STOP_RECOVER_TIMEOUT")
                        drive.reset_controller()
                        drive.stop(command="STOP_RECOVER_TIMEOUT")

                        ignore_aruco_timer = IGNORE_ARUCO_AFTER_TURN_STEPS
                        ignored_aruco_id = last_aruco_id

                        state = RobotState.FOLLOW_LINE

                        print_state_change(
                            step_counter,
                            state,
                            f"timeout odzyskiwania linii, ignored_aruco_id={ignored_aruco_id}",
                        )

            # ========================================================
            # 9. Zrzut paczki: wysuwanie i czekanie aż paczka zniknie z camera_up
            # ========================================================

            elif state == RobotState.DROPOFF_PUSH:
                drive.stop(command=f"DROPOFF_WAIT_PACKAGE_GONE_{stopped_on_aruco_id}")

                if up_result.detected_color is None:
                    dropoff_empty_stable_counter += 1
                else:
                    dropoff_empty_stable_counter = 0

                if step_counter % 5 == 0:
                    print(
                        "[DROPOFF_WAIT] "
                        f"step={step_counter}, "
                        f"camera_up_color={up_result.detected_color}, "
                        f"empty_stable={dropoff_empty_stable_counter}/{DROPOFF_EMPTY_STABLE_FRAMES}"
                    )

                if dropoff_empty_stable_counter >= DROPOFF_EMPTY_STABLE_FRAMES:
                    package_actuator.close()
                    dropoff_retract_timer = DROPOFF_RETRACT_STEPS
                    state = RobotState.DROPOFF_RETRACT

                    print_state_change(
                        step_counter,
                        state,
                        "paczka zniknęła z camera_up, chowam popychacz",
                    )

            # ========================================================
            # 10. Chowanie popychacza po zrzucie
            # ========================================================

            elif state == RobotState.DROPOFF_RETRACT:
                drive.stop(command=f"DROPOFF_RETRACT_{stopped_on_aruco_id}")

                if dropoff_retract_timer > 0:
                    dropoff_retract_timer -= 1
                else:
                    package_actuator.disable_and_brake()

                    # Zrzut zakończony. Robot nie wiezie już paczki,
                    # więc ma wracać do markera odbioru 3.
                    last_dropoff_marker_id = stopped_on_aruco_id
                    returning_to_pickup = True
                    return_marker_0_done = False
                    return_marker_2_done = False

                    picked_package_color = None
                    picked_dropoff_target = None
                    picked_dropoff_marker_id = None
                    pickup_color_candidate = None
                    pickup_color_stable_counter = 0

                    route_marker_2_done = False
                    route_marker_0_done = False
                    pending_route_turn = None

                    action_aruco_candidate_id = None
                    action_aruco_stable_counter = 0

                    backup_timer = BACKUP_AFTER_PICKUP_STEPS
                    state = RobotState.BACKUP_AFTER_DROPOFF

                    print_state_change(
                        step_counter,
                        state,
                        (
                            f"zrzut na markerze {last_dropoff_marker_id} zakończony, "
                            "start cofnięcia i powrotu do odbioru 3"
                        ),
                    )

            # ========================================================
            # 11. Awaryjne zatrzymanie końcowe, zostawione dla kompatybilności
            # ========================================================

            elif state == RobotState.STOP_ON_ARUCO:
                drive.stop(command=f"STOP_ON_ARUCO_{stopped_on_aruco_id}")

        # ========================================================
        # Debug w konsoli
        # ========================================================

        if (
            step_counter % DEBUG_EVERY_STEPS == 0
            or current_aruco_id is not None
            or lidar_event is not None
            or lidar_result.stop_required
            or state in (
                RobotState.PICKUP_WAIT,
                RobotState.BACKUP_AFTER_PICKUP,
                RobotState.BACKUP_AFTER_DROPOFF,
                RobotState.TURN_180,
                RobotState.STOP_BEFORE_ROUTE_TURN,
                RobotState.ROUTE_TURN_LEFT,
                RobotState.ROUTE_TURN_RIGHT,
                RobotState.DROPOFF_PUSH,
                RobotState.DROPOFF_RETRACT,
            )
        ):
            print_debug(
                step_counter=step_counter,
                state=state,
                drive=drive,
                down_result=down_result,
                up_result=up_result,
                last_aruco_id=last_aruco_id,
                stopped_on_aruco_id=stopped_on_aruco_id,
                action_aruco_candidate_id=action_aruco_candidate_id,
                action_aruco_stable_counter=action_aruco_stable_counter,
                stop_timer=stop_timer,
                turn_timer=turn_timer,
                pickup_wait_timer=pickup_wait_timer,
                backup_timer=backup_timer,
                turn_180_timer=turn_180_timer,
                turn_180_elapsed_steps=turn_180_elapsed_steps,
                turn_180_line_stable_counter=turn_180_line_stable_counter,
                recover_timer=recover_timer,
                recover_stable_counter=recover_stable_counter,
                dropoff_empty_stable_counter=dropoff_empty_stable_counter,
                dropoff_retract_timer=dropoff_retract_timer,
                ignore_aruco_timer=ignore_aruco_timer,
                ignored_aruco_id=ignored_aruco_id,
                aruco_allowed=aruco_allowed,
                turn_right_marker_used=turn_right_marker_used,
                route_marker_2_done=route_marker_2_done,
                route_marker_0_done=route_marker_0_done,
                pending_route_turn=pending_route_turn,
                pickup_color_candidate=pickup_color_candidate,
                pickup_color_stable_counter=pickup_color_stable_counter,
                picked_package_color=picked_package_color,
                picked_dropoff_marker_id=picked_dropoff_marker_id,
            )

            print("[LIDAR_DEBUG] " + lidar_safety.format_debug_line())

        # ========================================================
        # Podgląd OpenCV
        # ========================================================

        if SHOW_WINDOWS:
            cv.imshow("camera_down_debug", down_result.debug_image)
            cv.imshow("camera_down_mask", down_result.line_mask)

            cv.imshow("camera_up_debug", up_result.debug_image)
            cv.imshow("camera_up_mask", up_result.color_mask)

            key = cv.waitKey(1)
            if key == 27:
                break

    drive.stop(command="MAIN_EXIT_STOP")
    package_actuator.disable_and_brake()
    cv.destroyAllWindows()


if __name__ == "__main__":
    main()