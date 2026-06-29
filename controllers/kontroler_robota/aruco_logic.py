# ============================================================
# LOGIKA WYBORU I INTERPRETACJI MARKERÓW ARUCO
# ============================================================

from mission_config import *


def get_marker_y_ratio(down_result):
    if down_result.aruco_center is None:
        return None

    if down_result.debug_image is None:
        return None

    height = down_result.debug_image.shape[0]
    if height <= 0:
        return None

    return down_result.aruco_center[1] / height


def get_line_angle_from_vertical(down_result):
    return getattr(down_result, "line_angle_from_vertical_deg", None)


def get_aruco_detections(down_result):
    """
    Zwraca słownik ID -> środek markera.
    Działa też ze starszą wersją VisionDown, która zwracała tylko jeden marker.
    """

    detections = getattr(down_result, "aruco_detections", None)

    if detections:
        return detections

    if down_result.aruco_id is not None and down_result.aruco_center is not None:
        return {down_result.aruco_id: down_result.aruco_center}

    return {}


def select_aruco_for_mission(
    down_result,
    picked_package_color,
    picked_dropoff_marker_id,
    turn_right_marker_used,
    route_marker_2_done,
    route_marker_0_done,
    returning_to_pickup=False,
    last_dropoff_marker_id=None,
    return_marker_0_done=False,
    return_marker_2_done=False,
):
    """
    Kamera może widzieć kilka markerów naraz. Ten selektor wybiera marker ważny
    dla aktualnego etapu misji, zamiast brać pierwszy marker zwrócony przez OpenCV.
    """

    detections = get_aruco_detections(down_result)

    if not detections:
        return None, None

    # Powrót po zrzucie: najpierw wracamy do odbioru 3, ale na trasie
    # musimy obsłużyć skrzyżowania 0/2, żeby robot nie pojechał w złą odnogę.
    if returning_to_pickup:
        # Najpierw obsługujemy skrzyżowania, dopiero potem pickup 3.
        # Inaczej marker 3 może "ukraść" priorytet i robot nie skręci na 0 albo 2.

        # Po czerwonym zrzucie 4 wracamy przez marker 0 i tam trzeba skręcić w prawo.
        if (
            last_dropoff_marker_id == ARUCO_DROPOFF_RED_ID
            and not return_marker_0_done
            and ARUCO_RED_SECOND_LEFT_ID in detections
        ):
            return ARUCO_RED_SECOND_LEFT_ID, detections[ARUCO_RED_SECOND_LEFT_ID]

        # Każdy powrót do punktu odbioru przechodzi przez marker 2.
        if not return_marker_2_done and ARUCO_ROUTE_DECISION_ID in detections:
            return ARUCO_ROUTE_DECISION_ID, detections[ARUCO_ROUTE_DECISION_ID]

        # Pickup 3 dopiero na końcu, gdy nie ma już skrzyżowania do obsłużenia.
        if ARUCO_PICKUP_ID in detections:
            return ARUCO_PICKUP_ID, detections[ARUCO_PICKUP_ID]

        marker_id = next(iter(detections.keys()))
        return marker_id, detections[marker_id]

    # Przed odbiorem paczki: najpierw pickup 3, potem startowy skręt 1.
    if picked_package_color is None:
        if ARUCO_PICKUP_ID in detections:
            return ARUCO_PICKUP_ID, detections[ARUCO_PICKUP_ID]

        if not turn_right_marker_used and ARUCO_TURN_RIGHT_ID in detections:
            return ARUCO_TURN_RIGHT_ID, detections[ARUCO_TURN_RIGHT_ID]

        marker_id = next(iter(detections.keys()))
        return marker_id, detections[marker_id]

    # Po odbiorze paczki: najpierw marker decyzyjny 2.
    if not route_marker_2_done and ARUCO_ROUTE_DECISION_ID in detections:
        return ARUCO_ROUTE_DECISION_ID, detections[ARUCO_ROUTE_DECISION_ID]

    # Czerwona paczka ma dodatkowy skręt w lewo na markerze 0.
    if (
        picked_package_color == "red"
        and route_marker_2_done
        and not route_marker_0_done
        and ARUCO_RED_SECOND_LEFT_ID in detections
    ):
        return ARUCO_RED_SECOND_LEFT_ID, detections[ARUCO_RED_SECOND_LEFT_ID]

    # Potem szukamy właściwego markera zrzutu dla wybranego koloru.
    if picked_dropoff_marker_id is not None and picked_dropoff_marker_id in detections:
        return picked_dropoff_marker_id, detections[picked_dropoff_marker_id]

    # Marker 1 może działać tylko raz, na początku.
    if not turn_right_marker_used and ARUCO_TURN_RIGHT_ID in detections:
        return ARUCO_TURN_RIGHT_ID, detections[ARUCO_TURN_RIGHT_ID]

    marker_id = next(iter(detections.keys()))
    return marker_id, detections[marker_id]


def apply_selected_aruco(down_result, marker_id, marker_center):
    down_result.aruco_id = marker_id
    down_result.aruco_center = marker_center


def is_action_aruco_close_enough(down_result) -> bool:
    if down_result.aruco_center is None:
        return False

    y_ratio = get_marker_y_ratio(down_result)

    if y_ratio is None:
        return True

    return y_ratio >= ACTION_ARUCO_MIN_CENTER_Y_RATIO


def is_line_good_for_180_stop(down_result):
    line_error = down_result.line_error
    line_angle = get_line_angle_from_vertical(down_result)

    if line_error is None:
        return False, "line_error=None"

    if abs(line_error) > TURN_180_GOOD_LINE_ERROR:
        return (
            False,
            f"line_error too high {line_error:+.3f} > {TURN_180_GOOD_LINE_ERROR:.3f}",
        )

    if line_angle is None:
        return False, "line_angle=None"

    if line_angle > TURN_180_GOOD_LINE_ANGLE_FROM_VERTICAL:
        return (
            False,
            f"line angle too high {line_angle:.1f} > "
            f"{TURN_180_GOOD_LINE_ANGLE_FROM_VERTICAL:.1f}",
        )

    return True, f"line OK, error={line_error:+.3f}, angleV={line_angle:.1f}"


def marker_name(marker_id):
    if marker_id == ARUCO_TURN_RIGHT_ID:
        return "1 / START_CROSS_RIGHT"
    if marker_id == ARUCO_ROUTE_DECISION_ID:
        return "2 / ROUTE_DECISION"
    if marker_id == ARUCO_RED_SECOND_LEFT_ID:
        return "0 / RED_SECOND_LEFT"
    if marker_id == ARUCO_PICKUP_ID:
        return "3 / PICKUP"
    if marker_id == ARUCO_DROPOFF_RED_ID:
        return "4 / DROPOFF_RED"
    if marker_id == ARUCO_DROPOFF_YELLOW_ID:
        return "5 / DROPOFF_YELLOW"
    if marker_id == ARUCO_DROPOFF_BLUE_ID:
        return "6 / DROPOFF_BLUE"
    if marker_id == 7:
        return "7 / SAFE_ZONE"
    if marker_id == 8:
        return "8 / SAFE_ZONE"
    if marker_id == 9:
        return "9 / SAFE_ZONE"
    if marker_id is None:
        return "None"
    return "UNKNOWN"

