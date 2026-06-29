# ============================================================
# KONFIGURACJA MISJI ROBOTA AGV
# ============================================================
# Ten plik zawiera tylko stałe. Nie ma tutaj logiki sterowania.

CAMERA_DOWN_NAME = "camera_down"
CAMERA_UP_NAME = "camera_up"

SHOW_WINDOWS = True


# ============================================================
# DEBUG
# ============================================================

DEBUG_EVERY_STEPS = 5
DEBUG_PRINT_EVERY_ARUCO_FRAME = True
DEBUG_PRINT_TURN_180_CHECK = True


# ============================================================
# MARKERY NA MAPIE
# ============================================================

ARUCO_TURN_RIGHT_ID = 1          # pierwsze skrzyżowanie po starcie, używane tylko raz
ARUCO_ROUTE_DECISION_ID = 2      # skrzyżowanie po odbiorze paczki
ARUCO_RED_SECOND_LEFT_ID = 0     # drugi skręt w lewo dla czerwonej paczki

ARUCO_PICKUP_ID = 3              # odbiór paczki

ARUCO_DROPOFF_RED_ID = 4         # czerwona paczka -> marker 4
ARUCO_DROPOFF_YELLOW_ID = 5      # żółta paczka -> marker 5
ARUCO_DROPOFF_BLUE_ID = 6        # niebieska paczka -> marker 6

# Aliasy, gdyby gdzieś w debugach została stara nomenklatura A/B/C.
ARUCO_DROPOFF_A_ID = ARUCO_DROPOFF_YELLOW_ID
ARUCO_DROPOFF_B_ID = ARUCO_DROPOFF_RED_ID
ARUCO_DROPOFF_C_ID = ARUCO_DROPOFF_BLUE_ID

ARUCO_DROPOFF_IDS = {
    ARUCO_DROPOFF_RED_ID,
    ARUCO_DROPOFF_YELLOW_ID,
    ARUCO_DROPOFF_BLUE_ID,
}

ARUCO_ACTION_IDS = {
    ARUCO_PICKUP_ID,
    ARUCO_ROUTE_DECISION_ID,
    ARUCO_RED_SECOND_LEFT_ID,
    ARUCO_DROPOFF_RED_ID,
    ARUCO_DROPOFF_YELLOW_ID,
    ARUCO_DROPOFF_BLUE_ID,
}


# ============================================================
# PACZKI
# ============================================================

PACKAGE_COLORS = {"red", "yellow", "blue"}

COLOR_TO_DROPOFF = {
    "red": "RED / marker 4",
    "yellow": "YELLOW / marker 5",
    "blue": "BLUE / marker 6",
}

COLOR_TO_DROPOFF_MARKER_ID = {
    "red": ARUCO_DROPOFF_RED_ID,
    "yellow": ARUCO_DROPOFF_YELLOW_ID,
    "blue": ARUCO_DROPOFF_BLUE_ID,
}


# ============================================================
# PARAMETRY ZATRZYMANIA NA MARKERACH AKCJI
# ============================================================

ACTION_ARUCO_STABLE_FRAMES = 1
ACTION_ARUCO_MIN_CENTER_Y_RATIO = 0.0


# ============================================================
# PARAMETRY ODBIORU PACZKI
# ============================================================

PICKUP_WAIT_STEPS = 200
PICKUP_COLOR_STABLE_FRAMES = 3
REQUIRE_PACKAGE_COLOR_BEFORE_180 = True


# ============================================================
# PARAMETRY ZRZUTU PACZKI
# ============================================================

# Po dojechaniu do markera zrzutu popychacz zostaje wysunięty.
# Robot stoi aż camera_up przestanie widzieć paczkę przez kilka klatek.
DROPOFF_EMPTY_STABLE_FRAMES = 8

# Ile kroków dajemy na powrót popychacza po komendzie close().
DROPOFF_RETRACT_STEPS = 45


# ============================================================
# KRÓTKIE COFNIĘCIE PO ODEBRANIU PACZKI
# ============================================================

BACKUP_AFTER_PICKUP_STEPS = 40
BACKUP_SPEED_SCALE = 0.16


# ============================================================
# PARAMETRY MANEWRU SKRĘTU W PRAWO NA MARKERZE 1
# ============================================================

STOP_AFTER_ARUCO_STEPS = 15
RIGHT_TURN_STEPS = 60

PIVOT_SPEED = 2.0

RIGHT_TURN_LEFT_WHEEL_SPEED = +PIVOT_SPEED
RIGHT_TURN_RIGHT_WHEEL_SPEED = -PIVOT_SPEED


# ============================================================
# PARAMETRY SKRĘTÓW NA TRASIE PO ODBIORZE PACZKI
# ============================================================

ROUTE_TURN_STEPS = RIGHT_TURN_STEPS

LEFT_TURN_LEFT_WHEEL_SPEED = -PIVOT_SPEED
LEFT_TURN_RIGHT_WHEEL_SPEED = +PIVOT_SPEED


# ============================================================
# PARAMETRY OBROTU 180 STOPNI PO ODBIORZE PACZKI
# ============================================================

TURN_180_TARGET_STEPS = 160
TURN_180_MIN_STEPS_BEFORE_LINE_CHECK = 80
TURN_180_GOOD_LINE_ERROR = 0.25
TURN_180_GOOD_LINE_ANGLE_FROM_VERTICAL = 15.0
TURN_180_LINE_STABLE_FRAMES = 4

TURN_180_PIVOT_SPEED = 1.6
TURN_180_LEFT_WHEEL_SPEED = +TURN_180_PIVOT_SPEED
TURN_180_RIGHT_WHEEL_SPEED = -TURN_180_PIVOT_SPEED


# ============================================================
# ŁAPANIE LINII PO SKRĘCIE / OBROCIE
# ============================================================

RECOVER_LINE_MAX_STEPS = 120

RECOVER_STABLE_FRAMES = 10
RECOVER_GOOD_ERROR = 0.25

RECOVER_BASE_SPEED = -1.00
RECOVER_TURN_GAIN = 1.20
RECOVER_MAX_TURN = 0.75

LINE_TURN_SIGN = +1.0

IGNORE_ARUCO_AFTER_TURN_STEPS = 90
