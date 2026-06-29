from controller import Robot, Motor
import numpy as np


# ============================================================
# Konfiguracja napędu różnicowego
# ============================================================

DRIVE_SIGN = -1.0

MAX_WHEEL_SPEED = np.pi * 2.5

ERROR_DEADBAND = 0.001

# Regulator PD do line followera
KP = 0.45
KD = 5
STEER_FILTER = 0.45

BASE_SPEED = 0.35
MIN_SPEED = 0.18
SEARCH_SPEED = 0.22

# Zwalnianie na zakrętach
SPEED_CURVE_GAIN = 0.45
SPEED_D_GAIN = 0.15


class DriveBase:
    def __init__(self, robot: Robot):
        self.robot = robot

        # ====================================================
        # Twój robot ma tylko te dwa silniki
        # ====================================================
        self.left_motor = self.robot.getDevice("left_motor")
        self.right_motor = self.robot.getDevice("right_motor")

        if self.left_motor is None:
            raise RuntimeError('[DriveBase] Nie znaleziono urządzenia "left_motor"')

        if self.right_motor is None:
            raise RuntimeError('[DriveBase] Nie znaleziono urządzenia "right_motor"')

        print('[DriveBase] Found device: left_motor')
        print('[DriveBase] Found device: right_motor')
        print('[DriveBase] Mode: differential drive, no steering hinges')

        # Silniki jazdy w trybie prędkości
        self.left_motor.setPosition(float("inf"))
        self.right_motor.setPosition(float("inf"))

        self.left_motor.setVelocity(0.0)
        self.right_motor.setVelocity(0.0)

        # Pamięć regulatora
        self.prev_error = 0.0
        self.prev_steer = 0.0
        self.last_seen_sign = 1.0

        # ====================================================
        # Debug napędu
        # ====================================================
        self.last_command = "INIT"
        self.last_left_speed = 0.0
        self.last_right_speed = 0.0
        self.last_line_error = None
        self.last_derivative = 0.0
        self.last_steer = 0.0
        self.last_speed_scale = 0.0
        self.last_detected_bands = 0

    # ============================================================
    # Funkcje pomocnicze
    # ============================================================

    def _clamp(self, value: float, min_value: float, max_value: float) -> float:
        return max(min_value, min(max_value, value))

    def _save_debug_command(
        self,
        command: str,
        left_speed: float,
        right_speed: float,
        speed_scale: float = 0.0
    ):
        self.last_command = command
        self.last_left_speed = float(left_speed)
        self.last_right_speed = float(right_speed)
        self.last_speed_scale = float(speed_scale)

    def get_debug_status(self) -> dict:
        """
        Zwraca ostatnią komendę wysłaną do napędu.

        Dzięki temu w kontroler_robota.py można wydrukować:
        - czy robot ma stać,
        - czy ma jechać po linii,
        - jakie są zadane prędkości lewego i prawego koła.
        """

        return {
            "command": self.last_command,
            "left_speed": self.last_left_speed,
            "right_speed": self.last_right_speed,
            "line_error": self.last_line_error,
            "derivative": self.last_derivative,
            "steer": self.last_steer,
            "speed_scale": self.last_speed_scale,
            "detected_bands": self.last_detected_bands,
        }

    # ============================================================
    # Podstawowe sterowanie
    # ============================================================

    def stop(self, command: str = "STOP"):
        self.set_speed_raw(0.0, 0.0, command=command)

    def set_speed_raw(
        self,
        left_speed: float,
        right_speed: float,
        command: str = "RAW"
    ):
        """
        Surowe sterowanie prędkościami kół.

        Uwaga:
        Ta funkcja NIE używa DRIVE_SIGN.
        Jest używana np. do pivotu, gdzie ręcznie podajemy znaki kół.
        """

        left_speed = self._clamp(left_speed, -MAX_WHEEL_SPEED, MAX_WHEEL_SPEED)
        right_speed = self._clamp(right_speed, -MAX_WHEEL_SPEED, MAX_WHEEL_SPEED)

        self.left_motor.setVelocity(left_speed)
        self.right_motor.setVelocity(right_speed)

        self._save_debug_command(
            command=command,
            left_speed=left_speed,
            right_speed=right_speed,
            speed_scale=0.0
        )

    def set_forward_speed(
        self,
        speed_scale: float,
        command: str = "FORWARD"
    ):
        """
        Jazda prosto.

        speed_scale:
            +1.0 -> jazda do przodu
             0.0 -> stop
            -1.0 -> jazda do tyłu
        """

        speed_scale = self._clamp(speed_scale, -1.0, 1.0)

        speed = DRIVE_SIGN * MAX_WHEEL_SPEED * speed_scale

        self.left_motor.setVelocity(speed)
        self.right_motor.setVelocity(speed)

        self._save_debug_command(
            command=command,
            left_speed=speed,
            right_speed=speed,
            speed_scale=speed_scale
        )

    def set_steering(self, steer_scale: float):
        """
        Funkcja zostaje dla kompatybilności z kontroler_robota.py.

        Twój robot nie ma osobnych silników skrętu, więc tutaj nic nie robimy.
        Skręt realizujemy różnicą prędkości lewego i prawego koła.
        """

        return 0.0

    def go_straight(self, speed_scale: float = BASE_SPEED):
        self.set_forward_speed(speed_scale, command="GO_STRAIGHT")

    def go_backward(self, speed_scale: float = 0.3):
        self.set_forward_speed(-abs(speed_scale), command="GO_BACKWARD")

    # ============================================================
    # Line follower
    # ============================================================

    def follow_line(self, line_error: float, detected_bands: int = 1):
        """
        line_error:
            wartość ujemna -> linia po lewej stronie obrazu
            wartość dodatnia -> linia po prawej stronie obrazu

        Dla napędu różnicowego:
            steer > 0 / steer < 0 zmienia różnicę prędkości kół.
        """

        self.last_line_error = line_error
        self.last_detected_bands = detected_bands

        if line_error is None:
            self.search_line()
            return

        if abs(line_error) < ERROR_DEADBAND:
            line_error = 0.0

        derivative = line_error - self.prev_error

        raw_steer = KP * line_error + KD * derivative
        raw_steer = self._clamp(raw_steer, -1.0, 1.0)

        steer = STEER_FILTER * self.prev_steer + (1.0 - STEER_FILTER) * raw_steer
        steer = self._clamp(steer, -1.0, 1.0)

        self.prev_error = line_error
        self.prev_steer = steer

        if abs(line_error) > 0.03:
            self.last_seen_sign = 1.0 if line_error > 0 else -1.0

        confidence = detected_bands / 1.0
        confidence = self._clamp(confidence, 0.0, 1.0)

        speed_scale = (
            BASE_SPEED
            - SPEED_CURVE_GAIN * abs(steer)
            - SPEED_D_GAIN * abs(derivative)
            - 0.10 * (1.0 - confidence)
        )

        speed_scale = self._clamp(speed_scale, MIN_SPEED, BASE_SPEED)

        base = speed_scale * MAX_WHEEL_SPEED
        turn = -steer * MAX_WHEEL_SPEED * 0.6

        # Napęd różnicowy.
        # DRIVE_SIGN odwraca kierunek jazdy do przodu dla Twojego robota.
        left_speed = DRIVE_SIGN * (base + turn)
        right_speed = DRIVE_SIGN * (base - turn)

        self.last_derivative = derivative
        self.last_steer = steer
        self.last_speed_scale = speed_scale

        self.set_speed_raw(
            left_speed,
            right_speed,
            command="FOLLOW_LINE"
        )

    def search_line(self):
        """
        Tryb szukania linii.
        Na razie zostaje, ale w głównym kontrolerze zwykle wolimy stop(),
        żeby robot nie uciekał.
        """

        search_steer = 0.45 * self.last_seen_sign
        self.prev_steer = search_steer

        base = SEARCH_SPEED * MAX_WHEEL_SPEED
        turn = search_steer * MAX_WHEEL_SPEED * 0.5

        left_speed = DRIVE_SIGN * (base + turn)
        right_speed = DRIVE_SIGN * (base - turn)

        self.last_derivative = 0.0
        self.last_steer = search_steer
        self.last_speed_scale = SEARCH_SPEED

        self.set_speed_raw(
            left_speed,
            right_speed,
            command="SEARCH_LINE"
        )

    def reset_controller(self):
        self.prev_error = 0.0
        self.prev_steer = 0.0
        self.last_seen_sign = 1.0

        self.last_line_error = None
        self.last_derivative = 0.0
        self.last_steer = 0.0
        self.last_speed_scale = 0.0
        self.last_detected_bands = 0

        self.stop(command="RESET_STOP")