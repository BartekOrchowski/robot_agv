class PackageActuator:
    """
    Bezpiecznie wyłączony liniowy popychacz paczki.

    Cel tej wersji:
    - czerwony popychacz ma się NIE RUSZAĆ,
    - nie ustawiamy pozycji closed/open w każdej pętli,
    - nie używamy force=1000,
    - open(), close(), set_position() są zablokowane, dopóki świadomie nie wywołasz enable().
    """

    def __init__(
        self,
        robot,
        motor_name="linear_motor",
        closed_pos=0.0,
        open_pos=1.3,
        max_velocity=0.5,
        hold_force=10.0
    ):
        self.motor = robot.getDevice(motor_name)

        if self.motor is None:
            raise RuntimeError(
                f'[PackageActuator] Nie znaleziono urządzenia "{motor_name}"'
            )

        self.closed_pos = float(closed_pos)
        self.open_pos = float(open_pos)
        self.max_velocity = float(max_velocity)

        # WAŻNE:
        # Z logów Webots wynika, że maxForce tego silnika to 10.
        # Nie wolno ustawiać 1000.
        self.hold_force = float(hold_force)

        self.enabled = False
        self.last_command = "INIT_DISABLED"
        self.last_position = None

        # Ustawiamy bezpieczny stan tylko raz przy starcie.
        self._brake_motor_once()

    def _safe_set_available_force(self, force):
        try:
            self.motor.setAvailableForce(float(force))
        except Exception:
            pass

    def _safe_set_velocity(self, velocity):
        try:
            self.motor.setVelocity(float(velocity))
        except Exception:
            pass

    def _safe_set_position(self, position):
        try:
            self.motor.setPosition(position)
        except Exception:
            pass

    def _clamp_position(self, position):
        low = min(self.closed_pos, self.open_pos)
        high = max(self.closed_pos, self.open_pos)
        return max(low, min(high, float(position)))

    def _brake_motor_once(self):
        """
        Hamowanie bez zadawania pozycji.

        Nie robimy:
            setPosition(0.0)
            setPosition(0.695)

        Bo to właśnie może powodować fizyczny ruch popychacza.
        """

        self.last_command = "DISABLED_BRAKE"

        self._safe_set_available_force(self.hold_force)

        # Tryb prędkościowy: nie jedź do żadnej pozycji.
        self._safe_set_position(float("inf"))

        # Prędkość zero: popychacz ma stać.
        self._safe_set_velocity(0.0)

    def disable_and_brake(self):
        """
        Można wywołać ręcznie, ale NIE trzeba robić tego w każdej pętli.
        """

        self.enabled = False
        self._brake_motor_once()

    def enable(self):
        """
        Na razie tego NIE używaj.
        Przyda się dopiero wtedy, kiedy świadomie dodamy stan zrzutu paczki.
        """

        self.enabled = True
        self.last_command = "ENABLED"

        self._safe_set_available_force(self.hold_force)
        self._safe_set_velocity(self.max_velocity)

    def open(self):
        """
        Wysunięcie popychacza.

        Gdy enabled == False, funkcja nic nie robi.
        """

        if not self.enabled:
            self.last_command = "OPEN_BLOCKED_DISABLED"
            self._safe_set_velocity(0.0)
            return

        self.last_command = "OPEN"
        self.last_position = self.open_pos

        self._safe_set_available_force(self.hold_force)
        self._safe_set_velocity(self.max_velocity)
        self._safe_set_position(self.open_pos)

    def close(self):
        """
        Schowanie popychacza.

        Gdy enabled == False, NIE jedziemy do closed_pos.
        Tylko zerujemy prędkość.
        """

        if not self.enabled:
            self.last_command = "CLOSE_BLOCKED_DISABLED"
            self._safe_set_velocity(0.0)
            return

        self.last_command = "CLOSE"
        self.last_position = self.closed_pos

        self._safe_set_available_force(self.hold_force)
        self._safe_set_velocity(self.max_velocity)
        self._safe_set_position(self.closed_pos)

    def set_position(self, position):
        """
        Ręczne ustawienie pozycji.

        Gdy enabled == False, funkcja nic nie robi.
        """

        if not self.enabled:
            self.last_command = "SET_POSITION_BLOCKED_DISABLED"
            self._safe_set_velocity(0.0)
            return

        safe_position = self._clamp_position(position)

        self.last_command = "SET_POSITION"
        self.last_position = safe_position

        self._safe_set_available_force(self.hold_force)
        self._safe_set_velocity(self.max_velocity)
        self._safe_set_position(safe_position)

    def get_debug_status(self):
        return {
            "enabled": self.enabled,
            "command": self.last_command,
            "position": self.last_position,
            "closed_pos": self.closed_pos,
            "open_pos": self.open_pos,
            "hold_force": self.hold_force,
        }