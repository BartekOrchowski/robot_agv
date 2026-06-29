# ============================================================
# OBSŁUGA LIDARA DLA ROBOTA AGV
# ============================================================
# Ten plik jest biblioteką do użycia w kontroler_robota.py.
# Nie zawiera własnej pętli robot.step().
#
# Założenie:
# - lidar jest fizycznie włączony cały czas,
# - logicznie można go wyłączyć w strefie bezpiecznej,
# - po ponownym przekroczeniu markera strefy bezpiecznej lidar można włączyć z powrotem,
# - marker ArUco 0 jest traktowany jako bezpieczny tylko wtedy, gdy kontroler jawnie na to pozwoli.

from dataclasses import dataclass
from typing import Iterable, Optional, cast

from controller import Lidar
import numpy as np


# ============================================================
# KONFIGURACJA LIDARA
# ============================================================

LIDAR_DEVICE_NAMES = ("Lidar", "lidar")

# Szerokość robocza skanu po przeskalowaniu.
# Ułatwia strojenie progów niezależnie od rozdzielczości lidara w Webots.
LIDAR_SCAN_WIDTH = 400

# Jeżeli strony są odwrócone, zmień na True.
# False pasuje do logiki z testowego pliku lidar_.py.
LEFT_IS_LOW_INDEX = False


# ============================================================
# PROGI BEZPIECZEŃSTWA
# ============================================================

# Bardzo bliska przeszkoda przed robotem -> natychmiastowy stop.
HARD_FRONT_STOP_DIST = 0.65

# Bardzo bliska przeszkoda na przednich narożnikach -> stop.
HARD_CORNER_STOP_DIST = 0.42

# Przeszkoda dalej przed robotem -> tylko informacja o zwolnieniu.
# W pierwszej integracji z kontrolerem najbezpieczniej użyć tylko stop_required.
FRONT_SLOW_DIST = 1.00


# ============================================================
# SEKTORY SKANU
# ============================================================

# Środek przodu robota.
FRONT_F0 = 0.46
FRONT_F1 = 0.54

# Szeroki przód robota.
FRONT_WIDE_F0 = 0.30
FRONT_WIDE_F1 = 0.70

# Narożniki przodu.
FRONT_CORNER_A = 0.38
FRONT_CORNER_B = 0.50

# Szersze sektory lewo/prawo do oceny, gdzie jest więcej miejsca.
OPEN_SIDE_A = 0.12
OPEN_SIDE_B = 0.45


# ============================================================
# MARKERY STREFY BEZPIECZNEJ
# ============================================================

# Normalne markery, po których przekroczeniu lidar ma przełączać tryb:
# pierwszy raz -> wyłączenie, drugi raz -> ponowne włączenie.
SAFE_ZONE_MARKER_IDS = {7, 8, 9}

# Marker strefy bezpiecznej ma przełączać lidar dopiero wtedy,
# gdy robot jest już naprawdę blisko markera.
# To jest ważne dla ponownego przejazdu: gdy marker pojawi się daleko w kadrze,
# blokada poprzedniego przełączenia zostanie zwolniona, a ponowne przełączenie
# nastąpi dopiero po dojechaniu do markera.
SAFE_ZONE_ARUCO_MIN_CENTER_Y_RATIO = 0.35

# Marker 0 jest szczególny.
# Ma być bezpieczny tylko wtedy, gdy kontroler wie, że robot wykonuje na nim skręt w lewo
# do czerwonej strefy zrzutu. Dlatego lidar.py NIE włącza go automatycznie.
CONDITIONAL_SAFE_ZONE_MARKER_ID = 0


@dataclass
class LidarResult:
    available: bool
    enabled: bool
    safe_zone_active: bool

    stop_required: bool
    slow_required: bool

    front_min: float
    front_wide_min: float
    front_left_min: float
    front_right_min: float
    left_open_mean: float
    right_open_mean: float

    # +1.0 oznacza, że więcej miejsca jest po lewej,
    # -1.0 oznacza, że więcej miejsca jest po prawej.
    recommended_turn: float

    reason: str


class LidarSafety:
    def __init__(
        self,
        robot,
        timestep: int,
        device_names: Iterable[str] = LIDAR_DEVICE_NAMES,
        scan_width: int = LIDAR_SCAN_WIDTH,
    ):
        self.robot = robot
        self.timestep = int(timestep)
        self.scan_width = int(scan_width)

        self.lidar = cast(Lidar, self._get_device_any(device_names))
        self.lidar.enable(self.timestep)

        self.max_range = float(self.lidar.getMaxRange())
        self.num_layers = int(self.lidar.getNumberOfLayers())

        self.logical_enabled = True
        self.safe_zone_active = False

        # ID markera, który aktualnie wyłączył lidar.
        # Tylko ten sam marker może później ponownie włączyć lidar.
        self.active_safe_zone_marker_id: Optional[int] = None

        # Chroni przed wielokrotnym przełączaniem, gdy ten sam marker jest widoczny
        # przez kilka kolejnych klatek.
        self._safe_zone_marker_latch: Optional[int] = None

        self.last_ranges: Optional[np.ndarray] = None
        self.last_result = self._empty_result(reason="INIT")

        print(
            "[LidarSafety] Start: "
            f"max_range={self.max_range:.2f}, layers={self.num_layers}, "
            f"scan_width={self.scan_width}"
        )
        print(f"[LidarSafety] SAFE_ZONE_MARKER_IDS={sorted(SAFE_ZONE_MARKER_IDS)}")
        print("[LidarSafety] ArUco 0 wymaga allow_aruco0_as_safe_zone=True")

    # ========================================================
    # Urządzenie
    # ========================================================

    def _get_device_any(self, names: Iterable[str]):
        for name in names:
            try:
                dev = self.robot.getDevice(name)
                if dev is not None:
                    print(f'[LidarSafety] Found device: "{name}"')
                    return dev
            except Exception:
                pass

        raise RuntimeError(f"[LidarSafety] Nie znaleziono lidara. Sprawdzone nazwy: {list(names)}")

    # ========================================================
    # Włączanie / wyłączanie logiczne
    # ========================================================

    def set_enabled(self, enabled: bool, reason: str = "MANUAL"):
        enabled = bool(enabled)

        if self.logical_enabled == enabled:
            return

        self.logical_enabled = enabled

        if enabled:
            print(f"[LIDAR_ENABLE] reason={reason}")
        else:
            print(f"[LIDAR_DISABLE] reason={reason}")

    def disable_for_safe_zone(self, marker_id: int):
        self.safe_zone_active = True
        self.active_safe_zone_marker_id = int(marker_id)
        self.set_enabled(False, reason=f"SAFE_ZONE_ENTRY marker={marker_id}")

    def enable_after_safe_zone(self, marker_id: int):
        self.safe_zone_active = False
        self.active_safe_zone_marker_id = None
        self.set_enabled(True, reason=f"SAFE_ZONE_EXIT marker={marker_id}")

    def update_safe_zone_from_aruco(
        self,
        marker_id: Optional[int],
        allow_aruco0_as_safe_zone: bool = False,
        marker_close_enough: bool = True,
    ) -> Optional[str]:
        """
        Obsługa przełączania lidara na markerach strefy bezpiecznej.

        Zwraca tekst zdarzenia albo None.

        Ważne:
        - Markery 7/8/9 zawsze mogą przełączyć lidar.
        - Marker 0 przełącza lidar tylko wtedy, gdy allow_aruco0_as_safe_zone == True.
          Dzięki temu ArUco 0 jest bezpieczny tylko przy czerwonej trasie i skręcie w lewo.
        - Ta funkcja ma zabezpieczenie przed miganiem: ten sam marker nie przełączy lidara
          wiele razy, dopóki nie zniknie z kamery.
        """

        if marker_id is None or not marker_close_enough:
            self._safe_zone_marker_latch = None
            return None

        marker_id = int(marker_id)

        is_normal_safe_marker = marker_id in SAFE_ZONE_MARKER_IDS
        is_marker_0 = marker_id == CONDITIONAL_SAFE_ZONE_MARKER_ID

        # Marker 0 może wejść do strefy tylko wtedy, gdy kontroler jawnie pozwoli.
        # Wyjście ze strefy po markerze 0 jest dozwolone wtedy, gdy to właśnie 0
        # wcześniej tę strefę aktywował.
        is_allowed_marker_0_entry = is_marker_0 and allow_aruco0_as_safe_zone
        is_allowed_marker_0_exit = (
            is_marker_0
            and self.safe_zone_active
            and self.active_safe_zone_marker_id == CONDITIONAL_SAFE_ZONE_MARKER_ID
        )

        is_safe_zone_marker = (
            is_normal_safe_marker
            or is_allowed_marker_0_entry
            or is_allowed_marker_0_exit
        )

        if not is_safe_zone_marker:
            return None

        if self.safe_zone_active:
            # WAŻNE: lidar może włączyć tylko ten sam marker,
            # który wcześniej go wyłączył.
            # Jeżeli w strefie widzimy inny marker albo aktywny marker zniknął,
            # zwalniamy latch. Dzięki temu drugi realny przejazd przez aktywny marker
            # może ponownie przełączyć lidar.
            if marker_id != self.active_safe_zone_marker_id:
                self._safe_zone_marker_latch = None
                return None

            # Jeżeli to nadal ta sama fizyczna detekcja po pierwszym przejeździe,
            # nie przełączamy drugi raz. Latch zostanie zwolniony, gdy marker zniknie
            # albo pojawi się daleko w kadrze przed następnym dojazdem.
            if marker_id == self._safe_zone_marker_latch:
                return None

            self._safe_zone_marker_latch = marker_id
            self.enable_after_safe_zone(marker_id)
            return f"LIDAR_ENABLED_AFTER_SAFE_ZONE marker={marker_id}"

        # Wejście do strefy bezpiecznej.
        if marker_id == self._safe_zone_marker_latch:
            return None

        self._safe_zone_marker_latch = marker_id
        self.disable_for_safe_zone(marker_id)
        return f"LIDAR_DISABLED_FOR_SAFE_ZONE marker={marker_id}"

    # ========================================================
    # Odczyt i analiza skanu
    # ========================================================

    def update(self) -> LidarResult:
        try:
            raw = np.array(self.lidar.getRangeImage(), dtype=np.float32)
        except Exception as exc:
            self.last_result = self._empty_result(reason=f"READ_ERROR: {exc}")
            return self.last_result

        if raw.size == 0 or self.num_layers <= 0:
            self.last_result = self._empty_result(reason="NO_SCAN_DATA")
            return self.last_result

        samples_per_layer = int(raw.size / self.num_layers)

        if samples_per_layer <= 0:
            self.last_result = self._empty_result(reason="BAD_SCAN_SHAPE")
            return self.last_result

        raw = raw[: samples_per_layer * self.num_layers]
        ranges = raw.reshape((self.num_layers, samples_per_layer))
        ranges = self._resize_x(ranges, self.scan_width)
        ranges = self._sanitize_ranges(ranges)

        self.last_ranges = ranges

        scan = self._representative_scan(ranges)

        front = self._slice_by_frac(scan, FRONT_F0, FRONT_F1)
        front_wide = self._slice_by_frac(scan, FRONT_WIDE_F0, FRONT_WIDE_F1)

        front_left_corner = self._left_sector(scan, FRONT_CORNER_A, FRONT_CORNER_B)
        front_right_corner = self._right_sector(scan, FRONT_CORNER_A, FRONT_CORNER_B)

        front_left_wide = self._slice_by_frac(scan, FRONT_WIDE_F0, 0.50)
        front_right_wide = self._slice_by_frac(scan, 0.50, FRONT_WIDE_F1)

        left_open = self._left_sector(scan, OPEN_SIDE_A, OPEN_SIDE_B)
        right_open = self._right_sector(scan, OPEN_SIDE_A, OPEN_SIDE_B)

        front_min = self._min_or_maxrange(front)
        front_wide_min = self._min_or_maxrange(front_wide)
        fl_corner_min = self._min_or_maxrange(front_left_corner)
        fr_corner_min = self._min_or_maxrange(front_right_corner)
        front_left_wide_min = self._min_or_maxrange(front_left_wide)
        front_right_wide_min = self._min_or_maxrange(front_right_wide)

        left_open_mean = self._mean_or_maxrange(left_open)
        right_open_mean = self._mean_or_maxrange(right_open)

        hard_danger = (
            front_wide_min < HARD_FRONT_STOP_DIST
            or front_left_wide_min < HARD_CORNER_STOP_DIST
            or front_right_wide_min < HARD_CORNER_STOP_DIST
            or fl_corner_min < HARD_CORNER_STOP_DIST
            or fr_corner_min < HARD_CORNER_STOP_DIST
        )

        slow_required = front_wide_min < FRONT_SLOW_DIST

        if left_open_mean > right_open_mean:
            recommended_turn = 1.0
        else:
            recommended_turn = -1.0

        if not self.logical_enabled:
            result = LidarResult(
                available=True,
                enabled=False,
                safe_zone_active=self.safe_zone_active,
                stop_required=False,
                slow_required=False,
                front_min=front_min,
                front_wide_min=front_wide_min,
                front_left_min=front_left_wide_min,
                front_right_min=front_right_wide_min,
                left_open_mean=left_open_mean,
                right_open_mean=right_open_mean,
                recommended_turn=recommended_turn,
                reason="LIDAR_LOGICALLY_DISABLED",
            )
        elif hard_danger:
            result = LidarResult(
                available=True,
                enabled=True,
                safe_zone_active=self.safe_zone_active,
                stop_required=True,
                slow_required=slow_required,
                front_min=front_min,
                front_wide_min=front_wide_min,
                front_left_min=front_left_wide_min,
                front_right_min=front_right_wide_min,
                left_open_mean=left_open_mean,
                right_open_mean=right_open_mean,
                recommended_turn=recommended_turn,
                reason="HARD_OBSTACLE",
            )
        else:
            result = LidarResult(
                available=True,
                enabled=True,
                safe_zone_active=self.safe_zone_active,
                stop_required=False,
                slow_required=slow_required,
                front_min=front_min,
                front_wide_min=front_wide_min,
                front_left_min=front_left_wide_min,
                front_right_min=front_right_wide_min,
                left_open_mean=left_open_mean,
                right_open_mean=right_open_mean,
                recommended_turn=recommended_turn,
                reason="OK" if not slow_required else "SLOW_ZONE",
            )

        self.last_result = result
        return result

    def override_drive_if_needed(self, drive, result: Optional[LidarResult] = None) -> bool:
        """
        Prosty bezpiecznik do kontrolera.

        Zwraca:
            True  -> lidar przejął sterowanie i zatrzymał robota,
            False -> kontroler może normalnie wykonywać swoją logikę.
        """

        if result is None:
            result = self.update()

        if result.stop_required:
            drive.stop(command="LIDAR_STOP_OBSTACLE")
            return True

        return False

    # ========================================================
    # Debug
    # ========================================================

    def get_debug_status(self) -> dict:
        result = self.last_result

        return {
            "enabled": self.logical_enabled,
            "safe_zone_active": self.safe_zone_active,
            "active_safe_zone_marker_id": self.active_safe_zone_marker_id,
            "stop_required": result.stop_required,
            "slow_required": result.slow_required,
            "front_min": result.front_min,
            "front_wide_min": result.front_wide_min,
            "front_left_min": result.front_left_min,
            "front_right_min": result.front_right_min,
            "left_open_mean": result.left_open_mean,
            "right_open_mean": result.right_open_mean,
            "recommended_turn": result.recommended_turn,
            "reason": result.reason,
        }

    def format_debug_line(self) -> str:
        status = self.get_debug_status()

        return (
            f"lidar_enabled={status['enabled']}, "
            f"safe_zone={status['safe_zone_active']}, "
            f"safe_marker={status['active_safe_zone_marker_id']}, "
            f"stop={status['stop_required']}, "
            f"slow={status['slow_required']}, "
            f"front={status['front_min']:.2f}, "
            f"front_wide={status['front_wide_min']:.2f}, "
            f"L={status['left_open_mean']:.2f}, "
            f"R={status['right_open_mean']:.2f}, "
            f"reason={status['reason']}"
        )

    # ========================================================
    # Funkcje pomocnicze skanu
    # ========================================================

    def _empty_result(self, reason: str) -> LidarResult:
        return LidarResult(
            available=False,
            enabled=self.logical_enabled,
            safe_zone_active=self.safe_zone_active,
            stop_required=False,
            slow_required=False,
            front_min=self.max_range if hasattr(self, "max_range") else 0.0,
            front_wide_min=self.max_range if hasattr(self, "max_range") else 0.0,
            front_left_min=self.max_range if hasattr(self, "max_range") else 0.0,
            front_right_min=self.max_range if hasattr(self, "max_range") else 0.0,
            left_open_mean=self.max_range if hasattr(self, "max_range") else 0.0,
            right_open_mean=self.max_range if hasattr(self, "max_range") else 0.0,
            recommended_turn=0.0,
            reason=reason,
        )

    def _resize_x(self, ranges: np.ndarray, target_width: int) -> np.ndarray:
        layers, width = ranges.shape

        if width == target_width:
            return ranges

        resized = np.zeros((layers, target_width), dtype=np.float32)

        old_x = np.arange(width)
        new_x = np.linspace(0, width - 1, target_width)

        for y in range(layers):
            resized[y] = np.interp(new_x, old_x, ranges[y])

        return resized

    def _sanitize_ranges(self, ranges: np.ndarray) -> np.ndarray:
        clean = np.array(ranges, dtype=np.float32)
        clean[~np.isfinite(clean)] = self.max_range
        clean = np.clip(clean, 0.0, self.max_range)
        return clean

    def _representative_scan(self, ranges: np.ndarray) -> np.ndarray:
        # Bierzemy medianę po warstwach, żeby pojedyncza zła warstwa nie psuła decyzji.
        scan = np.median(ranges, axis=0)

        # Proste wygładzenie poziome.
        kernel = np.ones(7, dtype=np.float32) / 7.0
        scan = np.convolve(scan, kernel, mode="same")

        return scan

    def _slice_by_frac(self, scan: np.ndarray, f0: float, f1: float) -> np.ndarray:
        width = len(scan)

        if width <= 0:
            return np.array([], dtype=np.float32)

        i0 = max(0, min(width - 1, int(f0 * width)))
        i1 = max(i0 + 1, min(width, int(f1 * width)))

        return scan[i0:i1]

    def _left_sector(self, scan: np.ndarray, a: float, b: float) -> np.ndarray:
        if LEFT_IS_LOW_INDEX:
            return self._slice_by_frac(scan, a, b)

        return self._slice_by_frac(scan, 1.0 - b, 1.0 - a)

    def _right_sector(self, scan: np.ndarray, a: float, b: float) -> np.ndarray:
        if LEFT_IS_LOW_INDEX:
            return self._slice_by_frac(scan, 1.0 - b, 1.0 - a)

        return self._slice_by_frac(scan, a, b)

    def _min_or_maxrange(self, values: np.ndarray) -> float:
        if len(values) == 0:
            return self.max_range

        return float(np.min(values))

    def _mean_or_maxrange(self, values: np.ndarray) -> float:
        if len(values) == 0:
            return self.max_range

        return float(np.mean(values))
