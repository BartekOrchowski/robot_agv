from dataclasses import dataclass
from typing import Optional

import cv2 as cv
import numpy as np


@dataclass
class UpVisionResult:
    detected_color: Optional[str]
    debug_image: np.ndarray
    color_mask: np.ndarray
    object_area: float


# ============================================================
# ROI kamery górnej
# ============================================================
# ROI powinno obejmować miejsce, gdzie realnie pojawia się paczka.
# Jeżeli kamera łapie za dużo tła, zawęź ROI.
# X: 0.0 lewa krawędź, 1.0 prawa krawędź
# Y: 0.0 góra obrazu, 1.0 dół obrazu

ROI_X_MIN = 0.20
ROI_X_MAX = 0.80
ROI_Y_MIN = 0.25
ROI_Y_MAX = 0.95


# ============================================================
# Progi detekcji paczki
# ============================================================

# Minimalne pole konturu w pikselach.
# Jeżeli paczka nie jest wykrywana, zmniejsz np. do 3000.
# Jeżeli łapie śmieci/tło, zwiększ np. do 8000.
MIN_OBJECT_AREA = 5000

# Minimalny udział obiektu w ROI.
# 0.04 oznacza, że obiekt musi zajmować co najmniej 4% ROI.
# To usuwa małe przypadkowe plamy koloru.
MIN_OBJECT_RATIO = 0.04

# Maksymalny udział obiektu w ROI.
# Zabezpieczenie przed sytuacją, gdy prawie całe tło jest jednym kolorem.
# Jeżeli realna paczka wypełnia prawie cały kadr i jest odrzucana,
# zwiększ np. do 0.98 albo 1.00.
MAX_OBJECT_RATIO = 1

# Minimalna szerokość i wysokość bounding boxa względem ROI.
# Pomaga odrzucić cienkie linie / paski / fragmenty tła.
MIN_BOX_WIDTH_RATIO = 0.12
MIN_BOX_HEIGHT_RATIO = 0.12


# ============================================================
# Zakresy HSV dla kolorów paczek
# ============================================================
# OpenCV HSV:
# H: 0..179
# S: 0..255
# V: 0..255
#
# Red ma dwa zakresy, bo hue zawija się przy 0/179.

COLOR_RANGES_HSV = {
    "red": [
        ((0, 80, 60), (10, 255, 255)),
        ((170, 80, 60), (179, 255, 255)),
    ],
    "yellow": [
        ((18, 80, 70), (42, 255, 255)),
    ],
    "blue": [
        ((95, 85, 50), (135, 255, 255)),
    ],
}


# Kolory do rysowania debug w BGR
DEBUG_DRAW_COLORS = {
    "red": (0, 0, 255),
    "yellow": (0, 255, 255),
    "blue": (255, 0, 0),
}


# ============================================================
# Funkcje pomocnicze
# ============================================================

def find_contours(mask: np.ndarray):
    """
    Kompatybilne z OpenCV 3 i OpenCV 4.
    """
    result = cv.findContours(
        mask.astype(np.uint8).copy(),
        cv.RETR_EXTERNAL,
        cv.CHAIN_APPROX_SIMPLE
    )

    return result[-2]


def build_color_mask(hsv_roi: np.ndarray, color_name: str) -> np.ndarray:
    """
    Buduje maskę tylko dla konkretnego koloru paczki.
    Nie robimy już ogólnej maski "wszystko kolorowe",
    bo wtedy tło potrafiło być klasyfikowane jako blue/yellow/red.
    """

    mask_total = np.zeros(hsv_roi.shape[:2], dtype=np.uint8)

    ranges = COLOR_RANGES_HSV[color_name]

    for lower, upper in ranges:
        lower_np = np.array(lower, dtype=np.uint8)
        upper_np = np.array(upper, dtype=np.uint8)

        mask = cv.inRange(hsv_roi, lower_np, upper_np)
        mask_total = cv.bitwise_or(mask_total, mask)

    kernel = np.ones((5, 5), np.uint8)

    mask_total = cv.morphologyEx(mask_total, cv.MORPH_OPEN, kernel)
    mask_total = cv.morphologyEx(mask_total, cv.MORPH_CLOSE, kernel)

    return mask_total


def put_label(debug: np.ndarray, text: str, y: int = 30, color=(255, 255, 255)):
    """
    Czytelny napis z czarnym obrysem.
    """

    cv.putText(
        debug,
        text,
        (10, y),
        cv.FONT_HERSHEY_SIMPLEX,
        0.55,
        (0, 0, 0),
        3
    )

    cv.putText(
        debug,
        text,
        (10, y),
        cv.FONT_HERSHEY_SIMPLEX,
        0.55,
        color,
        1
    )


# ============================================================
# Główna klasa
# ============================================================

class VisionUp:
    def analyze(self, image_bgra: np.ndarray) -> UpVisionResult:
        bgr = cv.cvtColor(image_bgra, cv.COLOR_BGRA2BGR)
        debug = bgr.copy()

        height, width = bgr.shape[:2]

        x1 = int(width * ROI_X_MIN)
        x2 = int(width * ROI_X_MAX)
        y1 = int(height * ROI_Y_MIN)
        y2 = int(height * ROI_Y_MAX)

        x1 = max(0, min(width - 1, x1))
        x2 = max(x1 + 1, min(width, x2))
        y1 = max(0, min(height - 1, y1))
        y2 = max(y1 + 1, min(height, y2))

        roi = bgr[y1:y2, x1:x2]
        hsv_roi = cv.cvtColor(roi, cv.COLOR_BGR2HSV)

        roi_height, roi_width = roi.shape[:2]
        roi_area = max(roi_height * roi_width, 1)

        # Pełna maska do debugowania
        combined_mask_roi = np.zeros((roi_height, roi_width), dtype=np.uint8)

        # Rysowanie ROI
        cv.rectangle(debug, (x1, y1), (x2, y2), (255, 0, 255), 2)

        best_color = None
        best_contour = None
        best_area = 0.0
        best_mask = None
        best_reject_reason = "no target color"

        # ========================================================
        # Szukamy osobno: red, yellow, blue
        # ========================================================

        for color_name in ("red", "yellow", "blue"):
            color_mask = build_color_mask(hsv_roi, color_name)
            combined_mask_roi = cv.bitwise_or(combined_mask_roi, color_mask)

            contours = find_contours(color_mask)

            for contour in contours:
                area = cv.contourArea(contour)
                area_ratio = area / roi_area

                bx, by, bw, bh = cv.boundingRect(contour)
                box_width_ratio = bw / max(roi_width, 1)
                box_height_ratio = bh / max(roi_height, 1)

                # ------------------------------------------------
                # Filtry odrzucające fałszywe wykrycia
                # ------------------------------------------------

                if area < MIN_OBJECT_AREA:
                    best_reject_reason = (
                        f"{color_name}: area too small "
                        f"{area:.0f} < {MIN_OBJECT_AREA}"
                    )
                    continue

                if area_ratio < MIN_OBJECT_RATIO:
                    best_reject_reason = (
                        f"{color_name}: ratio too small "
                        f"{area_ratio:.3f} < {MIN_OBJECT_RATIO:.3f}"
                    )
                    continue

                if area_ratio > MAX_OBJECT_RATIO:
                    best_reject_reason = (
                        f"{color_name}: ratio too big "
                        f"{area_ratio:.3f} > {MAX_OBJECT_RATIO:.3f}"
                    )
                    continue

                if box_width_ratio < MIN_BOX_WIDTH_RATIO:
                    best_reject_reason = (
                        f"{color_name}: box width too small "
                        f"{box_width_ratio:.3f} < {MIN_BOX_WIDTH_RATIO:.3f}"
                    )
                    continue

                if box_height_ratio < MIN_BOX_HEIGHT_RATIO:
                    best_reject_reason = (
                        f"{color_name}: box height too small "
                        f"{box_height_ratio:.3f} < {MIN_BOX_HEIGHT_RATIO:.3f}"
                    )
                    continue

                # ------------------------------------------------
                # Największy zaakceptowany obiekt wygrywa
                # ------------------------------------------------

                if area > best_area:
                    best_area = area
                    best_color = color_name
                    best_contour = contour
                    best_mask = color_mask

        # Pełna maska do wyświetlania w oknie camera_up_mask
        full_mask = np.zeros((height, width), dtype=np.uint8)
        full_mask[y1:y2, x1:x2] = combined_mask_roi

        # ========================================================
        # Brak paczki
        # ========================================================

        if best_contour is None or best_color is None:
            label = f"package: NONE | {best_reject_reason}"

            put_label(
                debug,
                label,
                y=height - 20,
                color=(0, 0, 255)
            )

            put_label(
                debug,
                "valid colors: red / yellow / blue",
                y=30,
                color=(255, 255, 255)
            )

            return UpVisionResult(
                detected_color=None,
                debug_image=debug,
                color_mask=full_mask,
                object_area=0.0
            )

        # ========================================================
        # Mamy poprawną paczkę
        # ========================================================

        object_mask = np.zeros(best_mask.shape, dtype=np.uint8)
        cv.drawContours(object_mask, [best_contour], -1, 255, thickness=cv.FILLED)

        mean_bgr = np.array(cv.mean(roi, mask=object_mask)[:3], dtype=np.float32)
        mean_bgr_u8 = np.uint8([[np.clip(np.round(mean_bgr), 0, 255).astype(np.uint8)]])
        mean_hsv = cv.cvtColor(mean_bgr_u8, cv.COLOR_BGR2HSV)[0, 0]

        h = int(mean_hsv[0])
        s = int(mean_hsv[1])
        v = int(mean_hsv[2])

        bx, by, bw, bh = cv.boundingRect(best_contour)

        contour_shifted = best_contour + np.array([[[x1, y1]]], dtype=np.int32)

        draw_color = DEBUG_DRAW_COLORS.get(best_color, (0, 255, 0))

        cv.drawContours(debug, [contour_shifted], -1, (0, 255, 0), 2)

        cv.rectangle(
            debug,
            (x1 + bx, y1 + by),
            (x1 + bx + bw, y1 + by + bh),
            draw_color,
            2
        )

        area_ratio = best_area / roi_area
        box_width_ratio = bw / max(roi_width, 1)
        box_height_ratio = bh / max(roi_height, 1)

        label = (
            f"package: {best_color}, "
            f"area={best_area:.0f}, "
            f"ratio={area_ratio:.3f}, "
            f"box=({box_width_ratio:.2f},{box_height_ratio:.2f}), "
            f"HSV=({h},{s},{v})"
        )

        put_label(
            debug,
            label,
            y=height - 20,
            color=(255, 255, 255)
        )

        put_label(
            debug,
            f"detected package color: {best_color}",
            y=30,
            color=draw_color
        )

        return UpVisionResult(
            detected_color=best_color,
            debug_image=debug,
            color_mask=full_mask,
            object_area=best_area
        )