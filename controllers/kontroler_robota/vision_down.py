from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import cv2 as cv
import numpy as np


# =========================
# Parametry detekcji czarnej linii
# =========================

BLACK_THRESHOLD = 30
# im większe, tym więcej ciemnych pikseli zostanie uznane za linię
# jeżeli maska jest cała czarna -> zwiększ np. do 70, 80, 90
# jeżeli maska robi się zbyt biała -> zmniejsz np. do 35, 40

BLUR_KERNEL = 5
MORPH_KERNEL = 3

# ROI: y_start, y_end, weight, min_area
# Omijamy sam dół obrazu, bo kamera widzi cień / elementy robota.
ROI_BANDS = [
    (0.35, 0.55, 1.30, 20),  # dalsza część linii, ważna do przewidywania zakrętu
    (0.55, 0.75, 1.00, 20),  # środek
    (0.75, 0.94, 0.70, 20),  # blisko robota, mniejsza waga
]

# Filtry konturów
MAX_AREA_RATIO = 0.35
MAX_HEIGHT_RATIO = 0.85
MAX_WIDTH_RATIO = 0.95


@dataclass
class DownVisionResult:
    line_error: Optional[float]
    aruco_id: Optional[int]
    aruco_center: Optional[Tuple[int, int]]
    # Wszystkie markery widoczne w klatce: ID -> środek (x, y).
    # aruco_id/aruco_center zostają dla kompatybilności ze starszym kontrolerem.
    aruco_detections: Dict[int, Tuple[int, int]]
    aruco_ids: List[int]
    debug_image: np.ndarray
    line_mask: np.ndarray
    detected_line_bands: int

    # Nowe pole:
    # 0 stopni  -> linia jest pionowa w obrazie, czyli robot jest mniej więcej ustawiony wzdłuż linii
    # 90 stopni -> linia jest pozioma w obrazie, czyli robot jest mniej więcej bokiem do linii
    line_angle_from_vertical_deg: Optional[float]


class VisionDown:
    def __init__(self):
        self.aruco_dict = cv.aruco.getPredefinedDictionary(cv.aruco.DICT_6X6_250)
        self.aruco_params = cv.aruco.DetectorParameters()

        if hasattr(cv.aruco, "ArucoDetector"):
            self.detector = cv.aruco.ArucoDetector(
                self.aruco_dict,
                self.aruco_params
            )
        else:
            self.detector = None

    def analyze(self, image_bgra: np.ndarray) -> DownVisionResult:
        bgr = cv.cvtColor(image_bgra, cv.COLOR_BGRA2BGR)
        debug = bgr.copy()

        (
            line_error,
            line_mask,
            detected_bands,
            line_angle_from_vertical_deg
        ) = self._detect_line(bgr, debug)

        aruco_id, aruco_center, aruco_detections, aruco_ids = self._detect_aruco(bgr, debug)

        return DownVisionResult(
            line_error=line_error,
            aruco_id=aruco_id,
            aruco_center=aruco_center,
            aruco_detections=aruco_detections,
            aruco_ids=aruco_ids,
            debug_image=debug,
            line_mask=line_mask,
            detected_line_bands=detected_bands,
            line_angle_from_vertical_deg=line_angle_from_vertical_deg,
        )

    # ============================================================
    # Detekcja czarnej linii
    # ============================================================

    def _preprocess_roi(self, roi_bgr: np.ndarray) -> np.ndarray:
        gray = cv.cvtColor(roi_bgr, cv.COLOR_BGR2GRAY)
        gray = cv.GaussianBlur(gray, (BLUR_KERNEL, BLUR_KERNEL), 0)

        # Czarna linia:
        # THRESH_BINARY_INV oznacza, że ciemne piksele robią się białe na masce.
        _, mask = cv.threshold(
            gray,
            BLACK_THRESHOLD,
            255,
            cv.THRESH_BINARY_INV
        )

        kernel = np.ones((MORPH_KERNEL, MORPH_KERNEL), np.uint8)

        mask = cv.morphologyEx(mask, cv.MORPH_OPEN, kernel)
        mask = cv.morphologyEx(mask, cv.MORPH_CLOSE, kernel)

        return mask

    def _find_contours(self, mask: np.ndarray):
        """
        Kompatybilne z OpenCV 3 i OpenCV 4.

        OpenCV 4:
            findContours -> contours, hierarchy

        OpenCV 3:
            findContours -> image, contours, hierarchy
        """
        result = cv.findContours(
            mask.astype(np.uint8).copy(),
            cv.RETR_EXTERNAL,
            cv.CHAIN_APPROX_SIMPLE
        )

        # W obu wersjach lista konturów jest przedostatnim elementem.
        return result[-2]

    def _estimate_line_angle_from_vertical(self, contour) -> Optional[float]:
        """
        Szacuje kąt linii względem pionu obrazu.

        Zwraca:
            0 stopni  -> kontur jest pionowy w obrazie
            90 stopni -> kontur jest poziomy w obrazie

        To jest potrzebne po obrocie 180 stopni:
        nie wystarczy samo line_error, bo robot może widzieć linię bokiem.
        """

        if contour is None:
            return None

        points = contour.reshape(-1, 2).astype(np.float32)

        if points.shape[0] < 5:
            return None

        mean = np.mean(points, axis=0)
        centered = points - mean

        cov = np.cov(centered.T)

        try:
            eig_values, eig_vectors = np.linalg.eig(cov)
        except np.linalg.LinAlgError:
            return None

        best_idx = int(np.argmax(eig_values))
        vx, vy = eig_vectors[:, best_idx]

        angle_deg = float(np.degrees(np.arctan2(vy, vx)))

        # Oś konturu nie ma kierunku, więc normalizujemy do 0..180.
        angle_180 = angle_deg % 180.0

        # Pion w obrazie to 90 stopni.
        angle_from_vertical = abs(angle_180 - 90.0)

        return angle_from_vertical

    def _detect_center_from_mask(self, mask: np.ndarray, min_area: int):
        contours = self._find_contours(mask)

        best_contour = None
        best_area = 0.0

        for contour in contours:
            area = cv.contourArea(contour)

            if area < min_area:
                continue

            if area > best_area:
                best_area = area
                best_contour = contour

        if best_contour is None:
            return None, None, None

        moments = cv.moments(best_contour)

        if moments["m00"] <= 0:
            return None, None, None

        cx = int(moments["m10"] / moments["m00"])
        cy = int(moments["m01"] / moments["m00"])

        return cx, cy, best_contour

    def _detect_line(self, bgr: np.ndarray, debug: np.ndarray):
        height, width = bgr.shape[:2]
        center_x = width / 2.0

        full_mask = np.zeros((height, width), dtype=np.uint8)

        weighted_error_sum = 0.0
        weight_sum = 0.0
        detected_bands = 0
        detected_points = []

        angle_sum = 0.0
        angle_weight_sum = 0.0

        for idx, (y1_ratio, y2_ratio, weight, min_area) in enumerate(ROI_BANDS):
            y1 = int(height * y1_ratio)
            y2 = int(height * y2_ratio)

            y1 = max(0, min(height - 1, y1))
            y2 = max(y1 + 1, min(height, y2))

            roi = bgr[y1:y2, :]
            mask = self._preprocess_roi(roi)

            full_mask[y1:y2, :] = mask

            cx, cy, contour = self._detect_center_from_mask(mask, min_area)

            # Debug ROI
            cv.rectangle(
                debug,
                (0, y1),
                (width - 1, y2 - 1),
                (0, 255, 255),
                1
            )

            # Środek obrazu
            cv.line(
                debug,
                (width // 2, y1),
                (width // 2, y2),
                (255, 0, 0),
                1
            )

            if contour is not None:
                detected_bands += 1

                roi_debug = debug[y1:y2, :]

                cv.drawContours(
                    roi_debug,
                    [contour],
                    -1,
                    (0, 255, 0),
                    2
                )

                cv.circle(
                    roi_debug,
                    (cx, cy),
                    5,
                    (0, 0, 255),
                    -1
                )

                global_x = cx
                global_y = y1 + cy
                detected_points.append((global_x, global_y))

                error_i = (cx - center_x) / max(center_x, 1.0)

                weighted_error_sum += weight * error_i
                weight_sum += weight

                angle_from_vertical = self._estimate_line_angle_from_vertical(contour)

                if angle_from_vertical is not None:
                    angle_sum += weight * angle_from_vertical
                    angle_weight_sum += weight

                    cv.putText(
                        debug,
                        f"ROI{idx}: err={error_i:+.2f}, angleV={angle_from_vertical:.1f}",
                        (10, y1 + 22),
                        cv.FONT_HERSHEY_SIMPLEX,
                        0.5,
                        (0, 255, 0),
                        1
                    )
                else:
                    cv.putText(
                        debug,
                        f"ROI{idx}: err={error_i:+.2f}, angleV=None",
                        (10, y1 + 22),
                        cv.FONT_HERSHEY_SIMPLEX,
                        0.5,
                        (0, 255, 0),
                        1
                    )

            else:
                cv.putText(
                    debug,
                    f"ROI{idx}: ---",
                    (10, y1 + 22),
                    cv.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (0, 0, 255),
                    1
                )

        if len(detected_points) >= 2:
            cv.polylines(
                debug,
                [np.array(detected_points, dtype=np.int32)],
                isClosed=False,
                color=(255, 0, 255),
                thickness=2
            )

        if weight_sum > 0:
            line_error = weighted_error_sum / weight_sum

            cv.putText(
                debug,
                f"line_error={line_error:+.3f}",
                (10, 30),
                cv.FONT_HERSHEY_SIMPLEX,
                0.75,
                (255, 255, 0),
                2
            )

        else:
            line_error = None

            cv.putText(
                debug,
                "LINE NOT FOUND",
                (10, 30),
                cv.FONT_HERSHEY_SIMPLEX,
                0.75,
                (0, 0, 255),
                2
            )

        if angle_weight_sum > 0:
            line_angle_from_vertical_deg = angle_sum / angle_weight_sum

            cv.putText(
                debug,
                f"line_angle_from_vertical={line_angle_from_vertical_deg:.1f} deg",
                (10, 58),
                cv.FONT_HERSHEY_SIMPLEX,
                0.55,
                (255, 255, 0),
                2
            )
        else:
            line_angle_from_vertical_deg = None

        return line_error, full_mask, detected_bands, line_angle_from_vertical_deg

    # ============================================================
    # Detekcja ArUco
    # ============================================================

    def _detect_aruco(self, bgr: np.ndarray, debug: np.ndarray):
        """
        Detekcja ArUco niezależna od ROI linii.

        Line follower może używać tylko dolnego paska obrazu,
        ale ArUco szukamy w większym obszarze, bo marker pojawia się
        wcześniej i wyżej w kadrze.
        """

        height, width = bgr.shape[:2]

        # Szukamy ArUco w górnej / środkowej części obrazu.
        # Nie bierzemy samego dołu, bo tam jest linia i maska line followera.
        y1 = int(height * 0.05)
        y2 = int(height * 0.75)
        x1 = int(width * 0.00)
        x2 = int(width * 1.00)

        aruco_roi = bgr[y1:y2, x1:x2]

        gray = cv.cvtColor(aruco_roi, cv.COLOR_BGR2GRAY)

        # Poprawa kontrastu — pomaga, gdy marker jest ciemny / w cieniu.
        gray = cv.equalizeHist(gray)

        # Powiększenie obrazu — pomaga przy małych markerach.
        scale = 2
        gray_big = cv.resize(
            gray,
            None,
            fx=scale,
            fy=scale,
            interpolation=cv.INTER_CUBIC
        )

        if self.detector is not None:
            corners, ids, _ = self.detector.detectMarkers(gray_big)
        else:
            corners, ids, _ = cv.aruco.detectMarkers(
                gray_big,
                self.aruco_dict,
                parameters=self.aruco_params
            )

        # Debug: pokaż obszar, w którym szukamy ArUco.
        cv.rectangle(
            debug,
            (x1, y1),
            (x2 - 1, y2 - 1),
            (255, 0, 255),
            1
        )

        if ids is None or len(ids) == 0:
            return None, None, {}, []

        # Ponieważ detekcja była na powiększonym ROI,
        # trzeba przeskalować narożniki z powrotem do obrazu oryginalnego.
        corrected_corners = []

        for c in corners:
            pts = c[0] / scale
            pts[:, 0] += x1
            pts[:, 1] += y1
            corrected_corners.append(pts.reshape(1, 4, 2).astype(np.float32))

        cv.aruco.drawDetectedMarkers(debug, corrected_corners, ids)

        ids_flat = [int(marker_id) for marker_id in ids.flatten()]

        aruco_detections = {}

        for idx, marker_id in enumerate(ids_flat):
            marker_corners = corrected_corners[idx][0]

            center_x = int(np.mean(marker_corners[:, 0]))
            center_y = int(np.mean(marker_corners[:, 1]))

            aruco_detections[marker_id] = (center_x, center_y)

            cv.circle(
                debug,
                (center_x, center_y),
                6,
                (0, 0, 255),
                -1
            )

            cv.putText(
                debug,
                f"ArUco ID: {marker_id}",
                (center_x + 10, center_y),
                cv.FONT_HERSHEY_SIMPLEX,
                0.65,
                (0, 255, 0),
                2
            )

        # Dla kompatybilności zwracamy też pierwszy marker jako aruco_id.
        # Główny kontroler może jednak wybrać ważniejszy marker z aruco_detections.
        first_marker_id = ids_flat[0]
        first_marker_center = aruco_detections[first_marker_id]

        return first_marker_id, first_marker_center, aruco_detections, ids_flat