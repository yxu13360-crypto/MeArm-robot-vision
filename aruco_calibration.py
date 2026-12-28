"""Detect the four ArUco markers on the printed A4 grid and compute a homography.

The marker layout matches tools/make_aruco_grid.py:

    ID 0 -> (20, 20) mm       top-left
    ID 1 -> (260, 20) mm      top-right
    ID 2 -> (260, 170) mm     bottom-right
    ID 3 -> (20, 170) mm      bottom-left

The paper coordinate system is the 280 x 190 mm grid, origin at its top-left,
X to the right, Y downward, units in millimetres.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import cv2
import numpy as np

DICTIONARY_ID = cv2.aruco.DICT_4X4_50
MARKER_CENTERS_MM: dict[int, tuple[float, float]] = {
    0: (20.0, 20.0),
    1: (260.0, 20.0),
    2: (260.0, 170.0),
    3: (20.0, 170.0),
}
PAPER_SIZE_MM = (280.0, 190.0)


@dataclass
class ArucoState:
    h: np.ndarray | None = None
    centers: dict[int, tuple[float, float]] = field(default_factory=dict)
    missing_ids: list[int] = field(default_factory=lambda: [0, 1, 2, 3])
    stable: bool = False
    stable_count: int = 0
    message: str = "ArUco: searching"


class ArucoCalibrator:
    """Per-frame ArUco calibration with a small stability filter."""

    def __init__(
        self,
        stable_frames: int = 5,
        max_center_shift_px: float = 2.0,
        dictionary_id: int = DICTIONARY_ID,
    ) -> None:
        self.dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(self.dictionary, params)
        self.stable_frames = max(1, int(stable_frames))
        self.max_center_shift_px = float(max_center_shift_px)
        self._previous_centers: dict[int, tuple[float, float]] | None = None
        self._stable_count = 0
        self._wanted_ids = sorted(MARKER_CENTERS_MM)
        self._paper_points = np.float32(
            [MARKER_CENTERS_MM[i] for i in self._wanted_ids]
        )

    def reset(self) -> None:
        self._previous_centers = None
        self._stable_count = 0

    def update(self, frame: np.ndarray) -> ArucoState:
        gray = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)

        if ids is None:
            self.reset()
            return ArucoState(
                missing_ids=list(self._wanted_ids),
                message="ArUco: not found",
            )

        found: dict[int, tuple[float, float]] = {}
        for marker_corners, marker_id in zip(corners, ids.ravel()):
            marker_id = int(marker_id)
            if marker_id not in MARKER_CENTERS_MM:
                continue
            points = marker_corners.reshape(4, 2)
            center = points.mean(axis=0)
            found[marker_id] = (float(center[0]), float(center[1]))

        missing = [i for i in self._wanted_ids if i not in found]
        if missing:
            self.reset()
            return ArucoState(
                centers=found,
                missing_ids=missing,
                message=f"ArUco: missing {missing}",
            )

        src = np.float32([found[i] for i in self._wanted_ids])
        h, _ = cv2.findHomography(src, self._paper_points, 0)
        if h is None:
            self.reset()
            return ArucoState(
                centers=found,
                missing_ids=[],
                message="ArUco: homography failed",
            )

        if self._previous_centers is not None:
            shift = max(
                float(
                    np.linalg.norm(
                        np.array(found[i]) - np.array(self._previous_centers[i])
                    )
                )
                for i in self._wanted_ids
            )
            if shift <= self.max_center_shift_px:
                self._stable_count = min(self._stable_count + 1, self.stable_frames)
            else:
                self._stable_count = 1
        else:
            self._stable_count = 1

        self._previous_centers = found
        stable = self._stable_count >= self.stable_frames
        message = "ArUco: stable" if stable else (
            f"ArUco: stabilizing {self._stable_count}/{self.stable_frames}"
        )
        return ArucoState(
            h=h,
            centers=found,
            missing_ids=[],
            stable=stable,
            stable_count=self._stable_count,
            message=message,
        )
