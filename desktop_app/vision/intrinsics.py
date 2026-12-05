"""Camera intrinsics (SPEC 8.1): the camera matrix and the lens distortion, from checkerboard poses.

The operator holds a printed checkerboard in front of the camera in at least ``vision.calibration.intrinsics.min_poses`` different
poses (tilted, near, far, at the edges of the image). For each pose :func:`find_checkerboard` finds the inner corners with
sub-pixel precision; :class:`PoseCollector` keeps the poses that are really different from those already kept; and
:func:`calibrate` runs ``cv2.calibrateCamera`` on them. The result, :class:`CameraIntrinsics`, is saved in the calibration file
(``vision.calibration.file``) under the key ``intrinsics``, next to the board corners.

The intrinsics are measured on RAW frames. ``undistort.py`` applies them to every frame before the board corners are clicked, the
homography is computed and the detector runs, so the homography of ``calibration.py`` belongs to the undistorted image (it records
:attr:`CameraIntrinsics.fingerprint` of it). Points can also be undistorted one by one (:meth:`CameraIntrinsics.undistort_points`).

OpenCV is imported inside the functions that need it, so importing this module costs nothing and the pure parts (the collector,
the file) work and are tested without it.
"""

from __future__ import annotations

import hashlib
import json
import logging
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Sequence

import numpy as np

from desktop_app.vision.calibration import (
    INTRINSICS_KEY,
    CalibrationError,
    read_document,
    read_document_or_empty,
    write_document,
)

logger = logging.getLogger(__name__)

MATRIX_SIZE = 3  # mathematics: a camera matrix is 3 x 3
SUBPIXEL_WINDOW = (11, 11)  # OpenCV practice: half side of the cornerSubPix search window, px
SUBPIXEL_ITERATIONS = 30  # OpenCV practice: iteration cap of cornerSubPix and calibrateCamera
SUBPIXEL_EPSILON = 0.001  # OpenCV practice: stop of cornerSubPix and calibrateCamera, px


@dataclass(frozen=True)
class CameraIntrinsics:
    """The result of one calibration run."""

    camera_matrix: tuple[tuple[float, ...], ...]  # 3 x 3: fx 0 cx / 0 fy cy / 0 0 1
    distortion: tuple[float, ...]  # k1 k2 p1 p2 k3 (OpenCV order)
    image_size: tuple[int, int]  # width, height of the frames the poses were taken from
    rms_px: float  # RMS reprojection error of the run
    poses: int  # how many poses it used
    pattern: tuple[int, int]  # inner corners (columns, rows)
    square_mm: float  # printed size of one checkerboard square

    def __post_init__(self) -> None:
        if len(self.camera_matrix) != MATRIX_SIZE or any(len(row) != MATRIX_SIZE for row in self.camera_matrix):
            raise CalibrationError("the camera matrix must be 3 x 3")
        numbers = [v for row in self.camera_matrix for v in row] + list(self.distortion) + [self.rms_px, self.square_mm]
        if not all(math.isfinite(v) for v in numbers):
            raise CalibrationError("the intrinsics hold a number that is not finite")
        if self.camera_matrix[0][0] <= 0 or self.camera_matrix[1][1] <= 0:
            raise CalibrationError("the focal lengths must be > 0")
        if min(self.image_size) <= 0 or self.poses < 1:
            raise CalibrationError("the image size and the number of poses must be positive")

    @property
    def fx(self) -> float:
        return self.camera_matrix[0][0]

    @property
    def fy(self) -> float:
        return self.camera_matrix[1][1]

    @property
    def cx(self) -> float:
        return self.camera_matrix[0][2]

    @property
    def cy(self) -> float:
        return self.camera_matrix[1][2]

    @property
    def fingerprint(self) -> str:
        """A name for the undistorted image these intrinsics produce.

        A board calibration records it (``BoardCalibration.intrinsics_id``) to prove that its corners were clicked on that image;
        any change of the camera matrix, the distortion or the image size gives another name.
        """
        content = json.dumps([self.camera_matrix, self.distortion, self.image_size], sort_keys=True)
        return hashlib.sha256(content.encode("utf-8")).hexdigest()

    def matrix_array(self) -> np.ndarray:
        return np.array(self.camera_matrix, dtype=float)

    def distortion_array(self) -> np.ndarray:
        return np.array(self.distortion, dtype=float)

    def undistort_points(self, points: Sequence[tuple[float, float]]) -> list[tuple[float, float]]:
        """Pixel positions as they would be without the lens distortion (still in pixels)."""
        import cv2

        raw = np.array(points, dtype=np.float64).reshape(-1, 1, 2)
        fixed = cv2.undistortPoints(raw, self.matrix_array(), self.distortion_array(), P=self.matrix_array())
        return [(float(x), float(y)) for x, y in fixed.reshape(-1, 2)]

    # ------------------------------------------------------------------ file

    def to_dict(self) -> dict:
        return {
            "camera_matrix": [list(row) for row in self.camera_matrix],
            "distortion": list(self.distortion),
            "image_size": list(self.image_size),
            "rms_px": self.rms_px,
            "poses": self.poses,
            "pattern": list(self.pattern),
            "square_mm": self.square_mm,
        }

    @classmethod
    def from_dict(cls, data: object) -> "CameraIntrinsics":
        try:
            assert isinstance(data, dict)
            return cls(
                camera_matrix=tuple(tuple(float(v) for v in row) for row in data["camera_matrix"]),
                distortion=tuple(float(v) for v in data["distortion"]),
                image_size=(int(data["image_size"][0]), int(data["image_size"][1])),
                rms_px=float(data["rms_px"]),
                poses=int(data["poses"]),
                pattern=(int(data["pattern"][0]), int(data["pattern"][1])),
                square_mm=float(data["square_mm"]),
            )
        except (AssertionError, KeyError, IndexError, TypeError, ValueError) as exc:
            if isinstance(exc, CalibrationError):
                raise
            raise CalibrationError(f"the intrinsics in the calibration file are unusable: {exc}") from exc

    def save(self, path: Path) -> None:
        """Write the intrinsics into the calibration file, keeping every other key (the board corners). Atomic."""
        document = read_document_or_empty(path)
        document[INTRINSICS_KEY] = self.to_dict()
        write_document(path, document)
        logger.info("camera intrinsics saved to %s (%d poses, RMS %.3f px)", path, self.poses, self.rms_px)

    @classmethod
    def load(cls, path: Path) -> Optional["CameraIntrinsics"]:
        """The saved intrinsics, or ``None`` when the file has none yet.

        Raises:
            CalibrationError: the file is damaged, or the intrinsics in it are unusable.
        """
        document = read_document(path)
        if INTRINSICS_KEY not in document:
            return None
        return cls.from_dict(document[INTRINSICS_KEY])


def intrinsics_in_document(document: dict) -> Optional[CameraIntrinsics]:
    """The intrinsics of an already parsed calibration file (a backup being checked before it is restored)."""
    if INTRINSICS_KEY not in document:
        return None
    return CameraIntrinsics.from_dict(document[INTRINSICS_KEY])


# --------------------------------------------------------------------------- #
# Finding the checkerboard
# --------------------------------------------------------------------------- #


def find_checkerboard(gray: np.ndarray, pattern: tuple[int, int]) -> Optional[np.ndarray]:
    """The inner corners of the checkerboard in an 8 bit gray image, refined to sub-pixel, or ``None`` when it is not (fully) seen.

    Args:
        gray: (height, width) uint8.
        pattern: inner corners (columns, rows) as OpenCV counts them.

    Returns:
        (columns * rows, 2) float32 pixel positions, in the order OpenCV gives them.
    """
    import cv2

    if gray.ndim != 2:
        raise CalibrationError("the checkerboard is searched in a gray image")
    found, corners = cv2.findChessboardCorners(
        gray, pattern, cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE + cv2.CALIB_CB_FAST_CHECK
    )
    if not found:
        return None
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, SUBPIXEL_ITERATIONS, SUBPIXEL_EPSILON)
    refined = cv2.cornerSubPix(gray, corners, SUBPIXEL_WINDOW, (-1, -1), criteria)
    return refined.reshape(-1, 2).astype(np.float32)


# --------------------------------------------------------------------------- #
# Keeping the poses
# --------------------------------------------------------------------------- #


class PoseCollector:
    """The checkerboard poses kept so far, for one image size and one pattern.

    A pose is kept only when it differs from every kept pose by at least ``min_change_px`` (the mean distance between the same
    corners), so pressing the button twice without moving the board does not count twice. The poses must all come from frames of the
    same size: a different size is refused, because the intrinsics belong to one resolution.
    """

    def __init__(self, pattern: tuple[int, int], min_change_px: float) -> None:
        self._pattern = pattern
        self._min_change = float(min_change_px)
        self._poses: list[np.ndarray] = []
        self._size: Optional[tuple[int, int]] = None

    @property
    def count(self) -> int:
        return len(self._poses)

    @property
    def image_size(self) -> Optional[tuple[int, int]]:
        return self._size

    @property
    def poses(self) -> tuple[np.ndarray, ...]:
        return tuple(self._poses)

    def reset(self) -> None:
        self._poses.clear()
        self._size = None

    def add(self, corners: np.ndarray, image_size: tuple[int, int]) -> bool:
        """Keep ``corners`` as a new pose. False (nothing kept) when it is too like a pose already kept.

        Raises:
            CalibrationError: the wrong number of corners, or a frame of another size than the poses kept.
        """
        corners = np.asarray(corners, dtype=np.float32).reshape(-1, 2)
        expected = self._pattern[0] * self._pattern[1]
        if corners.shape[0] != expected or not np.isfinite(corners).all():
            raise CalibrationError(f"a pose has {expected} finite corners, got {corners.shape[0]}")
        if self._size is not None and image_size != self._size:
            raise CalibrationError(f"the frame is {image_size[0]} x {image_size[1]}, the poses kept are {self._size[0]} x {self._size[1]}")
        for kept in self._poses:
            if float(np.mean(np.hypot(*(kept - corners).T))) < self._min_change:
                return False
        self._size = image_size
        self._poses.append(corners)
        return True


def _object_points(pattern: tuple[int, int], square_mm: float) -> np.ndarray:
    grid = np.zeros((pattern[0] * pattern[1], 3), np.float32)
    grid[:, :2] = np.mgrid[0 : pattern[0], 0 : pattern[1]].T.reshape(-1, 2) * square_mm
    return grid


def calibrate(
    poses: Sequence[np.ndarray], image_size: tuple[int, int], pattern: tuple[int, int], square_mm: float
) -> CameraIntrinsics:
    """Run ``cv2.calibrateCamera`` on the kept poses.

    Raises:
        CalibrationError: no poses, or OpenCV cannot solve them (degenerate poses).
    """
    import cv2

    if not poses:
        raise CalibrationError("no checkerboard pose to calibrate from")
    object_points = [_object_points(pattern, square_mm)] * len(poses)
    image_points = [np.asarray(p, dtype=np.float32).reshape(-1, 1, 2) for p in poses]
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, SUBPIXEL_ITERATIONS, SUBPIXEL_EPSILON)
    try:
        rms, matrix, distortion, _rvecs, _tvecs = cv2.calibrateCamera(
            object_points, image_points, image_size, None, None, criteria=criteria
        )
    except cv2.error as exc:
        raise CalibrationError(f"OpenCV could not calibrate from these poses: {exc}") from exc
    return CameraIntrinsics(
        camera_matrix=tuple(tuple(float(v) for v in row) for row in matrix),
        distortion=tuple(float(v) for v in np.asarray(distortion).reshape(-1)),
        image_size=(int(image_size[0]), int(image_size[1])),
        rms_px=float(rms),
        poses=len(poses),
        pattern=(int(pattern[0]), int(pattern[1])),
        square_mm=float(square_mm),
    )
