"""Lens undistortion of the camera frames (SPEC 8.1): the intrinsics of ``intrinsics.py`` applied to every frame.

The intrinsics (camera matrix and distortion) are measured on RAW frames and saved in the calibration file. From them
:class:`Undistorter` builds the remap tables once (``cv2.initUndistortRectifyMap``) and straightens each frame
(``cv2.remap``). The VisionStation does this before everything else: the camera view, the four board corners that the
operator clicks, the homography, the YOLO detector and the OpenCV fallback all work on the undistorted image.

The new camera matrix of the output is the measured one, so the undistorted frame has the size and the focal length of the raw
one (a thin black rim may appear at the edges of a strongly distorted lens) and :meth:`CameraIntrinsics.undistort_points` stays
consistent with the image.

The board homography depends on WHICH image the corners were clicked on. :attr:`CameraIntrinsics.fingerprint` names the
intrinsics; a ``BoardCalibration`` records the fingerprint of the image it was picked on (``None`` = the raw image), and
:func:`board_mismatch` says why a calibration does not belong to the image now being produced. A mismatch must be fixed by
clicking the corners again: the old homography would be shifted against the new image.

The intrinsics belong to one resolution. A frame of the same aspect ratio but another size is handled by scaling the camera matrix
(the distortion coefficients are relative to the focal length and do not change); any other size is refused.

OpenCV is imported inside the functions that need it, so importing this module costs nothing.
"""

from __future__ import annotations

import logging
import threading
from typing import Optional

import numpy as np

from desktop_app.vision.intrinsics import CameraIntrinsics

logger = logging.getLogger(__name__)


class UndistortError(ValueError):
    """A frame cannot be undistorted with these intrinsics (an image size that does not fit them)."""


def board_mismatch(board_intrinsics_id: Optional[str], current_intrinsics_id: Optional[str]) -> Optional[str]:
    """Why a board calibration picked on the image of ``board_intrinsics_id`` does not fit the image of ``current_intrinsics_id``.

    ``None`` stands for the raw image (no undistortion). Returns ``None`` when they are the same image, else a sentence for the log
    and the operator: the four corners must be clicked again.
    """
    if board_intrinsics_id == current_intrinsics_id:
        return None
    if current_intrinsics_id is None:
        return (
            "the board corners were clicked on an undistorted image, but there are no camera intrinsics to undistort the frames "
            "with now: measure the intrinsics again, or click the four corners again on the raw image"
        )
    if board_intrinsics_id is None:
        return (
            "the board corners were clicked on the raw image, but the frames are undistorted now: "
            "click the four corners again in the Calibration tab"
        )
    return (
        "the board corners were clicked on the image of other camera intrinsics than the ones in use: "
        "click the four corners again in the Calibration tab"
    )


class Undistorter:
    """Straightens frames with one set of intrinsics. Safe to call from several threads."""

    def __init__(self, intrinsics: CameraIntrinsics) -> None:
        self._intrinsics = intrinsics
        self._maps: dict[tuple[int, int], tuple[np.ndarray, np.ndarray]] = {}
        self._lock = threading.Lock()

    @property
    def intrinsics(self) -> CameraIntrinsics:
        return self._intrinsics

    @property
    def fingerprint(self) -> str:
        """Names the image this produces (see :attr:`CameraIntrinsics.fingerprint`)."""
        return self._intrinsics.fingerprint

    def _maps_for(self, width: int, height: int) -> tuple[np.ndarray, np.ndarray]:
        with self._lock:
            cached = self._maps.get((width, height))
            if cached is not None:
                return cached
            import cv2

            raw_width, raw_height = self._intrinsics.image_size
            if width * raw_height != height * raw_width:  # exact: only a pure resize keeps the lens model valid
                raise UndistortError(
                    f"the frame is {width} x {height}, the camera intrinsics were measured at {raw_width} x {raw_height} "
                    "(another aspect ratio): measure the intrinsics again at the resolution in use"
                )
            matrix = self._intrinsics.matrix_array()
            matrix = np.diag([width / raw_width, height / raw_height, 1.0]) @ matrix
            map1, map2 = cv2.initUndistortRectifyMap(
                matrix, self._intrinsics.distortion_array(), None, matrix, (width, height), cv2.CV_16SC2
            )
            self._maps[(width, height)] = (map1, map2)
            return map1, map2

    def undistort(self, image: np.ndarray) -> np.ndarray:
        """The frame as it would be without the lens distortion (same size).

        Raises:
            UndistortError: the frame size does not fit the intrinsics.
        """
        import cv2

        height, width = image.shape[:2]
        map1, map2 = self._maps_for(width, height)
        return cv2.remap(image, map1, map2, cv2.INTER_LINEAR)
