"""Camera intrinsics in the Calibration tab (SPEC 8.1): checkerboard poses in, camera matrix and distortion out.

The operator shows a printed checkerboard to the camera in many poses. Each press of the capture button takes the frame on screen,
looks for the checkerboard (``vision.intrinsics.find_checkerboard``) and keeps the pose if it is really new. With
``vision.calibration.intrinsics.min_poses`` poses the intrinsics can be computed; they are shown with their reprojection error and
saved into the calibration file (``vision.calibration.file``, key ``intrinsics``), next to the board corners.

Everything here runs on the GUI thread: finding the corners of one frame and calibrating from a few dozen poses take well under a
second. OpenCV is optional for the rest of the program, so a missing OpenCV only shows a message here.
"""

from __future__ import annotations

import logging
from typing import Optional

import numpy as np
from PySide6.QtCore import Signal
from PySide6.QtGui import QImage
from PySide6.QtWidgets import QHBoxLayout, QLabel, QPushButton, QVBoxLayout, QWidget

from desktop_app.core.fsm import StateChanged
from desktop_app.gui.bridge import GuiBridge
from desktop_app.gui.button_policy import calibration_editable
from desktop_app.gui.camera_view import CameraView, FrameProvider
from desktop_app.gui.strings_vi import tr
from desktop_app.utils.settings import Settings
from desktop_app.vision.calibration import CalibrationError
from desktop_app.vision.intrinsics import CameraIntrinsics, PoseCollector, calibrate, find_checkerboard

logger = logging.getLogger(__name__)


def qimage_to_gray(image: QImage) -> np.ndarray:
    """An independent (height, width) uint8 gray copy of a QImage."""
    gray = image.convertToFormat(QImage.Format.Format_Grayscale8)
    width, height, stride = gray.width(), gray.height(), gray.bytesPerLine()
    flat = np.frombuffer(gray.constBits(), dtype=np.uint8, count=height * stride)
    return flat.reshape(height, stride)[:, :width].copy()


def array_to_gray(image: np.ndarray) -> np.ndarray:
    """A (height, width) uint8 gray image from a BGR or gray NumPy frame. Needs OpenCV for a colour frame (``ImportError`` otherwise)."""
    if image.ndim > 2:
        import cv2

        return cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    return np.ascontiguousarray(image)


class IntrinsicsPanel(QWidget):
    """Poses are taken from ``raw_frame_provider`` when given: the intrinsics describe the RAW lens, so the checkerboard must be
    found on the frame as the camera gave it, never on the undistorted one the camera view shows (that would measure the lens twice).
    Without it (tests, the demo) the frame on screen is used."""

    intrinsicsSaved = Signal(object)  # the saved CameraIntrinsics: the board corners clicked before are no longer valid

    def __init__(
        self,
        bridge: GuiBridge,
        settings: Settings,
        camera_view: CameraView,
        parent: Optional[QWidget] = None,
        *,
        raw_frame_provider: Optional[FrameProvider] = None,
    ) -> None:
        super().__init__(parent)
        self._bridge = bridge
        self._settings = settings
        self._camera_view = camera_view
        self._raw_provider = raw_frame_provider
        cfg = settings.vision.calibration.intrinsics
        self._cfg = cfg
        self._pattern = (cfg.pattern_columns, cfg.pattern_rows)
        self._collector = PoseCollector(self._pattern, cfg.min_pose_change_px)
        self._result: Optional[CameraIntrinsics] = None

        self.capture_button = QPushButton(tr("calib.intrinsics.capture"))
        self.compute_button = QPushButton(tr("calib.intrinsics.compute"))
        self.save_button = QPushButton(tr("calib.intrinsics.save"))
        self.reset_button = QPushButton(tr("calib.intrinsics.reset"))
        self.progress_label = QLabel()
        self.result_label = QLabel()
        self.result_label.setWordWrap(True)
        self.message_label = QLabel()
        self.message_label.setWordWrap(True)
        help_label = QLabel(
            tr(
                "calib.intrinsics.help",
                columns=cfg.pattern_columns,
                rows=cfg.pattern_rows,
                square=f"{cfg.square_mm:g}",
                poses=cfg.min_poses,
            )
        )
        help_label.setWordWrap(True)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(help_label)
        layout.addWidget(self.progress_label)
        for pair in ((self.capture_button, self.reset_button), (self.compute_button, self.save_button)):
            row = QHBoxLayout()
            for button in pair:
                row.addWidget(button)
            layout.addLayout(row)
        layout.addWidget(self.result_label)
        layout.addWidget(self.message_label)

        self.capture_button.clicked.connect(self.capture)
        self.compute_button.clicked.connect(self.compute)
        self.save_button.clicked.connect(self.save)
        self.reset_button.clicked.connect(self.reset)
        bridge.stateChanged.connect(self._on_state_changed)
        self._show_saved()
        self._update()

    # ------------------------------------------------------------------ #

    @property
    def pose_count(self) -> int:
        return self._collector.count

    @property
    def result(self) -> Optional[CameraIntrinsics]:
        """The intrinsics computed from the poses, not yet (or already) saved; ``None`` before :meth:`compute`."""
        return self._result

    def capture(self) -> bool:
        """Look for the checkerboard in the frame on screen and keep it as a new pose. False with a message when it cannot."""
        if not calibration_editable(self._bridge.state):
            return False
        raw = self._raw_provider() if self._raw_provider is not None else None
        image = None if self._raw_provider is not None else self._camera_view.current_image()
        if raw is None and image is None:
            self.message_label.setText(tr("calib.intrinsics.no_frame"))
            return False
        try:
            if raw is not None:
                gray = array_to_gray(raw.image)
                size = (gray.shape[1], gray.shape[0])
            else:
                assert image is not None
                gray = qimage_to_gray(image)
                size = (image.width(), image.height())
            corners = find_checkerboard(gray, self._pattern)
        except ImportError:
            self.message_label.setText(tr("calib.intrinsics.no_opencv"))
            return False
        if corners is None:
            self.message_label.setText(tr("calib.intrinsics.not_found"))
            return False
        try:
            kept = self._collector.add(corners, size)
        except CalibrationError as exc:
            logger.info("pose refused: %s", exc)
            self.message_label.setText(tr("calib.intrinsics.size_changed"))
            return False
        if not kept:
            self.message_label.setText(tr("calib.intrinsics.too_similar"))
            return False
        self._result = None  # the old result was computed from other poses
        self.result_label.setText("")
        self.message_label.setText(tr("calib.intrinsics.added"))
        self._update()
        return True

    def compute(self) -> Optional[CameraIntrinsics]:
        """Calibrate from the poses kept (needs ``min_poses`` of them) and show the result with its reprojection error."""
        size = self._collector.image_size
        if not calibration_editable(self._bridge.state) or size is None or self._collector.count < self._cfg.min_poses:
            return None
        try:
            result = calibrate(self._collector.poses, size, self._pattern, self._cfg.square_mm)
        except ImportError:
            self.message_label.setText(tr("calib.intrinsics.no_opencv"))
            return None
        except CalibrationError as exc:
            logger.warning("intrinsics failed: %s", exc)
            self.message_label.setText(tr("calib.intrinsics.failed"))
            return None
        self._result = result
        self._show(result)
        self.message_label.setText(tr("calib.intrinsics.poor") if result.rms_px > self._cfg.max_rms_px else "")
        self._update()
        return result

    def save(self) -> bool:
        """Write the computed intrinsics into the calibration file (the board corners in it stay)."""
        if self._result is None or not calibration_editable(self._bridge.state):
            return False
        try:
            self._result.save(self._settings.calibration_path)
        except (OSError, CalibrationError) as exc:
            logger.error("cannot save the intrinsics: %s", exc)
            self.message_label.setText(tr("calib.intrinsics.save_failed"))
            return False
        self.message_label.setText(tr("calib.intrinsics.saved"))
        self.intrinsicsSaved.emit(self._result)
        return True

    def reset(self) -> None:
        self._collector.reset()
        self._result = None
        self.result_label.setText("")
        self.message_label.setText("")
        self._update()

    # ------------------------------------------------------------------ #

    def _show(self, result: CameraIntrinsics) -> None:
        self.result_label.setText(
            tr(
                "calib.intrinsics.result",
                fx=f"{result.fx:.1f}",
                fy=f"{result.fy:.1f}",
                cx=f"{result.cx:.1f}",
                cy=f"{result.cy:.1f}",
                rms=f"{result.rms_px:.2f}",
                poses=result.poses,
            )
        )

    def _show_saved(self) -> None:
        """Show the intrinsics already in the calibration file, if any (a damaged file is the corners' business, not ours)."""
        try:
            saved = CameraIntrinsics.load(self._settings.calibration_path)
        except (CalibrationError, OSError):
            return
        if saved is not None:
            self.result_label.setText(
                tr("calib.intrinsics.saved_info", rms=f"{saved.rms_px:.2f}", poses=saved.poses)
            )

    def _on_state_changed(self, _event: StateChanged) -> None:
        self._update()

    def _update(self) -> None:
        editable = calibration_editable(self._bridge.state)
        enough = self._collector.count >= self._cfg.min_poses
        self.progress_label.setText(tr("calib.intrinsics.progress", done=self._collector.count, total=self._cfg.min_poses))
        self.capture_button.setEnabled(editable)
        self.reset_button.setEnabled(editable and self._collector.count > 0)
        self.compute_button.setEnabled(editable and enough)
        self.save_button.setEnabled(editable and self._result is not None)
