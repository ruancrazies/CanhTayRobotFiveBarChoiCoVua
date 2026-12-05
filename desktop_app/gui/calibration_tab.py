"""The Calibration tab (SPEC 11.1): the four board corners, the camera intrinsics, the board-to-robot mapping and the AS5600
constants.

Done here, for real: click the four board corners on the live camera image (a1, h1, h8, a8), see the 8 x 8 grid they give,
save it as the board calibration (``BoardCalibration``, the file of ``vision.calibration``) or load the saved one; and fit the
two constants ``k`` and ``b`` of an AS5600 from two known joint angles. The fit is shown as lines to copy into settings.yaml,
because the running program never edits that file.

Also done here: the frame on screen is saved as the empty-board image (``vision.calibration.empty_file``), the reference the
OpenCV fallback rectifies into its empty-square image.

Both steps that need the real hardware are here too, each in its own panel: the camera intrinsics from checkerboard poses
(``IntrinsicsPanel``, needs the camera) and the board-to-robot mapping from four squares touched with the gripper
(``MappingPanel``, needs the arm). They can only be tried on the hardware; the logic behind them is tested without it. Homing by
hand goes to the owner of the robot.
"""

from __future__ import annotations

import logging
import os
from typing import Optional

from PySide6.QtCore import Signal
from PySide6.QtGui import QGuiApplication
from PySide6.QtWidgets import (
    QFormLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPushButton,
    QScrollArea,
    QVBoxLayout,
    QWidget,
)

from desktop_app.core.fsm import StateChanged
from desktop_app.core.ui_requests import MAINTENANCE_REHOME, MaintenanceRequest
from desktop_app.gui.bridge import GuiBridge
from desktop_app.gui.button_policy import calibration_editable, jog_enabled
from desktop_app.gui.calibration_math import CalibrationMathError, fit_as5600
from desktop_app.gui.camera_view import CameraView, FrameProvider
from desktop_app.gui.intrinsics_panel import IntrinsicsPanel
from desktop_app.gui.mapping_panel import MappingPanel
from desktop_app.gui.strings_vi import tr
from desktop_app.utils.settings import Settings
from desktop_app.vision.calibration import CORNER_ORDER, BoardCalibration, CalibrationError
from desktop_app.vision.intrinsics import CameraIntrinsics

logger = logging.getLogger(__name__)

# The settings.yaml keys the fitted constants belong to, by joint (electrical.as5600 of settings.yaml).
JOINT_KEYS = {
    "alpha": ("joint1_alpha_k", "joint1_alpha_b_deg"),
    "beta": ("joint2_beta_k", "joint2_beta_b_deg"),
}


class As5600Fit(QWidget):
    """Two readings (ratio r, known angle) of one joint in; k and b out, as lines for settings.yaml."""

    def __init__(self, joint: str, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._joint = joint
        self.r1 = QLineEdit()
        self.angle1 = QLineEdit()
        self.r2 = QLineEdit()
        self.angle2 = QLineEdit()
        self.compute_button = QPushButton(tr("calib.as5600.compute"))
        self.copy_button = QPushButton(tr("button.copy"))
        self.result = QLabel()
        self.result.setWordWrap(True)
        self.copy_button.setEnabled(False)

        form = QFormLayout()
        form.addRow(QLabel(tr("calib.as5600.r1")), self.r1)
        form.addRow(QLabel(tr("calib.as5600.angle1")), self.angle1)
        form.addRow(QLabel(tr("calib.as5600.r2")), self.r2)
        form.addRow(QLabel(tr("calib.as5600.angle2")), self.angle2)
        buttons = QHBoxLayout()
        buttons.addWidget(self.compute_button)
        buttons.addWidget(self.copy_button)
        layout = QVBoxLayout(self)
        layout.addWidget(QLabel(tr(f"calib.as5600.joint_{joint}")))
        layout.addLayout(form)
        layout.addLayout(buttons)
        layout.addWidget(self.result)
        self.compute_button.clicked.connect(self.compute)
        self.copy_button.clicked.connect(self._copy)

    def compute(self) -> Optional[tuple[float, float]]:
        """Fit k and b from the four fields; shows the lines for settings.yaml, or why it cannot."""
        try:
            values = [float(edit.text().replace(",", ".")) for edit in (self.r1, self.angle1, self.r2, self.angle2)]
            k, b = fit_as5600(*values)
        except ValueError as exc:  # a field that is not a number, or CalibrationMathError (a ValueError too)
            self.result.setText(tr("calib.as5600.invalid"))
            self.copy_button.setEnabled(False)
            logger.info("AS5600 fit refused (%s): %s", self._joint, exc if isinstance(exc, CalibrationMathError) else "not a number")
            return None
        key_k, key_b = JOINT_KEYS[self._joint]
        self.result.setText(f"{key_k}: {k:.6f}\n{key_b}: {b:.4f}")
        self.copy_button.setEnabled(True)
        return k, b

    def _copy(self) -> None:
        QGuiApplication.clipboard().setText(self.result.text())


class CalibrationTab(QWidget):
    """Corner picking on the camera image, saving the calibration, the camera intrinsics, the board-to-robot mapping, the AS5600 fit."""

    calibrationChanged = Signal(object)  # BoardCalibration or None: the Play tab draws its grid

    def __init__(
        self,
        bridge: GuiBridge,
        settings: Settings,
        *,
        frame_provider: Optional[FrameProvider] = None,
        raw_frame_provider: Optional[FrameProvider] = None,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._bridge = bridge
        self._settings = settings
        self._corners: list[tuple[float, float]] = []
        self._corners_tag: Optional[str] = None  # the image (undistorted by which intrinsics, None = raw) the corners were clicked on
        self._calibration: Optional[BoardCalibration] = None

        self.camera_view = CameraView(settings.gui, frame_provider)
        self.camera_view.set_picking(True)
        self.camera_view.imageClicked.connect(self._on_image_clicked)

        self.progress_label = QLabel()
        self.message_label = QLabel()
        self.message_label.setWordWrap(True)
        self.reset_button = QPushButton(tr("calib.corners.reset"))
        self.save_button = QPushButton(tr("calib.corners.save"))
        self.load_button = QPushButton(tr("calib.corners.load"))
        self.rehome_button = QPushButton(tr("button.rehome"))
        self.fit_alpha = As5600Fit("alpha")
        self.fit_beta = As5600Fit("beta")
        self.capture_empty_button = QPushButton(tr("calib.empty.capture"))
        self.empty_message_label = QLabel()
        self.empty_message_label.setWordWrap(True)
        self.intrinsics_panel = IntrinsicsPanel(bridge, settings, self.camera_view, raw_frame_provider=raw_frame_provider)
        self.intrinsics_panel.intrinsicsSaved.connect(self._on_intrinsics_saved)
        self.mapping_panel = MappingPanel(bridge, settings)

        right = QVBoxLayout()
        right.addWidget(self._corners_group())
        right.addWidget(self._empty_group())
        right.addWidget(self._intrinsics_group())
        right.addWidget(self._mapping_group())
        right.addWidget(self._as5600_group())
        right.addWidget(self.rehome_button)
        right.addStretch(1)
        content = QWidget()
        content.setLayout(right)
        side = QScrollArea()  # the panels are taller than a small window
        side.setWidgetResizable(True)
        side.setWidget(content)
        side.setFixedWidth(settings.gui.panel.width_px + side.verticalScrollBar().sizeHint().width())
        layout = QHBoxLayout(self)
        layout.addWidget(self.camera_view, 1)
        layout.addWidget(side)

        self.reset_button.clicked.connect(self.reset_corners)
        self.save_button.clicked.connect(self.save)
        self.load_button.clicked.connect(self.load)
        self.capture_empty_button.clicked.connect(self.capture_empty_board)
        self.rehome_button.clicked.connect(lambda: self._bridge.publish(MaintenanceRequest(MAINTENANCE_REHOME)))
        bridge.stateChanged.connect(self._on_state_changed)
        self._update()

    def _corners_group(self) -> QGroupBox:
        box = QGroupBox(tr("calib.corners.title"))
        layout = QVBoxLayout(box)
        help_label = QLabel(tr("calib.corners.help"))
        help_label.setWordWrap(True)
        layout.addWidget(help_label)
        layout.addWidget(self.progress_label)
        row = QHBoxLayout()
        row.addWidget(self.reset_button)
        row.addWidget(self.save_button)
        row.addWidget(self.load_button)
        layout.addLayout(row)
        layout.addWidget(self.message_label)
        return box

    def _empty_group(self) -> QGroupBox:
        box = QGroupBox(tr("calib.empty.title"))
        layout = QVBoxLayout(box)
        help_label = QLabel(tr("calib.empty.help"))
        help_label.setWordWrap(True)
        layout.addWidget(help_label)
        layout.addWidget(self.capture_empty_button)
        layout.addWidget(self.empty_message_label)
        return box

    def _intrinsics_group(self) -> QGroupBox:
        box = QGroupBox(tr("calib.intrinsics.title"))
        QVBoxLayout(box).addWidget(self.intrinsics_panel)
        return box

    def _mapping_group(self) -> QGroupBox:
        box = QGroupBox(tr("calib.mapping.title"))
        QVBoxLayout(box).addWidget(self.mapping_panel)
        return box

    def _as5600_group(self) -> QGroupBox:
        box = QGroupBox(tr("calib.as5600.title"))
        layout = QVBoxLayout(box)
        layout.addWidget(self.fit_alpha)
        layout.addWidget(self.fit_beta)
        return box

    # ------------------------------------------------------------------ #
    # Corners
    # ------------------------------------------------------------------ #

    @property
    def corners(self) -> tuple[tuple[float, float], ...]:
        return tuple(self._corners)

    @property
    def calibration(self) -> Optional[BoardCalibration]:
        return self._calibration

    def _on_image_clicked(self, x: float, y: float) -> None:
        if not calibration_editable(self._bridge.state) or self._calibration is not None:
            return
        tag = self.camera_view.image_tag
        if not self._image_fits_intrinsics(tag):
            self.message_label.setText(tr("calib.corners.not_undistorted"))
            return
        if self._corners and tag != self._corners_tag:  # the image changed under the corners (intrinsics applied): they do not belong together
            self.reset_corners()
            self.message_label.setText(tr("calib.corners.image_changed"))
        if not self._corners:
            self._corners_tag = tag
        self._corners.append((x, y))
        self.camera_view.set_corners(self._corners)
        if len(self._corners) == self._corner_count():
            self._build_calibration()
        self._update()

    def _image_fits_intrinsics(self, tag: Optional[str]) -> bool:
        """The frame on screen is the one the corners must be clicked on: undistorted with the saved intrinsics, or raw when there are none.

        A frame the saved intrinsics could not be applied to (another size than they were measured at) is shown raw: no corner is
        clicked on it, because the detector would refuse that image anyway.
        """
        try:
            saved = CameraIntrinsics.load(self._settings.calibration_path)
        except CalibrationError as exc:
            logger.warning("the saved intrinsics are unusable: %s", exc)
            return tag is None  # the pipeline works on raw frames when the intrinsics are unusable
        return tag == (saved.fingerprint if saved is not None else None)

    def _corner_count(self) -> int:
        return len(CORNER_ORDER)

    def _build_calibration(self) -> None:
        try:
            self._calibration = BoardCalibration.from_corners(
                self._corners,
                self._settings.geometry.squares_per_side,
                self._settings.vision.calibration.corner_margin_squares,
                intrinsics_id=self._corners_tag,
            )
        except CalibrationError as exc:
            logger.warning("the picked corners give no usable board: %s", exc)
            self.message_label.setText(tr("calib.corners.unusable"))
            self.reset_corners()
            return
        self.camera_view.set_calibration(self._calibration)
        self.message_label.setText("")

    def _on_intrinsics_saved(self, _intrinsics: object) -> None:
        """New intrinsics change the undistorted image: corners clicked (or saved) before no longer fit it, so they are picked again."""
        if self._corners or self._calibration is not None:
            self.reset_corners()
        self.message_label.setText(tr("calib.corners.redo_after_intrinsics"))

    def reset_corners(self) -> None:
        self._corners.clear()
        self._corners_tag = None
        self._calibration = None
        self.camera_view.set_corners(())
        self.camera_view.set_calibration(None)
        self._update()

    def save(self) -> bool:
        """Write the picked calibration to the calibration file; the Play tab then draws its grid."""
        if self._calibration is None or not calibration_editable(self._bridge.state):
            return False
        if self.camera_view.has_image and self._calibration.intrinsics_id != self.camera_view.image_tag:
            logger.warning("the picked corners belong to another image than the one on screen: not saved")
            self.message_label.setText(tr("calib.corners.image_changed"))
            self.reset_corners()
            return False
        try:
            self._calibration.save(self._settings.calibration_path)
        except OSError as exc:
            logger.error("cannot save the calibration: %s", exc)
            self.message_label.setText(tr("calib.corners.save_failed"))
            return False
        self.message_label.setText(tr("calib.corners.saved"))
        self.calibrationChanged.emit(self._calibration)
        return True

    def load(self) -> bool:
        """Show the saved calibration (its corners and grid) so it can be checked against the picture."""
        try:
            loaded = BoardCalibration.load(
                self._settings.calibration_path, self._settings.vision.calibration.corner_margin_squares
            )
        except CalibrationError as exc:
            logger.warning("the saved calibration is unusable: %s", exc)
            self.message_label.setText(tr("calib.corners.unusable"))
            return False
        if loaded is None:
            self.message_label.setText(tr("calib.corners.none_saved"))
            return False
        if self.camera_view.has_image and loaded.intrinsics_id != self.camera_view.image_tag:
            logger.warning("the saved calibration was picked on another image than the one on screen (raw vs undistorted, or other intrinsics)")
            self.message_label.setText(tr("calib.corners.stale"))
            return False
        self._calibration = loaded
        self._corners_tag = loaded.intrinsics_id
        self._corners = list(loaded.image_corners)
        self.camera_view.set_corners(self._corners)
        self.camera_view.set_calibration(loaded)
        self.message_label.setText(tr("calib.corners.loaded"))
        self.calibrationChanged.emit(loaded)
        self._update()
        return True

    # ------------------------------------------------------------------ #
    # Empty board
    # ------------------------------------------------------------------ #

    def capture_empty_board(self) -> bool:
        """Save the frame on screen as the empty-board image (PNG), replacing the old one atomically."""
        if not calibration_editable(self._bridge.state):
            return False
        image = self.camera_view.current_image()
        if image is None:
            self.empty_message_label.setText(tr("calib.empty.no_frame"))
            return False
        path = self._settings.empty_image_path
        partial = path.with_name(path.name + ".part")
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            if not image.save(str(partial), "PNG"):
                raise OSError(f"cannot write {partial}")
            os.replace(partial, path)
        except OSError as exc:
            logger.error("cannot save the empty-board image: %s", exc)
            partial.unlink(missing_ok=True)
            self.empty_message_label.setText(tr("calib.empty.save_failed"))
            return False
        logger.info("empty-board image saved: %s", path)
        self.empty_message_label.setText(tr("calib.empty.saved"))
        return True

    # ------------------------------------------------------------------ #
    # State
    # ------------------------------------------------------------------ #

    def _on_state_changed(self, _event: StateChanged) -> None:
        self._update()

    def _update(self) -> None:
        state = self._bridge.state
        editable = calibration_editable(state)
        self.progress_label.setText(tr("calib.corners.progress", done=len(self._corners), total=self._corner_count()))
        self.reset_button.setEnabled(bool(self._corners) and editable)
        self.save_button.setEnabled(self._calibration is not None and editable)
        self.load_button.setEnabled(editable)
        self.capture_empty_button.setEnabled(editable)
        self.rehome_button.setEnabled(jog_enabled(state))
        self.camera_view.set_picking(editable and self._calibration is None)
