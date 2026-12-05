"""The control widget on the right of the Play tab (SPEC 11.1): camera, model, YOLO switch, mode, side, Start, Pause/Resume,
New game, Confirm, Resync, the move list and the captured pieces.

Behind the demo session (``set_demo(True)``) the camera / model / YOLO group is hidden (there is nothing to choose and Start
switches the system on by itself) and Confirm gives its place to Take back: a move clicked on the board is played at once.

It is only widgets. Which of them is enabled comes from ``apply_controls`` (the FSM state through ``button_policy``) and what
a click does is decided by the Play tab, which listens to the signals below. The Emergency Stop is not here: it lives in the
main window header so it is visible on every tab.
"""

from __future__ import annotations

from pathlib import Path
from typing import Optional, Sequence

import chess
from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (
    QComboBox,
    QFormLayout,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QListWidget,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from desktop_app.core.engine import MODE_KEYS
from desktop_app.gui.button_policy import ControlStates
from desktop_app.gui.camera_directory import CameraInfo
from desktop_app.gui.strings_vi import tr
from desktop_app.utils.settings import GuiConfig


class ControlPanel(QWidget):
    """All the Play tab controls except the Emergency Stop."""

    refreshCamerasClicked = Signal()
    cameraChosen = Signal(object)  # CameraInfo
    modelChosen = Signal(str)  # path of a file in the model folder
    browseModelClicked = Signal()
    yoloToggled = Signal()
    modeChosen = Signal(str)  # engine mode key
    startClicked = Signal()
    pauseResumeClicked = Signal()
    newGameClicked = Signal()
    confirmClicked = Signal()
    takeBackClicked = Signal()
    resyncClicked = Signal()
    savePgnClicked = Signal()

    def __init__(self, gui: GuiConfig, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setFixedWidth(gui.panel.width_px)

        self.camera_combo = QComboBox()
        self.refresh_button = QPushButton(tr("button.refresh"))
        self.model_combo = QComboBox()
        self.browse_button = QPushButton(tr("button.browse"))
        self.yolo_button = QPushButton(tr("label.yolo_switch"))
        self.yolo_button.setCheckable(True)
        self.mode_combo = QComboBox()
        for key in MODE_KEYS:
            self.mode_combo.addItem(tr(f"mode.{key}"), key)
        self.side_combo = QComboBox()
        self.side_combo.addItem(tr("side.white"), chess.WHITE)
        self.side_combo.addItem(tr("side.black"), chess.BLACK)

        self.start_button = QPushButton(tr("button.start"))
        self.pause_button = QPushButton(tr("button.pause"))
        self.new_game_button = QPushButton(tr("button.new_game"))
        self.confirm_button = QPushButton(tr("button.confirm"))
        self.take_back_button = QPushButton(tr("button.take_back"))
        self.take_back_button.setToolTip(tr("tip.take_back"))
        self.take_back_button.hide()  # demo only (set_demo)
        self.resync_button = QPushButton(tr("button.resync"))
        self.save_pgn_button = QPushButton(tr("button.save_pgn"))

        self.move_list = QListWidget()
        self.move_list.setMinimumHeight(gui.panel.move_list_min_px)
        self.captured_label = QLabel()
        self.captured_label.setWordWrap(True)

        root = QVBoxLayout(self)
        self.source_group = self._source_group()
        root.addWidget(self.source_group)
        root.addWidget(self._game_group())
        root.addWidget(self._moves_group(), 1)
        self._connect()
        self._no_keyboard_focus_for_buttons()

    # ------------------------------------------------------------------ #
    # Layout
    # ------------------------------------------------------------------ #

    def _source_group(self) -> QGroupBox:
        box = QGroupBox(tr("panel.group.source"))
        form = QFormLayout(box)
        camera_row = QHBoxLayout()
        camera_row.addWidget(self.camera_combo, 1)
        camera_row.addWidget(self.refresh_button)
        model_row = QHBoxLayout()
        model_row.addWidget(self.model_combo, 1)
        model_row.addWidget(self.browse_button)
        form.addRow(QLabel(tr("label.camera")), camera_row)
        form.addRow(QLabel(tr("label.model")), model_row)
        form.addRow(self.yolo_button)
        return box

    def _game_group(self) -> QGroupBox:
        box = QGroupBox(tr("panel.group.game"))
        layout = QVBoxLayout(box)
        form = QFormLayout()
        form.addRow(QLabel(tr("label.mode")), self.mode_combo)
        form.addRow(QLabel(tr("label.side")), self.side_combo)
        layout.addLayout(form)
        grid = QGridLayout()
        grid.addWidget(self.start_button, 0, 0)
        grid.addWidget(self.pause_button, 0, 1)
        grid.addWidget(self.new_game_button, 1, 0)
        grid.addWidget(self.confirm_button, 1, 1)
        grid.addWidget(self.take_back_button, 1, 1)  # the same place: only one of the two is shown
        grid.addWidget(self.resync_button, 2, 0, 1, 2)
        layout.addLayout(grid)
        return box

    def _moves_group(self) -> QGroupBox:
        box = QGroupBox(tr("label.moves"))
        layout = QVBoxLayout(box)
        layout.addWidget(self.move_list, 1)
        layout.addWidget(QLabel(tr("label.captured")))
        layout.addWidget(self.captured_label)
        layout.addWidget(self.save_pgn_button)
        return box

    def _connect(self) -> None:
        self.refresh_button.clicked.connect(self.refreshCamerasClicked)
        self.browse_button.clicked.connect(self.browseModelClicked)
        self.yolo_button.clicked.connect(self.yoloToggled)
        self.start_button.clicked.connect(self.startClicked)
        self.pause_button.clicked.connect(self.pauseResumeClicked)
        self.new_game_button.clicked.connect(self.newGameClicked)
        self.confirm_button.clicked.connect(self.confirmClicked)
        self.take_back_button.clicked.connect(self.takeBackClicked)
        self.resync_button.clicked.connect(self.resyncClicked)
        self.save_pgn_button.clicked.connect(self.savePgnClicked)
        self.camera_combo.activated.connect(self._on_camera_activated)
        self.model_combo.activated.connect(self._on_model_activated)
        self.mode_combo.activated.connect(self._on_mode_activated)

    def _on_camera_activated(self, index: int) -> None:
        camera = self.camera_combo.itemData(index)
        if camera is not None:
            self.cameraChosen.emit(camera)

    def _on_model_activated(self, index: int) -> None:
        path = self.model_combo.itemData(index)
        if path:
            self.modelChosen.emit(str(path))

    def _on_mode_activated(self, index: int) -> None:
        self.modeChosen.emit(str(self.mode_combo.itemData(index)))

    # ------------------------------------------------------------------ #
    # What the panel shows
    # ------------------------------------------------------------------ #

    def apply_controls(self, controls: ControlStates) -> None:
        """Enable, check and caption the controls for one FSM state (the FSM decides; this only mirrors it)."""
        self.camera_combo.setEnabled(controls.camera)
        self.refresh_button.setEnabled(controls.refresh_cameras)
        self.model_combo.setEnabled(controls.model)
        self.browse_button.setEnabled(controls.browse_model)
        self.yolo_button.setEnabled(controls.yolo_switch)
        self.yolo_button.setChecked(controls.yolo_on)  # never trust the click: a refused or deferred request changes nothing
        self.mode_combo.setEnabled(controls.mode)
        self.side_combo.setEnabled(controls.side)
        self.start_button.setEnabled(controls.start)
        self.start_button.setText(tr("button.retry" if controls.start_is_retry else "button.start"))
        self.pause_button.setEnabled(controls.pause_resume)
        self.pause_button.setText(tr("button.resume" if controls.pause_resume_is_resume else "button.pause"))
        self.new_game_button.setEnabled(controls.new_game)
        self.confirm_button.setEnabled(controls.confirm)
        self.take_back_button.setEnabled(controls.take_back)
        self.resync_button.setEnabled(controls.resync)
        self.resync_button.setText(tr("button.rehome" if controls.resync_is_rehome else "button.resync"))
        self.save_pgn_button.setEnabled(controls.save_pgn)

    def set_demo(self, demo: bool) -> None:
        """Demo layout: no camera / model / YOLO group, Take back instead of Confirm."""
        self.source_group.setVisible(not demo)
        self.confirm_button.setVisible(not demo)
        self.take_back_button.setVisible(demo)

    def set_cameras(self, cameras: Sequence[CameraInfo], select: Optional[CameraInfo] = None) -> None:
        """Fill the camera list; ``select`` (matched by name) is shown as the current one."""
        self.camera_combo.clear()
        if not cameras:
            self.camera_combo.addItem(tr("camera.none_found"), None)
            return
        self.camera_combo.addItem(tr("camera.none_chosen"), None)
        for camera in cameras:
            self.camera_combo.addItem(camera.name, camera)
        if select is not None:
            index = self.camera_combo.findText(select.name)
            if index >= 0:
                self.camera_combo.setCurrentIndex(index)

    def set_models(self, paths: Sequence[str], current: Optional[str] = None) -> None:
        """Fill the model list with file paths (shown by file name); ``current`` is the loaded one."""
        self.model_combo.clear()
        if not paths:
            self.model_combo.addItem(tr("model.none"), None)
            return
        for path in paths:
            self.model_combo.addItem(Path(path).name, path)
        if current is not None:
            index = self.model_combo.findData(current)
            if index >= 0:
                self.model_combo.setCurrentIndex(index)

    def set_moves(self, lines: Sequence[str]) -> None:
        """One text line per full move, for example ``1. e4 e5``."""
        self.move_list.clear()
        self.move_list.addItems(list(lines))
        self.move_list.scrollToBottom()

    def set_captured(self, text: str) -> None:
        self.captured_label.setText(text)

    @property
    def human_color(self) -> chess.Color:
        return bool(self.side_combo.currentData())

    def set_human_color(self, color: chess.Color) -> None:
        self.side_combo.setCurrentIndex(self.side_combo.findData(color))

    @property
    def mode_key(self) -> str:
        return str(self.mode_combo.currentData())

    def set_mode_key(self, key: str) -> None:
        index = self.mode_combo.findData(key)
        if index >= 0:
            self.mode_combo.setCurrentIndex(index)

    def _no_keyboard_focus_for_buttons(self) -> None:
        """Buttons do not take keyboard focus: a stray Space or Enter must never press Start, Resync or Confirm."""
        for button in self.findChildren(QPushButton):
            button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
