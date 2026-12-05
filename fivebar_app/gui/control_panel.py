"""The right-hand panel of the Play tab: program switch, ESP32 status, mode, side, game buttons, move list.

No camera, model or YOLO controls. Which control is enabled comes from ``apply_controls`` (FSM state through
``desktop_app.gui.button_policy``); what a click does is decided by the Play tab.
"""

from __future__ import annotations

from typing import Optional, Sequence

import chess
from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import QCheckBox, QComboBox, QFormLayout, QGridLayout, QGroupBox, QLabel, QListWidget, QPushButton, QVBoxLayout, QWidget

from desktop_app.core.engine import MODE_KEYS
from desktop_app.gui.button_policy import ControlStates
from desktop_app.utils import theme
from desktop_app.utils.settings import GuiConfig
from fivebar_app.arm_events import Esp32Status
from fivebar_app.esp32_monitor import Esp32State
from fivebar_app.gui.strings import STRINGS, tr

STATE_COLORS = {
    Esp32State.CONNECTED.value: theme.STATUS_ERROR,  # final application: the old chessrobot firmware cannot be driven
    Esp32State.CONNECTING.value: theme.STATUS_WARN,
    Esp32State.MISMATCH.value: theme.STATUS_WARN,
    Esp32State.NO_PORT.value: theme.STATUS_ERROR,
    Esp32State.UNREACHABLE.value: theme.STATUS_ERROR,
    Esp32State.LOST.value: theme.STATUS_ERROR,
    Esp32State.TESTER.value: theme.STATUS_OK,
}


def esp32_headline(status: Esp32Status) -> str:
    """``ESP32: ĐÃ KẾT NỐI`` and the like, for the header badge."""
    return tr("esp32.badge", state=tr(f"esp32.state.{status.state}"))


def esp32_alarm_text(code: str) -> str:
    key = f"esp32.alarm.{code}"
    return tr(key) if key in STRINGS else code


def esp32_hint(status: Esp32Status) -> str:
    key = f"esp32.hint.{status.state}"
    return tr(key) if key in STRINGS else ""


class FiveBarControlPanel(QWidget):
    programClicked = Signal()
    modeChosen = Signal(str)
    startClicked = Signal()
    pauseResumeClicked = Signal()
    newGameClicked = Signal()
    confirmClicked = Signal()
    resyncClicked = Signal()
    savePgnClicked = Signal()

    def __init__(self, gui: GuiConfig, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setFixedWidth(gui.panel.width_px)
        self.program_button = QPushButton(tr("program.on"))
        self.esp32_state_label = QLabel()
        self.esp32_info_label = QLabel()  # port and firmware on one line
        self.esp32_alarms_label = QLabel()
        self.esp32_hint_label = QLabel()
        for label in (self.esp32_alarms_label, self.esp32_hint_label):
            label.setWordWrap(True)
        self.esp32_hint_label.setStyleSheet(f"color: {theme.TEXT_MUTED};")
        self.real_arm_check = QCheckBox(tr("panel.real_arm"))
        self.real_arm_check.setToolTip(tr("panel.real_arm.tip"))
        self.real_arm_check.setVisible(False)  # shown by the window when a bench-test link exists
        self.skip_z_check = QCheckBox(tr("panel.skip_z"))
        self.skip_z_check.setToolTip(tr("panel.skip_z.tip"))
        self.skip_z_check.setVisible(False)  # same rule as the real arm box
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
        self.resync_button = QPushButton(tr("button.resync"))
        self.save_pgn_button = QPushButton(tr("button.save_pgn"))
        self.move_list = QListWidget()
        self.move_list.setMinimumHeight(gui.panel.move_list_min_px)
        self.captured_label = QLabel()
        self.captured_label.setWordWrap(True)

        root = QVBoxLayout(self)
        root.addWidget(self._program_group())
        root.addWidget(self._esp32_group())
        root.addWidget(self._game_group())
        root.addWidget(self._moves_group(), 1)
        self.program_button.clicked.connect(self.programClicked)
        self.start_button.clicked.connect(self.startClicked)
        self.pause_button.clicked.connect(self.pauseResumeClicked)
        self.new_game_button.clicked.connect(self.newGameClicked)
        self.confirm_button.clicked.connect(self.confirmClicked)
        self.resync_button.clicked.connect(self.resyncClicked)
        self.save_pgn_button.clicked.connect(self.savePgnClicked)
        self.mode_combo.activated.connect(lambda index: self.modeChosen.emit(str(self.mode_combo.itemData(index))))
        for button in self.findChildren(QPushButton):  # a stray Space or Enter must never press Start or Confirm
            button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.set_esp32(None)

    # ------------------------------------------------------------------ #

    def _program_group(self) -> QGroupBox:
        box = QGroupBox(tr("panel.group.program"))
        QVBoxLayout(box).addWidget(self.program_button)
        return box

    def _esp32_group(self) -> QGroupBox:
        box = QGroupBox(tr("panel.group.esp32"))
        layout = QVBoxLayout(box)
        for label in (self.esp32_state_label, self.esp32_info_label, self.esp32_alarms_label, self.esp32_hint_label):
            layout.addWidget(label)
        layout.addWidget(self.real_arm_check)
        layout.addWidget(self.skip_z_check)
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

    # ------------------------------------------------------------------ #

    def apply_controls(self, controls: ControlStates) -> None:
        """Enable and caption the controls for one FSM state. ``yolo_switch`` / ``yolo_on`` of the policy mean: the program switch."""
        self.program_button.setEnabled(controls.yolo_switch)
        self.program_button.setText(tr("program.off" if controls.yolo_on else "program.on"))
        self.mode_combo.setEnabled(controls.mode)
        self.side_combo.setEnabled(controls.side)
        self.start_button.setEnabled(controls.start)
        self.start_button.setText(tr("button.retry" if controls.start_is_retry else "button.start"))
        self.pause_button.setEnabled(controls.pause_resume)
        self.pause_button.setText(tr("button.resume" if controls.pause_resume_is_resume else "button.pause"))
        self.new_game_button.setEnabled(controls.new_game)
        self.confirm_button.setEnabled(controls.confirm)
        self.resync_button.setEnabled(controls.resync)
        self.resync_button.setText(tr("button.rehome" if controls.resync_is_rehome else "button.resync"))
        self.save_pgn_button.setEnabled(controls.save_pgn)

    def set_esp32(self, status: Optional[Esp32Status]) -> None:
        if status is None:
            status = Esp32Status(Esp32State.CONNECTING.value)
        color = STATE_COLORS.get(status.state, theme.TEXT)
        self.esp32_state_label.setText(esp32_headline(status))
        self.esp32_state_label.setStyleSheet(f"color: {color}; font-weight: bold;")
        port = tr("esp32.port", port=status.port) if status.port else tr("esp32.port_none")
        firmware = tr("esp32.firmware", firmware=status.firmware, protocol=status.protocol) if status.firmware else ""
        self.esp32_info_label.setText(f"{port}\n{firmware}" if firmware else port)
        self.esp32_alarms_label.setText(tr("esp32.alarms", alarms=", ".join(status.alarms)) if status.alarms else tr("esp32.alarms_none"))
        self.esp32_alarms_label.setToolTip("\n".join(esp32_alarm_text(code) for code in status.alarms))
        hint = esp32_hint(status)
        self.esp32_hint_label.setText(hint)
        self.esp32_hint_label.setVisible(bool(hint))
        self.esp32_hint_label.setToolTip(status.detail)

    def set_moves(self, lines: Sequence[str]) -> None:
        self.move_list.clear()
        self.move_list.addItems(list(lines))
        self.move_list.scrollToBottom()

    def set_captured(self, text: str) -> None:
        self.captured_label.setText(text)

    @property
    def human_color(self) -> chess.Color:
        return bool(self.side_combo.currentData())

    @property
    def mode_key(self) -> str:
        return str(self.mode_combo.currentData())
