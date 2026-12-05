"""The Maintenance tab (SPEC 11.1): jog the robot while the FSM is idle, set the offset of each square in the CorrectionMap (or
reset the whole map), back up and restore the calibration, check the connections.

Jogging, the offsets and the CorrectionMap reset only publish requests (``JogRequest``, ``HoverRequest``, ``SetOffsetsRequest``,
``MaintenanceRequest``); the owner of the robot acts on them and answers with ``MaintenanceDone`` / ``ConnectionReport`` /
``CorrectionMapChanged``. Backup and restore are plain file work done here.

Layout: two columns of cards. Left: jogging, the saved offsets (the CorrectionMap) with its reset, the calibration files and the
connections. Right: the offset of one square (choose it, take the gripper there, nudge, save).

Offsets (SPEC 6.5): the operator picks a square, takes the gripper over it (``SquareProbe``), nudges it with X / Y until it stands
over the true centre of the square on the real board, and saves. The draft offset is what the probe has moved by; saving writes it
into the CorrectionMap, which the Move Planner adds to the centre of that square from then on.
"""

from __future__ import annotations

import logging
from datetime import datetime
from pathlib import Path
from typing import Callable, Optional

import chess
from PySide6.QtWidgets import (
    QAbstractItemView,
    QComboBox,
    QFileDialog,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QMessageBox,
    QPushButton,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from desktop_app.core.fsm import StateChanged
from desktop_app.core.ui_requests import (
    MAINTENANCE_CHECK_CONNECTIONS,
    MAINTENANCE_HOVER,
    MAINTENANCE_RESET_CORRECTION_MAP,
    MAINTENANCE_SET_OFFSETS,
    MAINTENANCE_SHOW_CORRECTION_MAP,
    ConnectionReport,
    CorrectionMapChanged,
    JogRequest,
    MaintenanceDone,
    MaintenanceRequest,
    SetOffsetsRequest,
)
from desktop_app.gui import layout_kit as kit
from desktop_app.gui.bridge import GuiBridge
from desktop_app.gui.button_policy import calibration_editable, jog_enabled
from desktop_app.gui.calibration_files import CalibrationFileError, backup_calibration, restore_calibration
from desktop_app.gui.square_probe import DECIMALS, SquareProbe
from desktop_app.gui.strings_vi import tr
from desktop_app.utils.settings import Settings

logger = logging.getLogger(__name__)

AXES = ("alpha", "beta", "z")
OFFSET_COLUMNS = ("square", "dx", "dy")
SavePathChooser = Callable[[str], Optional[str]]  # a suggested file name -> a chosen path, or None
OpenPathChooser = Callable[[], Optional[str]]
Confirmer = Callable[[str], bool]  # a string id -> yes or no
Offsets = dict[str, tuple[float, float]]


class MaintenanceTab(QWidget):
    def __init__(
        self,
        bridge: GuiBridge,
        settings: Settings,
        *,
        save_chooser: Optional[SavePathChooser] = None,
        open_chooser: Optional[OpenPathChooser] = None,
        confirmer: Optional[Confirmer] = None,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._bridge = bridge
        self._settings = settings
        self._save_chooser = save_chooser if save_chooser is not None else self._choose_save
        self._open_chooser = open_chooser if open_chooser is not None else self._choose_open
        self._confirm = confirmer if confirmer is not None else self._confirm_dialog

        maintenance = settings.gui.maintenance
        self.joint_step = QComboBox()
        for step in maintenance.jog_steps_deg:
            self.joint_step.addItem(f"{step:g}", step)
        self.z_step = QComboBox()
        for step in maintenance.jog_z_steps_mm:
            self.z_step.addItem(f"{step:g}", step)
        self.jog_buttons: dict[tuple[str, int], QPushButton] = {}
        for axis in AXES:
            for sign, caption in ((-1, tr("sign.minus")), (1, tr("sign.plus"))):
                button = kit.compact(QPushButton(caption), f"{tr(f'maint.axis.{axis}')} {caption}")
                button.clicked.connect(lambda _checked=False, a=axis, s=sign: self.jog(a, s))
                self.jog_buttons[(axis, sign)] = button
        self.reset_map_button = kit.danger(QPushButton(tr("maint.reset_correction_map")))
        self.offset_probe = SquareProbe(bridge, settings)
        self.file_combo = QComboBox()
        self.rank_combo = QComboBox()
        for index in range(settings.geometry.squares_per_side):
            self.file_combo.addItem(chess.FILE_NAMES[index])
            self.rank_combo.addItem(chess.RANK_NAMES[index])
        self.save_offset_button = kit.primary(QPushButton(tr("maint.offset.save")))
        self.clear_offset_button = kit.danger(QPushButton(tr("maint.offset.clear")))
        self.revert_offset_button = QPushButton(tr("maint.offset.revert"))
        self.offset_table = QTableWidget(0, len(OFFSET_COLUMNS))
        self.offset_table.setHorizontalHeaderLabels([tr(f"maint.offset.table_{name}") for name in OFFSET_COLUMNS])
        self.offset_table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.offset_table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.offset_table.verticalHeader().setVisible(False)
        self.offset_table.setAlternatingRowColors(True)
        self.offset_table.setShowGrid(False)
        self.offset_table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.offset_count_label = kit.muted()
        self._offsets: Offsets = {}  # the offsets the owner reported last (what the file holds)
        self.backup_button = QPushButton(tr("maint.backup"))
        self.restore_button = QPushButton(tr("maint.restore"))
        self.check_button = QPushButton(tr("maint.check_connections"))
        self.report_label = QLabel()
        self.message_label = QLabel()
        self.message_label.setWordWrap(True)

        page = kit.two_columns(
            (self._jog_group(), self._files_group(), self._connections_group()),
            (self._offset_group(), self._map_group()),
            footer=self.message_label,
        )  # scrolls when the window is small
        kit.fill(QVBoxLayout(self)).addWidget(page)

        self.reset_map_button.clicked.connect(self.reset_correction_map)
        self.backup_button.clicked.connect(self.backup)
        self.restore_button.clicked.connect(self.restore)
        self.check_button.clicked.connect(lambda: self._bridge.publish(MaintenanceRequest(MAINTENANCE_CHECK_CONNECTIONS)))
        self.file_combo.currentIndexChanged.connect(self._on_square_chosen)
        self.rank_combo.currentIndexChanged.connect(self._on_square_chosen)
        self.save_offset_button.clicked.connect(self.save_offset)
        self.clear_offset_button.clicked.connect(self.clear_offset)
        self.revert_offset_button.clicked.connect(self.revert_offset)
        self.offset_table.cellClicked.connect(self._on_row_clicked)
        bridge.stateChanged.connect(self._on_state_changed)
        bridge.connectionReport.connect(self._on_report)
        bridge.maintenanceDone.connect(self._on_done)
        bridge.correctionMapChanged.connect(self._on_map_changed)
        self._select_square()
        self._show_offsets()
        self._update()

    def _jog_group(self) -> QFrame:
        box, layout = kit.card(tr("maint.jog.title"), tr("maint.jog.help"))
        grid = QGridLayout()
        field = self._settings.gui.tools.field_width_px
        kit.grid_line(grid, 0, kit.field_label(tr("maint.jog.step_deg")), (kit.no_stretch(self.joint_step, field), 2))
        kit.grid_line(grid, 1, kit.field_label(tr("maint.jog.step_mm")), (kit.no_stretch(self.z_step, field), 2))
        for line, axis in enumerate(AXES, start=2):
            kit.grid_line(grid, line, QLabel(tr(f"maint.axis.{axis}")), self.jog_buttons[(axis, -1)], self.jog_buttons[(axis, 1)])
        layout.addLayout(kit.end_grid(grid))
        return box

    def _offset_group(self) -> QFrame:
        box, layout = kit.card(tr("maint.offset.title"), tr("maint.offset.help"))
        chooser = QHBoxLayout()
        for caption, combo in (("maint.offset.file", self.file_combo), ("maint.offset.rank", self.rank_combo)):
            chooser.addWidget(kit.field_label(tr(caption)))
            chooser.addWidget(kit.no_stretch(combo, self._settings.gui.tools.field_width_px))
        chooser.addStretch(1)
        layout.addLayout(chooser)
        layout.addWidget(self.offset_probe)
        layout.addLayout(kit.row(self.save_offset_button, self.revert_offset_button, self.clear_offset_button))
        return box

    def _map_group(self) -> QFrame:
        box, layout = kit.card(tr("maint.map.title"), tr("maint.map.help"))  # under the offset card: the offsets it saved
        layout.addWidget(self.offset_count_label)
        layout.addWidget(self.offset_table)
        layout.addLayout(kit.row(self.reset_map_button))
        return box

    def _files_group(self) -> QFrame:
        box, layout = kit.card(tr("maint.calibration_files"), tr("maint.files.help"))
        layout.addLayout(kit.row(self.backup_button, self.restore_button))
        return box

    def _connections_group(self) -> QFrame:
        box, layout = kit.card(tr("maint.connections"))
        layout.addLayout(kit.row(self.check_button))
        layout.addWidget(self.report_label)
        return box

    # ------------------------------------------------------------------ #

    def jog(self, axis: str, sign: int) -> bool:
        """Publish one jog step (only while the FSM is idle); the owner of the robot may still refuse it."""
        if not jog_enabled(self._bridge.state):
            return False
        step = float((self.z_step if axis == "z" else self.joint_step).currentData())
        self._bridge.publish(JogRequest(axis, sign * step))
        return True

    # ------------------------------------------------------------------ #
    # Offsets
    # ------------------------------------------------------------------ #

    @property
    def square(self) -> str:
        """The square chosen in the two boxes, e.g. ``"e4"``."""
        return f"{self.file_combo.currentText()}{self.rank_combo.currentText()}"

    def choose_square(self, square: str) -> None:
        """Choose ``square`` (a name such as ``"e4"``) as if the operator had picked it in the boxes."""
        index = chess.parse_square(square)
        self.file_combo.setCurrentIndex(chess.square_file(index))
        self.rank_combo.setCurrentIndex(chess.square_rank(index))

    def saved_offset(self, square: str) -> tuple[float, float]:
        return self._offsets.get(square, (0.0, 0.0))

    def save_offset(self) -> bool:
        """Save the draft offset of the chosen square (only while the FSM is idle); the owner may still refuse it."""
        if not jog_enabled(self._bridge.state):
            return False
        dx, dy = self.offset_probe.draft
        self._bridge.publish(SetOffsetsRequest(((self.square, dx, dy),)))
        return True

    def clear_offset(self) -> bool:
        """Remove the saved offset of the chosen square."""
        if not jog_enabled(self._bridge.state):
            return False
        self.offset_probe.set_draft(0.0, 0.0)
        self._bridge.publish(SetOffsetsRequest(((self.square, 0.0, 0.0),)))
        return True

    def revert_offset(self) -> None:
        """Put the draft back to what is saved for the chosen square."""
        self.offset_probe.set_draft(*self.saved_offset(self.square))

    def _select_square(self) -> None:
        self.offset_probe.set_target(self.square, *self.saved_offset(self.square))

    def _on_square_chosen(self, _index: int) -> None:
        self._select_square()
        self._update()

    def _on_row_clicked(self, row: int, _column: int) -> None:
        item = self.offset_table.item(row, 0)
        if item is not None:
            self.choose_square(item.text())

    def _on_map_changed(self, event: CorrectionMapChanged) -> None:
        self._offsets = {square: (dx, dy) for square, dx, dy in event.offsets}
        self._show_offsets()

    def _show_offsets(self) -> None:
        rows = sorted(self._offsets.items())
        self.offset_table.setRowCount(len(rows))
        for row, (square, (dx, dy)) in enumerate(rows):
            for column, text in enumerate((square, f"{dx:+.{DECIMALS}f}", f"{dy:+.{DECIMALS}f}")):
                self.offset_table.setItem(row, column, QTableWidgetItem(text))
        self.offset_count_label.setText(
            tr("maint.offset.count", count=len(rows)) if rows else tr("maint.offset.none")
        )

    def showEvent(self, event) -> None:  # noqa: N802 (Qt name)
        """Ask the owner for the saved offsets whenever the tab is shown, so the table is never stale."""
        super().showEvent(event)
        self._bridge.publish(MaintenanceRequest(MAINTENANCE_SHOW_CORRECTION_MAP))

    def reset_correction_map(self) -> bool:
        if not jog_enabled(self._bridge.state) or not self._confirm("maint.confirm_reset_map"):
            return False
        self._bridge.publish(MaintenanceRequest(MAINTENANCE_RESET_CORRECTION_MAP))
        return True

    def backup(self) -> bool:
        stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
        chosen = self._save_chooser(f"calibration-{stamp}")
        if not chosen:
            return False
        try:
            backup_calibration(self._settings.calibration_path, Path(chosen))
        except (CalibrationFileError, OSError) as exc:
            logger.warning("backup failed: %s", exc)
            self.message_label.setText(tr("maint.backup_failed"))
            return False
        self.message_label.setText(tr("maint.backup_done"))
        return True

    def restore(self) -> bool:
        if not calibration_editable(self._bridge.state):
            return False
        chosen = self._open_chooser()
        if not chosen:
            return False
        try:
            restore_calibration(
                Path(chosen), self._settings.calibration_path, self._settings.vision.calibration.corner_margin_squares
            )
        except (CalibrationFileError, OSError) as exc:
            logger.warning("restore refused: %s", exc)
            self.message_label.setText(tr("maint.restore_failed"))
            return False
        self.message_label.setText(tr("maint.restore_done"))
        return True

    # ------------------------------------------------------------------ #

    def _on_state_changed(self, _event: StateChanged) -> None:
        self._update()

    def _update(self) -> None:
        state = self._bridge.state
        for button in self.jog_buttons.values():
            button.setEnabled(jog_enabled(state))
        self.joint_step.setEnabled(jog_enabled(state))
        self.z_step.setEnabled(jog_enabled(state))
        self.reset_map_button.setEnabled(jog_enabled(state))
        for button in (self.save_offset_button, self.clear_offset_button, self.revert_offset_button):
            button.setEnabled(jog_enabled(state))
        self.restore_button.setEnabled(calibration_editable(state))
        self.check_button.setEnabled(calibration_editable(state))
        self.backup_button.setEnabled(True)

    def _on_report(self, event: ConnectionReport) -> None:
        def word(ok: bool) -> str:
            return tr("maint.link_ok" if ok else "maint.link_failed")

        esp32 = tr("maint.firmware_mismatch") if event.esp32_detail else word(event.esp32)
        self.report_label.setText(
            f"ESP32: {esp32}\n{tr('label.camera')}: {word(event.camera)}\nEngine: {word(event.engine)}"
        )

    def _on_done(self, event: MaintenanceDone) -> None:
        if event.action in (MAINTENANCE_HOVER, MAINTENANCE_SHOW_CORRECTION_MAP):  # the probe says its own; showing the map is silent
            return
        if event.action == MAINTENANCE_SET_OFFSETS:
            self.message_label.setText(tr("maint.offset.saved" if event.ok else "maint.offset.refused"))
            return
        self.message_label.setText(tr("maint.done" if event.ok else "maint.refused"))

    # ------------------------------------------------------------------ #

    def _choose_save(self, suggestion: str) -> Optional[str]:
        path, _ = QFileDialog.getSaveFileName(self, tr("maint.backup"), suggestion, tr("file.json_filter"))
        return path or None

    def _choose_open(self) -> Optional[str]:
        path, _ = QFileDialog.getOpenFileName(self, tr("maint.restore"), "", tr("file.json_filter"))
        return path or None

    def _confirm_dialog(self, string_id: str) -> bool:
        return QMessageBox.question(self, tr("app.title"), tr(string_id)) == QMessageBox.StandardButton.Yes
