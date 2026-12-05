"""Board-to-robot mapping in the Calibration tab (SPEC 8.1, 6.5): four reference squares in, an offset for every square out.

The operator takes the gripper over the true centre of the four corner squares (a1, h1, h8, a8), one after the other, with the
``SquareProbe``: "go to the square, nudge X / Y until the gripper stands over the centre". The wizard keeps, for each corner, how far
the gripper had to move from the geometric centre. With all four, ``kinematics.board_mapping`` fits one affine map through them and
turns it into an offset for each of the 64 squares; those fill the CorrectionMap in one go (``SetOffsetsRequest(replace=True)``) and
the Maintenance tab then refines single squares.

The points are measured from the geometric centres, not from the offsets already saved, because the whole map is replaced.
Nothing here touches the robot except through the probe's ``HoverRequest``s, and a result that needs an offset beyond
``correction_map.max_offset_mm`` is not offered: that board is off by more than the correction map is for.
"""

from __future__ import annotations

import logging
from typing import Callable, Optional

from PySide6.QtWidgets import QHBoxLayout, QLabel, QMessageBox, QPushButton, QVBoxLayout, QWidget

from desktop_app.core.fsm import StateChanged
from desktop_app.core.ui_requests import MAINTENANCE_SET_OFFSETS, MaintenanceDone, SetOffsetsRequest
from desktop_app.gui.bridge import GuiBridge
from desktop_app.gui.button_policy import jog_enabled
from desktop_app.gui.square_probe import DECIMALS, SquareProbe
from desktop_app.gui.strings_vi import tr
from desktop_app.kinematics.board_mapping import BoardMappingError, fit_board_mapping
from desktop_app.kinematics.dimension import BoardGeometry
from desktop_app.utils.settings import Settings
from desktop_app.vision.calibration import CORNER_ORDER

logger = logging.getLogger(__name__)

Confirmer = Callable[[str], bool]
Offsets = tuple[tuple[str, float, float], ...]


class MappingPanel(QWidget):
    def __init__(
        self, bridge: GuiBridge, settings: Settings, *, confirmer: Optional[Confirmer] = None, parent: Optional[QWidget] = None
    ) -> None:
        super().__init__(parent)
        self._bridge = bridge
        self._limit = float(settings.correction_map.max_offset_mm)
        self._centres = BoardGeometry.from_config(settings).all_square_centers()
        self._confirm = confirmer if confirmer is not None else self._confirm_dialog
        self._recorded: dict[str, tuple[float, float]] = {}  # reference square -> its draft offset when it was recorded
        self._proposal: Optional[Offsets] = None  # the offsets of every square the four references give, when they are usable
        self._applying = False

        self.probe = SquareProbe(bridge, settings, stacked=True)  # the Calibration tab's side panel is narrow
        self.step_label = QLabel()
        self.record_button = QPushButton(tr("calib.mapping.record"))
        self.reset_button = QPushButton(tr("calib.mapping.reset"))
        self.apply_button = QPushButton(tr("calib.mapping.apply"))
        self.result_label = QLabel()
        self.result_label.setWordWrap(True)
        self.message_label = QLabel()
        self.message_label.setWordWrap(True)
        help_label = QLabel(tr("calib.mapping.help"))
        help_label.setWordWrap(True)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(help_label)
        layout.addWidget(self.step_label)
        layout.addWidget(self.probe)
        row = QHBoxLayout()
        row.addWidget(self.record_button)
        row.addWidget(self.reset_button)
        layout.addLayout(row)
        layout.addWidget(self.result_label)
        layout.addWidget(self.apply_button)
        layout.addWidget(self.message_label)

        self.record_button.clicked.connect(self.record)
        self.reset_button.clicked.connect(self.reset)
        self.apply_button.clicked.connect(self.apply)
        bridge.stateChanged.connect(self._on_state_changed)
        bridge.maintenanceDone.connect(self._on_done)
        self.reset()

    # ------------------------------------------------------------------ #

    @property
    def current_square(self) -> Optional[str]:
        """The reference square being measured, or ``None`` when all of them are recorded."""
        return CORNER_ORDER[len(self._recorded)] if len(self._recorded) < len(CORNER_ORDER) else None

    @property
    def proposal(self) -> Optional[Offsets]:
        return self._proposal

    def record(self) -> bool:
        """Keep the probe's draft as the measurement of the current reference square and go on to the next one."""
        square = self.current_square
        if square is None or not jog_enabled(self._bridge.state):
            return False
        self._recorded[square] = self.probe.draft
        self.message_label.setText("")
        if self.current_square is None:
            self.probe.set_target(None)
            self._propose()
        else:
            self.probe.set_target(self.current_square)
        self._update()
        return True

    def reset(self) -> None:
        """Forget the measurements and start again at the first reference square."""
        self._recorded.clear()
        self._proposal = None
        self.result_label.setText("")
        self.message_label.setText("")
        self.probe.set_target(self.current_square)
        self._update()

    def apply(self) -> bool:
        """Replace the whole CorrectionMap with the offsets the four references give (after a confirmation)."""
        if self._proposal is None or not jog_enabled(self._bridge.state):
            return False
        if not self._confirm("calib.mapping.confirm_apply"):
            return False
        self._applying = True
        self._bridge.publish(SetOffsetsRequest(self._proposal, replace=True))
        return True

    # ------------------------------------------------------------------ #

    def _propose(self) -> None:
        """Fit the affine map through the recorded squares and turn it into an offset per square, if they are within the bound."""
        measured = {
            square: (self._centres[square][0] + dx, self._centres[square][1] + dy) for square, (dx, dy) in self._recorded.items()
        }
        try:
            mapping = fit_board_mapping(self._centres, measured)
        except BoardMappingError as exc:
            logger.warning("the reference squares give no map: %s", exc)
            self.message_label.setText(tr("calib.mapping.degenerate"))
            self._recorded.clear()
            self.probe.set_target(self.current_square)
            return
        offsets = {
            square: (round(dx, DECIMALS), round(dy, DECIMALS)) for square, (dx, dy) in mapping.offsets(self._centres).items()
        }
        largest = max(max(abs(dx), abs(dy)) for dx, dy in offsets.values())
        fields = {"rms": f"{mapping.rms_mm:.{DECIMALS}f}", "largest": f"{largest:.{DECIMALS}f}"}
        if largest > self._limit:
            self.result_label.setText(tr("calib.mapping.too_far", limit=f"{self._limit:g}", largest=fields["largest"]))
            return
        self.result_label.setText(tr("calib.mapping.result", **fields))
        self._proposal = tuple((square, dx, dy) for square, (dx, dy) in sorted(offsets.items()))

    def _on_done(self, event: MaintenanceDone) -> None:
        if event.action != MAINTENANCE_SET_OFFSETS or not self._applying:
            return
        self._applying = False
        if event.ok:
            count = len(self._proposal or ())
            self.message_label.setText(tr("calib.mapping.applied", count=count))
        else:
            self.message_label.setText(tr("calib.mapping.refused"))

    def _on_state_changed(self, _event: StateChanged) -> None:
        self._update()

    def _update(self) -> None:
        enabled = jog_enabled(self._bridge.state)
        square = self.current_square
        if square is not None:
            self.step_label.setText(tr("calib.mapping.step", done=len(self._recorded) + 1, total=len(CORNER_ORDER), square=square))
        else:
            self.step_label.setText(tr("calib.mapping.done", total=len(CORNER_ORDER)))
        self.record_button.setEnabled(enabled and square is not None)
        self.reset_button.setEnabled(bool(self._recorded))
        self.apply_button.setEnabled(enabled and self._proposal is not None)

    def _confirm_dialog(self, string_id: str) -> bool:
        return QMessageBox.question(self, tr("app.title"), tr(string_id)) == QMessageBox.StandardButton.Yes
