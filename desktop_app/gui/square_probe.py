"""The probe: take the gripper over a square and nudge it until it stands over the true centre of that square.

Both ways of filling the CorrectionMap (SPEC 6.5) measure the same thing: where the gripper has to be, relative to the geometric
centre of a square, to stand over the real centre of that square on the real board. The Maintenance tab does it for one square
at a time; the Calibration tab does it for the four corner squares and fits the rest. This widget is the part they share.

It only publishes requests. ``HoverRequest(target, dx, dy)`` asks the owner of the robot to take the gripper (Z up, no piece) over
the geometric centre of ``target`` plus ``(dx, dy)`` mm; the draft offset ``(dx, dy)`` lives here, in the two spin boxes, and is
what the tab saves or records. Nudging changes the draft by one step and moves the gripper to the new point at once, so the
operator sees the effect. X+ is to the right (towards file h) and Y+ away from the robot (towards rank 8), the robot frame of
SPEC 4.1.
"""

from __future__ import annotations

import logging
from typing import Optional

from PySide6.QtCore import QSignalBlocker, Signal
from PySide6.QtWidgets import (
    QComboBox,
    QDoubleSpinBox,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from desktop_app.core.fsm import StateChanged
from desktop_app.core.move_planner import PARK_TARGET
from desktop_app.core.ui_requests import (
    MAINTENANCE_HOVER,
    MAINTENANCE_MEASURE_OFFSET,
    HoverRequest,
    MaintenanceDone,
    MeasureOffsetRequest,
    OffsetMeasured,
)
from desktop_app.gui.bridge import GuiBridge
from desktop_app.gui import layout_kit as kit
from desktop_app.gui.button_policy import jog_enabled
from desktop_app.gui.strings_vi import tr
from desktop_app.utils.settings import Settings

logger = logging.getLogger(__name__)

AXES = ("x", "y")
DECIMALS = 2  # the offsets are shown and stored to a hundredth of a millimetre


class SquareProbe(QWidget):
    """Go to a square, nudge in X and Y, read the draft offset."""

    draftChanged = Signal(float, float)  # the draft offset (dx, dy) in mm, whenever it changes

    def __init__(self, bridge: GuiBridge, settings: Settings, *, stacked: bool = False, parent: Optional[QWidget] = None) -> None:
        """``stacked``: the offset fields go below the arrow pad instead of beside it (a narrow panel such as the Calibration tab's)."""
        super().__init__(parent)
        self._bridge = bridge
        self._limit = float(settings.correction_map.max_offset_mm)
        field = settings.gui.tools.field_width_px
        steps = settings.gui.maintenance.offset_steps_mm
        self._target: Optional[str] = None
        self._awaiting = 0  # hover requests published by this probe that the owner has not answered yet
        self._measuring = 0  # the same for measure requests

        self.step_combo = QComboBox()
        for step in steps:
            self.step_combo.addItem(f"{step:g}", step)
        self.dx_spin = self._spin(min(steps))
        self.dy_spin = self._spin(min(steps))
        self.goto_button = kit.primary(QPushButton(tr("probe.goto")))
        self.park_button = QPushButton(tr("probe.park"))
        self.measure_button = QPushButton(tr("probe.measure"))  # read where the arm stands now (it was jogged there by hand)
        self.nudge_buttons: dict[tuple[str, int], QPushButton] = {}
        for axis in AXES:
            for sign, caption in ((-1, "-"), (1, "+")):
                button = kit.compact(QPushButton(tr(f"probe.nudge.{axis}{caption}")), tr(f"probe.nudge_tip.{axis}{caption}"))
                button.clicked.connect(lambda _checked=False, a=axis, s=sign: self.nudge(a, s))
                self.nudge_buttons[(axis, sign)] = button
        help_label = kit.muted(tr("probe.axes_help"))
        self.message_label = QLabel()
        self.message_label.setWordWrap(True)

        # Arrow pad: Y+ (away from the robot, towards rank 8) on top, X- / X+ left and right, Y- below, as seen from the robot.
        pad = QGridLayout()
        pad.addWidget(self.nudge_buttons[("y", 1)], 0, 1)
        pad.addWidget(self.nudge_buttons[("x", -1)], 1, 0)
        pad.addWidget(self.nudge_buttons[("x", 1)], 1, 2)
        pad.addWidget(self.nudge_buttons[("y", -1)], 2, 1)
        fields = QGridLayout()
        for line, (caption, widget) in enumerate(
            (("probe.dx", self.dx_spin), ("probe.dy", self.dy_spin), ("probe.step", self.step_combo))
        ):
            fields.addWidget(kit.field_label(tr(caption)), line, 0)
            fields.addWidget(kit.no_stretch(widget, field), line, 1)
        nudge = QVBoxLayout() if stacked else QHBoxLayout()
        pad_row = QHBoxLayout()
        pad_row.addLayout(pad)
        pad_row.addStretch(1)
        nudge.addLayout(pad_row)
        if not stacked:
            nudge.addSpacing(self.goto_button.sizeHint().height())
        fields_row = QHBoxLayout()
        fields_row.addLayout(fields)
        fields_row.addStretch(1)
        nudge.addLayout(fields_row)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addLayout(kit.row(self.goto_button, self.park_button, self.measure_button))
        layout.addLayout(nudge)
        layout.addWidget(help_label)
        layout.addWidget(self.message_label)

        self.goto_button.clicked.connect(self.hover)
        self.park_button.clicked.connect(self.park)
        self.measure_button.clicked.connect(self.measure)
        self.dx_spin.valueChanged.connect(self._on_spin)
        self.dy_spin.valueChanged.connect(self._on_spin)
        bridge.stateChanged.connect(self._on_state_changed)
        bridge.maintenanceDone.connect(self._on_done)
        bridge.offsetMeasured.connect(self._on_measured)
        self._update()

    def _spin(self, smallest_step: float) -> QDoubleSpinBox:
        spin = QDoubleSpinBox()
        spin.setDecimals(DECIMALS)
        spin.setRange(-self._limit, self._limit)
        spin.setSingleStep(smallest_step)
        spin.setSuffix(" mm")
        return spin

    # ------------------------------------------------------------------ #

    @property
    def target(self) -> Optional[str]:
        return self._target

    @property
    def draft(self) -> tuple[float, float]:
        return self.dx_spin.value(), self.dy_spin.value()

    def set_target(self, target: Optional[str], dx: float = 0.0, dy: float = 0.0) -> None:
        """Aim the probe at ``target`` (a square name, or ``None``) with this draft offset. Nothing moves until the operator asks."""
        self._target = target
        self.set_draft(dx, dy)
        self.message_label.setText("")
        self._update()

    def set_draft(self, dx: float, dy: float) -> None:
        for spin, value in ((self.dx_spin, dx), (self.dy_spin, dy)):
            with QSignalBlocker(spin):
                spin.setValue(value)
        self.draftChanged.emit(*self.draft)

    # ------------------------------------------------------------------ #
    # Requests
    # ------------------------------------------------------------------ #

    def hover(self) -> bool:
        """Take the gripper over the target at the draft offset (only while the FSM is idle; the owner may still refuse)."""
        if self._target is None or not jog_enabled(self._bridge.state):
            return False
        dx, dy = self.draft
        self._awaiting += 1
        self.message_label.setText("")
        self._bridge.publish(HoverRequest(self._target, dx, dy))
        return True

    def park(self) -> bool:
        """Take the gripper to the park position."""
        if not jog_enabled(self._bridge.state):
            return False
        self._awaiting += 1
        self.message_label.setText("")
        self._bridge.publish(HoverRequest(PARK_TARGET))
        return True

    def measure(self) -> bool:
        """Ask where the gripper stands now: the answer fills the draft with the offset that makes the target aim there.

        Nothing moves and nothing is saved. Use it after the arm was taken to the true centre of the square some other way (the
        joint jog of the Maintenance tab, for instance).
        """
        if self._target is None or not jog_enabled(self._bridge.state):
            return False
        self._measuring += 1
        self.message_label.setText("")
        self._bridge.publish(MeasureOffsetRequest(self._target))
        return True

    def nudge(self, axis: str, sign: int) -> bool:
        """Change the draft by one step along ``axis`` (+1 or -1) and move the gripper there.

        A step that would take the draft beyond the bound of the CorrectionMap (``correction_map.max_offset_mm``) is refused: the
        map would refuse the offset, so the probe never goes there.
        """
        if self._target is None or not jog_enabled(self._bridge.state):
            return False
        spin = self.dx_spin if axis == "x" else self.dy_spin
        value = round(spin.value() + sign * float(self.step_combo.currentData()), DECIMALS)
        if abs(value) > self._limit:
            self.message_label.setText(tr("probe.limit", limit=f"{self._limit:g}"))
            return False
        spin.setValue(value)  # also emits draftChanged through _on_spin
        return self.hover()

    # ------------------------------------------------------------------ #

    def _on_spin(self, _value: float) -> None:
        self.draftChanged.emit(*self.draft)

    def _on_measured(self, event: OffsetMeasured) -> None:
        if self._measuring == 0:
            return
        self._measuring -= 1
        if event.square != self._target:  # the operator chose another square meanwhile: this answer is for the old one
            return
        values = {"square": event.square, "x": f"{event.x:.2f}", "y": f"{event.y:.2f}", "dx": f"{event.dx:+.2f}", "dy": f"{event.dy:+.2f}"}
        if event.within_limit:
            self.set_draft(round(event.dx, DECIMALS), round(event.dy, DECIMALS))
            self.message_label.setText(tr("probe.measured", **values))
        else:
            self.message_label.setText(tr("probe.measured_over", limit=f"{self._limit:g}", **values))

    def _on_done(self, event: MaintenanceDone) -> None:
        if event.action == MAINTENANCE_MEASURE_OFFSET and self._measuring > 0:
            self._measuring -= 1
            logger.info("measure refused: %s", event.detail)
            self.message_label.setText(tr("probe.measure_refused"))
            return
        if event.action != MAINTENANCE_HOVER or self._awaiting == 0:
            return
        self._awaiting -= 1
        if not event.ok:
            logger.info("hover refused: %s", event.detail)
            self.message_label.setText(tr("probe.hover_refused"))

    def _on_state_changed(self, _event: StateChanged) -> None:
        self._update()

    def _update(self) -> None:
        enabled = jog_enabled(self._bridge.state)
        aimed = enabled and self._target is not None
        for widget in (self.goto_button, self.measure_button, self.step_combo, *self.nudge_buttons.values()):
            widget.setEnabled(aimed)
        for widget in (self.dx_spin, self.dy_spin):
            widget.setEnabled(self._target is not None)
        self.park_button.setEnabled(enabled)
