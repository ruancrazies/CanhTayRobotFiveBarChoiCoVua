"""The Manual tab: drive the parts of the arm one by one, by hand (SPEC 11.1): the two steppers (alpha, beta), the Z DC motor and
the gripper servo, plus the stepper drivers' ENABLE / DISABLE and a read-out of ``POS``.

Like every tab it only publishes requests (``ManualRequest``); the owner of the robot acts on them and answers with
``ManualDone`` and ``ManualPosition``. Every control is enabled only while the FSM is idle (``jog_enabled``), and the owner
refuses the same requests in any other state, so a call made directly on this widget is refused too.

What each control does (all of it is checked again, in order, by the Robot Commander and then by the firmware):

* steppers: ``-`` / ``+`` turn one joint by the chosen step from where it is, independently of homing and of the sensors: before
  homing they send a ``JOG`` (drivers enabled, Z at the top, the step capped by ``motion.jog_max_step_deg``, no soft limit, since
  the real angle is unknown); once homed, a checked MOVE inside ``motion.joint_limits``. "Go to" turns a joint to the angle in the
  box and needs the homed arm. Both run at ``commander.jog_speed_deg_s``;
* Z motor (DC, two limit switches, no position): Up and Down run the whole travel, Stop brakes where Z is;
* servo: the angle in the box, within ``electrical.servo.angle_min_deg`` .. ``angle_max_deg``; "Open" is ``grasp.open_deg``;
* drivers: Enable (RESET first when one is owed) and Disable. Disable also drops the homing: the arm must be homed again;
* Home: the same homing as the Calibration tab's "Homing again" (``MaintenanceRequest(MAINTENANCE_REHOME)``: RESET when owed,
  ENABLE, HOME, then Z must read TOP). "Go to" is refused until it has succeeded; the ``-`` / ``+`` steps are not.

A refusal is shown with its reason (``ManualDone.detail``, ``MaintenanceDone.detail``) and, for the common ones, a hint in
Vietnamese of what to do (``refusal_hint``): no serial port, other firmware on the board, not homed, Z not up, a target outside
the joint limits, a sensor fault.

Layout: two columns of cards. Left: the drivers, the two steppers, the servo. Right: the Z motor and the position read-out.
"""

from __future__ import annotations

import logging
from typing import Callable, Optional

from html import escape

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QComboBox,
    QDoubleSpinBox,
    QFrame,
    QGridLayout,
    QLabel,
    QMessageBox,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from desktop_app.core.fsm import StateChanged
from desktop_app.core.ui_requests import (
    MANUAL_DISABLE,
    MANUAL_ENABLE,
    MANUAL_JOINT_GOTO,
    MANUAL_JOINT_STEP,
    MANUAL_READ_POSITION,
    MANUAL_SERVO,
    MANUAL_Z_DOWN,
    MANUAL_Z_STOP,
    MANUAL_Z_UP,
    MAINTENANCE_REHOME,
    MaintenanceDone,
    MaintenanceRequest,
    ManualDone,
    ManualPosition,
    ManualRequest,
)
from desktop_app.gui import layout_kit as kit
from desktop_app.gui.bridge import GuiBridge
from desktop_app.gui.button_policy import jog_enabled
from desktop_app.gui.strings_vi import tr
from desktop_app.utils import theme
from desktop_app.utils.settings import Settings

logger = logging.getLogger(__name__)

JOINTS = ("alpha", "beta")
DECIMALS = 2  # angles are shown and typed to a hundredth of a degree (the joint resolution is 0.1125 degrees)
Confirmer = Callable[[str], bool]  # a string id -> yes or no


class ManualTab(QWidget):
    def __init__(
        self,
        bridge: GuiBridge,
        settings: Settings,
        *,
        confirmer: Optional[Confirmer] = None,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._bridge = bridge
        self._confirm = confirmer if confirmer is not None else self._confirm_dialog
        self._field_px = settings.gui.tools.field_width_px
        self._homing = False  # a Home of this tab waits for its MaintenanceDone
        servo = settings.electrical.servo
        limits = settings.motion.joint_limits

        self.step_combo = QComboBox()  # one step size for the joints and the servo, in degrees
        for step in settings.gui.maintenance.jog_steps_deg:
            self.step_combo.addItem(f"{step:g}", step)

        self.enable_button = QPushButton(tr("manual.drivers.enable"))
        self.home_button = kit.primary(QPushButton(tr("manual.home")))
        self.home_button.setToolTip(tr("manual.home_tip"))
        self.disable_button = kit.danger(QPushButton(tr("manual.drivers.disable")))

        self.jog_buttons: dict[tuple[str, int], QPushButton] = {}
        self.goto_spins: dict[str, QDoubleSpinBox] = {}
        self.goto_buttons: dict[str, QPushButton] = {}
        ranges = {
            "alpha": (limits.alpha_min_deg, limits.alpha_max_deg),
            "beta": (limits.beta_min_deg, limits.beta_max_deg),
        }
        self._goto_available = limits.configured  # without the limits the Commander refuses every joint move anyway
        for joint in JOINTS:
            for sign, caption in ((-1, tr("sign.minus")), (1, tr("sign.plus"))):
                button = kit.compact(QPushButton(caption), f"{tr(f'manual.joint.{joint}')} {caption}")
                button.clicked.connect(lambda _checked=False, j=joint, s=sign: self.jog(j, s))
                self.jog_buttons[(joint, sign)] = button
            low, high = ranges[joint]
            spin = QDoubleSpinBox()
            spin.setDecimals(DECIMALS)
            if low is not None and high is not None:
                spin.setRange(low, high)
                spin.setValue(low)
            spin.setSuffix(tr("manual.degrees"))
            self.goto_spins[joint] = spin
            goto = QPushButton(tr("manual.joint.goto"))
            goto.clicked.connect(lambda _checked=False, j=joint: self.goto(j))
            self.goto_buttons[joint] = goto

        self.z_up_button = QPushButton(tr("manual.z.up"))
        self.z_down_button = QPushButton(tr("manual.z.down"))
        self.z_stop_button = kit.danger(QPushButton(tr("manual.z.stop")))

        self.servo_spin = QDoubleSpinBox()
        self.servo_spin.setDecimals(DECIMALS)
        self.servo_spin.setRange(servo.angle_min_deg, servo.angle_max_deg)
        self.servo_spin.setSuffix(tr("manual.degrees"))
        self.servo_spin.setValue(float(settings.grasp.open_deg))
        self._open_deg = float(settings.grasp.open_deg)
        self.servo_send_button = kit.primary(QPushButton(tr("manual.servo.send")))
        self.servo_open_button = QPushButton(tr("manual.servo.open"))
        self.servo_minus_button = kit.compact(QPushButton(tr("sign.minus")), f"{tr('manual.servo.title')} {tr('sign.minus')}")
        self.servo_plus_button = kit.compact(QPushButton(tr("sign.plus")), f"{tr('manual.servo.title')} {tr('sign.plus')}")

        self.read_button = kit.primary(QPushButton(tr("manual.read_position")))
        self.position_label = QLabel(tr("manual.position_unknown"))
        self.position_label.setWordWrap(True)
        self.message_label = QLabel()
        self.message_label.setWordWrap(True)
        self.reason_label = kit.muted()  # why the last request was refused, and what to do about it
        self.reason_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        feedback = QWidget()
        feedback_layout = QVBoxLayout(feedback)
        feedback_layout.setContentsMargins(0, 0, 0, 0)
        feedback_layout.addWidget(self.message_label)
        feedback_layout.addWidget(self.reason_label)

        page = kit.two_columns(
            (self._drivers_group(), self._joints_group(), self._servo_group()),
            (self._z_group(), self._position_group()),
            footer=feedback,
        )  # scrolls when the window is small
        kit.fill(QVBoxLayout(self)).addWidget(page)

        self.enable_button.clicked.connect(self.enable_drivers)
        self.disable_button.clicked.connect(self.disable_drivers)
        self.home_button.clicked.connect(self.home)
        self.z_up_button.clicked.connect(self.z_up)
        self.z_down_button.clicked.connect(self.z_down)
        self.z_stop_button.clicked.connect(self.z_stop)
        self.servo_send_button.clicked.connect(lambda: self.send_servo())
        self.servo_open_button.clicked.connect(self.open_gripper)
        self.servo_minus_button.clicked.connect(lambda: self.servo_step(-1))
        self.servo_plus_button.clicked.connect(lambda: self.servo_step(1))
        self.read_button.clicked.connect(self.read_position)
        bridge.stateChanged.connect(self._on_state_changed)
        bridge.manualDone.connect(self._on_done)
        bridge.maintenanceDone.connect(self._on_maintenance_done)
        bridge.manualPosition.connect(self._on_position)
        self._update()

    # ------------------------------------------------------------------ #
    # Layout
    # ------------------------------------------------------------------ #

    def _drivers_group(self) -> QFrame:
        box, layout = kit.card(tr("manual.drivers.title"), tr("manual.drivers.help"))
        layout.addLayout(kit.row(self.enable_button, self.home_button, self.disable_button))
        return box

    def _joints_group(self) -> QFrame:
        box, layout = kit.card(tr("manual.joint.title"), tr("manual.joint.help"))
        grid = QGridLayout()
        kit.grid_line(grid, 0, kit.field_label(tr("manual.step_deg")), (kit.no_stretch(self.step_combo, self._field_px), 2))
        kit.grid_line(grid, 1, None, (kit.field_label(tr("manual.joint.nudge")), 2), (kit.field_label(tr("manual.joint.target")), 2))
        for line, joint in enumerate(JOINTS, start=2):
            kit.grid_line(
                grid, line, QLabel(tr(f"manual.joint.{joint}")), self.jog_buttons[(joint, -1)], self.jog_buttons[(joint, 1)],
                kit.no_stretch(self.goto_spins[joint], self._field_px), self.goto_buttons[joint],
            )
        layout.addLayout(kit.end_grid(grid))
        return box

    def _z_group(self) -> QFrame:
        box, layout = kit.card(tr("manual.z.title"), tr("manual.z.help"))
        layout.addLayout(kit.row(self.z_up_button, self.z_down_button, self.z_stop_button))
        return box

    def _servo_group(self) -> QFrame:
        box, layout = kit.card(tr("manual.servo.title"), tr("manual.servo.help"))
        grid = QGridLayout()
        kit.grid_line(
            grid, 0, kit.field_label(tr("manual.servo.angle")), kit.no_stretch(self.servo_spin, self._field_px),
            self.servo_send_button, self.servo_open_button,
        )
        nudge = kit.row(self.servo_minus_button, self.servo_plus_button)
        kit.grid_line(grid, 1, kit.field_label(tr("manual.servo.nudge")), (nudge, grid.columnCount() - 1))
        layout.addLayout(kit.end_grid(grid))
        return box

    def _position_group(self) -> QFrame:
        box, layout = kit.card(tr("manual.position_title"))
        readout = QFrame()
        readout.setObjectName(theme.READOUT_OBJECT_NAME)
        inner = QVBoxLayout(readout)
        inner.addWidget(self.position_label)
        layout.addWidget(readout)
        layout.addLayout(kit.row(self.read_button))
        return box

    # ------------------------------------------------------------------ #
    # Actions. Each returns False, and publishes nothing, unless the FSM is idle.
    # ------------------------------------------------------------------ #

    def _publish(self, action: str, axis: str = "", value: float = 0.0) -> bool:
        if not jog_enabled(self._bridge.state):
            return False
        self._bridge.publish(ManualRequest(action, axis, float(value)))
        return True

    @property
    def step(self) -> float:
        return float(self.step_combo.currentData())

    def jog(self, joint: str, sign: int) -> bool:
        """Turn ``joint`` by one step, forwards (``sign`` 1) or backwards (-1)."""
        return self._publish(MANUAL_JOINT_STEP, joint, sign * self.step)

    def goto(self, joint: str) -> bool:
        """Turn ``joint`` to the angle in its box."""
        if not self._goto_available:
            return False
        return self._publish(MANUAL_JOINT_GOTO, joint, self.goto_spins[joint].value())

    def z_up(self) -> bool:
        return self._publish(MANUAL_Z_UP)

    def z_down(self) -> bool:
        return self._publish(MANUAL_Z_DOWN)

    def z_stop(self) -> bool:
        return self._publish(MANUAL_Z_STOP)

    def send_servo(self, angle: Optional[float] = None) -> bool:
        """Send the servo to ``angle``, or to the angle in the box."""
        if angle is not None:
            self.servo_spin.setValue(angle)  # the box clamps it to the servo range
        return self._publish(MANUAL_SERVO, value=self.servo_spin.value())

    def open_gripper(self) -> bool:
        return self.send_servo(self._open_deg)

    def servo_step(self, sign: int) -> bool:
        """Move the servo by one step from the angle in the box (the box clamps the result to the servo range)."""
        return self.send_servo(self.servo_spin.value() + sign * self.step)

    def enable_drivers(self) -> bool:
        return self._publish(MANUAL_ENABLE)

    def disable_drivers(self) -> bool:
        """Disable the drivers, after asking: the arm loses its homing and has to be homed again."""
        if not jog_enabled(self._bridge.state) or not self._confirm("manual.confirm_disable"):
            return False
        return self._publish(MANUAL_DISABLE)

    def read_position(self) -> bool:
        return self._publish(MANUAL_READ_POSITION)

    def home(self) -> bool:
        """Home the arm (RESET when owed, ENABLE, HOME): what the joints need before they can be turned from this tab."""
        if not jog_enabled(self._bridge.state):
            return False
        self._homing = True
        self.message_label.setText(tr("manual.homing"))
        self.reason_label.setText("")
        self._bridge.publish(MaintenanceRequest(MAINTENANCE_REHOME))
        return True

    # ------------------------------------------------------------------ #
    # What the owner says
    # ------------------------------------------------------------------ #

    def _on_state_changed(self, _event: StateChanged) -> None:
        self._update()

    def _update(self) -> None:
        enabled = jog_enabled(self._bridge.state)
        widgets: list[QWidget] = [
            self.step_combo,
            self.enable_button,
            self.home_button,
            self.disable_button,
            self.z_up_button,
            self.z_down_button,
            self.z_stop_button,
            self.servo_spin,
            self.servo_send_button,
            self.servo_open_button,
            self.servo_minus_button,
            self.servo_plus_button,
            self.read_button,
            *self.jog_buttons.values(),
        ]
        for widget in widgets:
            widget.setEnabled(enabled)
        for joint in JOINTS:
            self.goto_spins[joint].setEnabled(enabled and self._goto_available)
            self.goto_buttons[joint].setEnabled(enabled and self._goto_available)

    def _on_done(self, event: ManualDone) -> None:
        if event.action == MANUAL_READ_POSITION and event.ok:
            return  # the position says it
        self.message_label.setText(tr("manual.done" if event.ok else "manual.refused"))
        self.reason_label.setText("" if event.ok else refusal_text(event.detail))

    def _on_maintenance_done(self, event: MaintenanceDone) -> None:
        if event.action != MAINTENANCE_REHOME or not self._homing:
            return  # the Calibration tab's homing, or another maintenance action, speaks on its own tab
        self._homing = False
        self.message_label.setText(tr("manual.home_done" if event.ok else "manual.home_refused"))
        self.reason_label.setText("" if event.ok else refusal_text(event.detail))
        if event.ok:
            self.read_position()  # show the angles the sensors gave the arm

    def _on_position(self, event: ManualPosition) -> None:
        self.position_label.setText(position_table(event))
        for joint, angle in (("alpha", event.a), ("beta", event.b)):  # the boxes follow the arm, except one being typed in
            spin = self.goto_spins[joint]
            if not spin.hasFocus():
                spin.setValue(angle)

    def _confirm_dialog(self, string_id: str) -> bool:
        return QMessageBox.question(self, tr("app.title"), tr(string_id)) == QMessageBox.StandardButton.Yes


def position_table(event: ManualPosition) -> str:
    """The read-out as a small table: the commanded and the measured angle of each joint, then Z and the homing."""
    degrees = tr("manual.degrees")

    def cell(text: str, header: bool = False) -> str:
        tag = "th" if header else "td"
        return f'<{tag} style="padding: 2px 14px 2px 0; text-align: left">{escape(text)}</{tag}>'

    head = "".join(cell(tr(key), header=True) for key in ("manual.pos.joint", "manual.pos.commanded", "manual.pos.measured"))
    rows = [
        cell(tr(f"manual.joint.{joint}")) + cell(f"{commanded:.{DECIMALS}f}{degrees}") + cell(f"{measured:.{DECIMALS}f}{degrees}")
        for joint, commanded, measured in (("alpha", event.a, event.sa), ("beta", event.b, event.sb))
    ]
    rows.append(cell(tr("manual.pos.z")) + cell(tr(f"manual.z_state.{event.z}")) + cell(""))
    rows.append(cell(tr("manual.pos.homed")) + cell(tr("manual.homed_yes" if event.homed else "manual.homed_no")) + cell(""))
    return "<table>" + f"<tr>{head}</tr>" + "".join(f"<tr>{line}</tr>" for line in rows) + "</table>"


# The common refusals, recognised by a piece of the English reason the owner or the Robot Commander gives, and the string that
# says in Vietnamese what to do. The first match wins; a reason that matches none is shown as it is.
REFUSAL_HINTS: tuple[tuple[str, str], ...] = (
    ("serial.port", "manual.hint.no_port"),
    ("does not match the configuration", "manual.hint.firmware"),
    ("INFO failed", "manual.hint.firmware"),
    ("not reachable", "manual.hint.no_link"),
    ("serial link is", "manual.hint.no_link"),
    ("homing is required", "manual.hint.not_homed"),
    ("jog_max_step_deg", "manual.hint.jog_cap"),
    ("not at the top", "manual.hint.z_not_up"),
    ("joint_limits", "manual.hint.limits"),
    ("the target needs", "manual.hint.limits"),
    ("AS5600 reads", "manual.hint.sensor_mismatch"),
    ("SENSOR_FAULT", "manual.hint.sensor_fault"),
    ("Z_TIMEOUT", "manual.hint.z_timeout"),
    ("LIMIT_Z", "manual.hint.limit_z"),
    ("only while the FSM is idle", "manual.hint.not_idle"),
)


def refusal_hint(detail: str) -> str:
    """The Vietnamese advice for a refusal reason, or ``""`` when it is not one of the common ones."""
    for needle, string_id in REFUSAL_HINTS:
        if needle in detail:
            return tr(string_id)
    return ""


def refusal_text(detail: str) -> str:
    """What the tab shows under a refusal: the advice when there is one, then the reason as the program gave it."""
    lines = [hint for hint in (refusal_hint(detail),) if hint]
    if detail:
        lines.append(tr("manual.reason", detail=detail))
    return "\n".join(lines)
