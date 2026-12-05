"""The "Điều khiển thủ công" tab: move the five-bar arm where you want it.

* "Đi tới điểm": type X and Y (mm, robot frame) and press Đi tới, or click on the drawing (the gripper goes straight there);
* "Đi tới ô cờ": any square a1..h8, the rest point, the bin of captured pieces;
* "Nhích từng bước": X− / X+ / Y− / Y+ by the chosen step;
* "Theo góc khớp": type α and β, or turn one joint by a step (both joints turn together, the gripper path is then a curve);
* Z up / down and gripper open / close; Dừng stops where the arm is (the Emergency Stop in the header does too);
* "Động cơ bước thật": with the bench-test firmware (thuphancung) connected, the buttons of hw_tester_gui.py for each motor
  (± N steps, turn − / + until Dừng, driver on / off), the sync of the drawing with the real arm, and the switch that sends the
  α/β and X/Y motions above to the real motors too.

Every motion is checked whole before it starts (``fivebar_app.manual_control``): a point out of reach, too close to a singularity,
outside the soft joint limits, a path that crosses such a region, or travelling with Z down is refused with the reason, and the
arm does not move. The controls work only while the program is off, like jogging in the desktop application.
"""

from __future__ import annotations

import logging
from typing import Callable, Optional

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFormLayout,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)

from desktop_app.core.fsm import StateChanged
from desktop_app.gui.button_policy import jog_enabled
from desktop_app.kinematics.five_bar import KinematicsError
from desktop_app.utils import theme
from desktop_app.utils.settings import Settings
from fivebar_app.arm_events import ArmPose, Esp32Status, ManualStatus, StepperMessage, StepperStat
from fivebar_app.encoder_rest import EncoderRest
from fivebar_app.esp32_monitor import Esp32State
from fivebar_app.gui.arm_view import ArmView
from fivebar_app.gui.bridge import FiveBarBridge
from fivebar_app.gui.strings import tr
from fivebar_app.manual_control import (
    MAX_JOINT_SPEED_DEG_S,
    MAX_SPEED_MM_S,
    MIN_SPEED,
    ArmModel,
    ManualArm,
    ManualMoveError,
)

logger = logging.getLogger(__name__)

XY_STEPS_MM = (0.5, 1.0, 2.0, 5.0, 10.0, 20.0, 50.0)
JOINT_STEPS_DEG = (0.1125, 0.5, 1.0, 2.0, 5.0, 10.0, 15.0)
DEFAULT_XY_STEP_INDEX = 4
DEFAULT_JOINT_STEP_INDEX = 3
DEFAULT_MOTOR_STEPS = 400
DEFAULT_MOTOR_SPEED_SPS = 800
MAX_MOTOR_SPEED_SPS = 8000
JOINT_OF_MOTOR = {1: "α", 2: "β"}


def _spin(minimum: float, maximum: float, decimals: int, step: float) -> QDoubleSpinBox:
    spin = QDoubleSpinBox()
    spin.setRange(minimum, maximum)
    spin.setDecimals(decimals)
    spin.setSingleStep(step)
    spin.setKeyboardTracking(False)
    return spin


class ManualTab(QWidget):
    def __init__(
        self,
        bridge: FiveBarBridge,
        settings: Settings,
        arm: ManualArm,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._bridge = bridge
        self._arm = arm
        model = arm.model
        self.arm_view = ArmView(model.kinematics, model.geometry, settings.gui, arm.pose, model.bin_point)
        self.arm_view.clickable = True

        self.position_label = QLabel()
        self.position_label.setStyleSheet("font-family: monospace;")
        self.message_label = QLabel()
        self.message_label.setWordWrap(True)
        self.note_label = QLabel(tr("manual.note"))
        self.note_label.setWordWrap(True)
        self.note_label.setStyleSheet(f"color: {theme.TEXT_MUTED};")

        self.x_spin = _spin(-1000.0, 1000.0, 1, 1.0)
        self.y_spin = _spin(-1000.0, 1000.0, 1, 1.0)
        self.go_button = QPushButton(tr("manual.button.go"))
        self.here_button = QPushButton(tr("manual.button.here"))
        self.square_combo = QComboBox()
        self.square_button = QPushButton(tr("manual.button.square"))
        self.rest_button = QPushButton(tr("manual.button.rest"))
        self.bin_button = QPushButton(tr("manual.button.bin"))
        self.step_combo = QComboBox()
        for step in XY_STEPS_MM:
            self.step_combo.addItem(f"{step:g} mm", step)
        self.step_combo.setCurrentIndex(DEFAULT_XY_STEP_INDEX)
        self.jog_buttons = {
            (0, 1): QPushButton(tr("manual.button.y_plus")),
            (0, -1): QPushButton(tr("manual.button.y_minus")),
            (-1, 0): QPushButton(tr("manual.button.x_minus")),
            (1, 0): QPushButton(tr("manual.button.x_plus")),
        }
        self.alpha_spin = _spin(-360.0, 360.0, 2, 0.5)
        self.beta_spin = _spin(-360.0, 360.0, 2, 0.5)
        self.joints_button = QPushButton(tr("manual.button.joints_go"))
        self.joint_step_combo = QComboBox()
        for step in JOINT_STEPS_DEG:
            self.joint_step_combo.addItem(f"{step:g}°", step)
        self.joint_step_combo.setCurrentIndex(DEFAULT_JOINT_STEP_INDEX)
        self.joint_buttons = {
            ("alpha", -1): QPushButton(tr("manual.button.alpha_minus")),
            ("alpha", 1): QPushButton(tr("manual.button.alpha_plus")),
            ("beta", -1): QPushButton(tr("manual.button.beta_minus")),
            ("beta", 1): QPushButton(tr("manual.button.beta_plus")),
        }
        self.z_up_button = QPushButton(tr("manual.button.z_up"))
        self.z_down_button = QPushButton(tr("manual.button.z_down"))
        self.z_stop_button = QPushButton(tr("manual.button.z_stop"))
        self.grip_button = QPushButton(tr("manual.button.grip"))
        self.release_button = QPushButton(tr("manual.button.release"))
        self.grip_piece_combo = QComboBox()
        close = settings.grasp.close_deg
        for symbol in ("P", "N", "B", "R", "Q", "K"):
            self.grip_piece_combo.addItem(tr(f"manual.piece.{symbol}", angle=f"{getattr(close, symbol):g}"), float(getattr(close, symbol)))
        self.servo_spin = _spin(0.0, 180.0, 1, 1.0)
        self.servo_spin.setValue(float(settings.grasp.open_deg))
        self.servo_button = QPushButton(tr("manual.button.servo"))
        self.z_switch_label = QLabel(tr("manual.z.switch_none"))
        self.z_switch_label.setWordWrap(True)
        self.skip_z_check = QCheckBox(tr("manual.check.skip_z"))
        self.stop_button = QPushButton(tr("manual.button.stop"))
        self.stop_button.setObjectName(theme.ESTOP_OBJECT_NAME)
        self.speed_spin = _spin(MIN_SPEED, MAX_SPEED_MM_S, 0, 10.0)
        self.speed_spin.setValue(arm.speed_mm_s)
        self.joint_speed_spin = _spin(MIN_SPEED, MAX_JOINT_SPEED_DEG_S, 0, 5.0)
        self.joint_speed_spin.setValue(arm.joint_speed_deg_s)
        self.limits_check = QCheckBox(tr("manual.check.limits"))
        self.limits_check.setChecked(arm.check_limits)
        self.click_check = QCheckBox(tr("manual.check.click"))
        self.click_check.setChecked(True)

        self._esp32_state = ""  # the last Esp32Status.state seen
        self._hw_motion = False  # the motion in progress was sent to the real motors
        self._hw_motion_next: Optional[bool] = None
        self.hw_state_label = QLabel()
        self.hw_state_label.setWordWrap(True)
        self.hw_check = QCheckBox(tr("manual.hw.check"))
        self.hw_sync_button = QPushButton(tr("manual.hw.sync"))
        self.enc_label = QLabel(tr("manual.enc.unsaved"))
        self.enc_label.setWordWrap(True)
        self.enc_save_button = QPushButton(tr("manual.enc.save"))
        self.enc_sync_button = QPushButton(tr("manual.enc.sync"))
        self.turn_labels: dict[int, QLabel] = {}
        for motor in (1, 2):
            self.turn_labels[motor] = QLabel(tr("manual.turn.joint", n=motor, joint=JOINT_OF_MOTOR[motor], state="—"))
            self.turn_labels[motor].setWordWrap(True)
        for widget in (self.enc_label, *self.turn_labels.values(), self.enc_save_button, self.enc_sync_button):
            widget.setVisible(arm.encoder is not None)
        self.limsafe_check = QCheckBox(tr("manual.hw.limsafe"))
        self.limsafe_check.setChecked(False)  # on this robot the two switches are the Z switches: the program sends LIMSAFE 0
        self.motor_counter: dict[int, QLabel] = {}
        self.motor_steps: dict[int, QSpinBox] = {}
        self.motor_speed: dict[int, QSpinBox] = {}
        self.motor_enable: dict[int, QCheckBox] = {}
        self.motor_buttons: dict[tuple[int, str], QPushButton] = {}
        for motor in (1, 2):
            self.motor_counter[motor] = QLabel(tr("manual.motor.counter_none"))
            self.motor_counter[motor].setStyleSheet("font-family: monospace;")
            steps = QSpinBox()
            steps.setRange(1, 1_000_000)
            steps.setSingleStep(50)
            steps.setValue(DEFAULT_MOTOR_STEPS)
            self.motor_steps[motor] = steps
            speed = QSpinBox()
            speed.setRange(1, MAX_MOTOR_SPEED_SPS)
            speed.setSingleStep(50)
            speed.setValue(DEFAULT_MOTOR_SPEED_SPS)
            self.motor_speed[motor] = speed
            self.motor_enable[motor] = QCheckBox(tr("manual.motor.enable"))
            self.motor_enable[motor].setChecked(True)  # the firmware enables both drivers at boot
            for key in ("minus", "plus", "run_minus", "run_plus", "stop"):
                self.motor_buttons[(motor, key)] = QPushButton(tr(f"manual.motor.{key}"))

        panel = QWidget()
        column = QVBoxLayout(panel)
        column.addWidget(self._group("manual.group.position", self.position_label, self.message_label))
        column.addWidget(self._point_group())
        column.addWidget(self._places_group())
        column.addWidget(self._jog_group())
        column.addWidget(self._joints_group())
        column.addWidget(self._tool_group())
        column.addWidget(self._speed_group())
        column.addWidget(self._motors_group())
        column.addWidget(self.stop_button)
        column.addWidget(self.note_label)
        column.addStretch(1)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(panel)
        scroll.setFixedWidth(settings.gui.panel.width_px + 40)

        layout = QHBoxLayout(self)
        layout.addWidget(self.arm_view, 1)
        layout.addWidget(scroll)

        self._controls: list[QWidget] = [
            self.go_button,
            self.here_button,
            self.square_button,
            self.rest_button,
            self.bin_button,
            self.joints_button,
            self.z_up_button,
            self.z_down_button,
            self.grip_button,
            self.release_button,
            *self.jog_buttons.values(),
            *self.joint_buttons.values(),
        ]
        for button in panel.findChildren(QPushButton):
            button.setFocusPolicy(Qt.FocusPolicy.NoFocus)

        self.go_button.clicked.connect(lambda: self._run(lambda: arm.go_to(self.x_spin.value(), self.y_spin.value()), (self.x_spin.value(), self.y_spin.value())))
        self.here_button.clicked.connect(self.copy_position)
        self.square_button.clicked.connect(self.go_to_square)
        self.rest_button.clicked.connect(lambda: self._run(self._arm.go_rest, self._arm.model.rest_point))
        self.bin_button.clicked.connect(lambda: self._run(self._arm.go_bin, self._arm.model.bin_point))
        for (dx, dy), button in self.jog_buttons.items():
            button.clicked.connect(lambda _checked=False, dx=dx, dy=dy: self.jog(dx, dy))
        for (axis, sign), button in self.joint_buttons.items():
            button.clicked.connect(lambda _checked=False, axis=axis, sign=sign: self.jog_joint(axis, sign))
        self.joints_button.clicked.connect(lambda: self._run(lambda: arm.go_joints(self.alpha_spin.value(), self.beta_spin.value())))
        self.z_up_button.clicked.connect(lambda: self._run(lambda: arm.z(False), tool=True))
        self.z_down_button.clicked.connect(lambda: self._run(lambda: arm.z(True), tool=True))
        self.z_stop_button.clicked.connect(self.z_stop)
        self.grip_button.clicked.connect(lambda: self._run(lambda: arm.grip(True), tool=True))
        self.release_button.clicked.connect(lambda: self._run(lambda: arm.grip(False), tool=True))
        self.grip_piece_combo.currentIndexChanged.connect(
            lambda _i: setattr(self._arm, "grip_close_deg", float(self.grip_piece_combo.currentData()))
        )
        self.servo_button.clicked.connect(self.servo_to)
        self.stop_button.clicked.connect(arm.stop)
        self.speed_spin.valueChanged.connect(lambda value: setattr(self._arm, "speed_mm_s", float(value)))
        self.joint_speed_spin.valueChanged.connect(lambda value: setattr(self._arm, "joint_speed_deg_s", float(value)))
        self.limits_check.toggled.connect(lambda on: setattr(self._arm, "check_limits", bool(on)))
        self.click_check.toggled.connect(lambda on: setattr(self.arm_view, "clickable", bool(on)))
        self.arm_view.pointClicked.connect(self.go_to_clicked)
        self.hw_check.toggled.connect(self.set_hardware)
        self.hw_sync_button.clicked.connect(self.sync_hardware)
        self.enc_save_button.clicked.connect(self.save_rest_encoder)
        self.enc_sync_button.clicked.connect(self.sync_encoder)
        self.limsafe_check.toggled.connect(lambda on: self._motor_command(lambda drive: drive.limit_safety(bool(on))))
        for motor in (1, 2):
            buttons = {key: self.motor_buttons[(motor, key)] for key in ("minus", "plus", "run_minus", "run_plus", "stop")}
            buttons["minus"].clicked.connect(lambda _c=False, m=motor: self.motor_move(m, -1))
            buttons["plus"].clicked.connect(lambda _c=False, m=motor: self.motor_move(m, 1))
            buttons["run_minus"].clicked.connect(lambda _c=False, m=motor: self.motor_run(m, -1))
            buttons["run_plus"].clicked.connect(lambda _c=False, m=motor: self.motor_run(m, 1))
            buttons["stop"].clicked.connect(lambda _c=False, m=motor: self.motor_stop(m))
            self.motor_enable[motor].toggled.connect(
                lambda on, m=motor: self._motor_command(lambda drive: drive.enable(m, bool(on)))
            )
        bridge.stepperStat.connect(self._on_stepper_stat)
        bridge.stepperMessage.connect(self._on_stepper_message)
        bridge.esp32Status.connect(self._on_esp32_status)
        bridge.armPose.connect(self._on_pose)
        bridge.manualStatus.connect(self._on_status)
        bridge.stateChanged.connect(self._on_state_changed)
        bridge.statusChanged.connect(lambda _status: self.refresh_controls())

        self.set_model(model)
        self.copy_position()
        self.refresh_controls()

    # ------------------------------------------------------------------ #
    # Layout
    # ------------------------------------------------------------------ #

    @staticmethod
    def _group(title_id: str, *widgets: QWidget) -> QGroupBox:
        box = QGroupBox(tr(title_id))
        layout = QVBoxLayout(box)
        for widget in widgets:
            layout.addWidget(widget)
        return box

    def _point_group(self) -> QGroupBox:
        box = QGroupBox(tr("manual.group.point"))
        form = QFormLayout(box)
        form.addRow(QLabel(tr("manual.label.x")), self.x_spin)
        form.addRow(QLabel(tr("manual.label.y")), self.y_spin)
        row = QHBoxLayout()
        row.addWidget(self.go_button)
        row.addWidget(self.here_button)
        form.addRow(row)
        form.addRow(self.click_check)
        return box

    def _places_group(self) -> QGroupBox:
        box = QGroupBox(tr("manual.group.places"))
        grid = QGridLayout(box)
        grid.addWidget(self.square_combo, 0, 0)
        grid.addWidget(self.square_button, 0, 1)
        grid.addWidget(self.rest_button, 1, 0)
        grid.addWidget(self.bin_button, 1, 1)
        return box

    def _jog_group(self) -> QGroupBox:
        box = QGroupBox(tr("manual.group.jog"))
        grid = QGridLayout(box)
        grid.addWidget(QLabel(tr("manual.label.step")), 0, 0)
        grid.addWidget(self.step_combo, 0, 1, 1, 2)
        grid.addWidget(self.jog_buttons[(0, 1)], 1, 1)
        grid.addWidget(self.jog_buttons[(-1, 0)], 2, 0)
        grid.addWidget(self.jog_buttons[(1, 0)], 2, 2)
        grid.addWidget(self.jog_buttons[(0, -1)], 3, 1)
        return box

    def _joints_group(self) -> QGroupBox:
        box = QGroupBox(tr("manual.group.joints"))
        grid = QGridLayout(box)
        grid.addWidget(QLabel(tr("manual.label.alpha")), 0, 0)
        grid.addWidget(self.alpha_spin, 0, 1)
        grid.addWidget(QLabel(tr("manual.label.beta")), 1, 0)
        grid.addWidget(self.beta_spin, 1, 1)
        grid.addWidget(self.joints_button, 2, 0, 1, 2)
        grid.addWidget(QLabel(tr("manual.label.step")), 3, 0)
        grid.addWidget(self.joint_step_combo, 3, 1)
        grid.addWidget(self.joint_buttons[("alpha", -1)], 4, 0)
        grid.addWidget(self.joint_buttons[("alpha", 1)], 4, 1)
        grid.addWidget(self.joint_buttons[("beta", -1)], 5, 0)
        grid.addWidget(self.joint_buttons[("beta", 1)], 5, 1)
        return box

    def _tool_group(self) -> QGroupBox:
        box = QGroupBox(tr("manual.group.tool"))
        grid = QGridLayout(box)
        grid.addWidget(self.z_up_button, 0, 0)
        grid.addWidget(self.z_down_button, 0, 1)
        grid.addWidget(self.z_stop_button, 0, 2)
        grid.addWidget(self.z_switch_label, 1, 0, 1, 3)
        grid.addWidget(QLabel(tr("manual.label.grip_piece")), 2, 0)
        grid.addWidget(self.grip_piece_combo, 2, 1, 1, 2)
        grid.addWidget(self.release_button, 3, 0)
        grid.addWidget(self.grip_button, 3, 1)
        grid.addWidget(QLabel(tr("manual.label.servo")), 4, 0)
        grid.addWidget(self.servo_spin, 4, 1)
        grid.addWidget(self.servo_button, 4, 2)
        grid.addWidget(self.skip_z_check, 5, 0, 1, 3)
        note = QLabel(tr("manual.tool.note"))
        note.setWordWrap(True)
        note.setStyleSheet(f"color: {theme.TEXT_MUTED};")
        grid.addWidget(note, 6, 0, 1, 3)
        return box

    def _speed_group(self) -> QGroupBox:
        box = QGroupBox(tr("manual.group.speed"))
        form = QFormLayout(box)
        form.addRow(QLabel(tr("manual.label.speed")), self.speed_spin)
        form.addRow(QLabel(tr("manual.label.joint_speed")), self.joint_speed_spin)
        form.addRow(self.limits_check)
        return box

    def _motors_group(self) -> QGroupBox:
        box = QGroupBox(tr("manual.group.motors"))
        column = QVBoxLayout(box)
        column.addWidget(self.hw_state_label)
        column.addWidget(self.hw_check)
        column.addWidget(self.hw_sync_button)
        column.addWidget(self.enc_label)
        for label in self.turn_labels.values():
            column.addWidget(label)
        column.addWidget(self.enc_save_button)
        column.addWidget(self.enc_sync_button)
        column.addWidget(self.limsafe_check)
        for motor in (1, 2):
            sub = QGroupBox(tr("manual.motor.title", motor=motor, joint=JOINT_OF_MOTOR[motor]))
            grid = QGridLayout(sub)
            grid.addWidget(self.motor_counter[motor], 0, 0, 1, 3)
            grid.addWidget(QLabel(tr("manual.motor.steps")), 1, 0)
            grid.addWidget(self.motor_steps[motor], 1, 1, 1, 2)
            grid.addWidget(QLabel(tr("manual.motor.speed")), 2, 0)
            grid.addWidget(self.motor_speed[motor], 2, 1, 1, 2)
            grid.addWidget(self.motor_buttons[(motor, "minus")], 3, 0)
            grid.addWidget(self.motor_buttons[(motor, "stop")], 3, 1)
            grid.addWidget(self.motor_buttons[(motor, "plus")], 3, 2)
            grid.addWidget(self.motor_buttons[(motor, "run_minus")], 4, 0)
            grid.addWidget(self.motor_enable[motor], 4, 1)
            grid.addWidget(self.motor_buttons[(motor, "run_plus")], 4, 2)
            column.addWidget(sub)
        return box

    # ------------------------------------------------------------------ #
    # Model (dimensions)
    # ------------------------------------------------------------------ #

    def set_model(self, model: ArmModel) -> None:
        """New dimensions: redraw, refill the squares, widen the X / Y boxes to the new reach."""
        self.arm_view.set_model(model.kinematics, model.geometry, model.rest_pose(), model.bin_point)
        self.arm_view.set_target(None)
        current = self.square_combo.currentText() or "e4"
        self.square_combo.clear()
        geometry = model.geometry
        for rank in reversed(range(geometry.squares_per_side)):
            for file in range(geometry.squares_per_side):
                self.square_combo.addItem(geometry.square_name(file, rank))
        index = self.square_combo.findText(current)
        self.square_combo.setCurrentIndex(index if index >= 0 else 0)
        kin = model.kinematics
        reach = kin.l / 2.0 + kin.m + kin.n
        self.x_spin.setRange(-reach, reach)
        self.y_spin.setRange(-reach, reach)
        self._show_position(model.rest_pose())

    # ------------------------------------------------------------------ #
    # Commands
    # ------------------------------------------------------------------ #

    def _run(self, command: Callable[[], None], target: Optional[tuple[float, float]] = None, *, tool: bool = False) -> bool:
        """Run one manual command; a refusal is shown, not raised. True when the motion started."""
        hardware = self._arm.tool_hardware_active if tool else self._arm.hardware_active
        self._hw_motion = self._hw_motion_next if self._hw_motion_next is not None else hardware
        self._hw_motion_next = None
        try:
            command()
        except ManualMoveError as exc:
            self.show_message(tr(f"manual.msg.{exc.code}", **exc.values), ok=False)
            logger.info("manual: refused (%s)", exc)
            return False
        if target is not None:
            self.arm_view.set_target(target)
        return True

    def go_to_clicked(self, x: float, y: float) -> None:
        self.x_spin.setValue(x)
        self.y_spin.setValue(y)
        self._run(lambda: self._arm.go_to(x, y), (x, y))

    def go_to_square(self) -> bool:
        name = self.square_combo.currentText()
        try:
            target = self._arm.planner.square_point(name)
        except ManualMoveError:
            target = None
        return self._run(lambda: self._arm.go_to_square(name), target)

    def jog(self, dx: int, dy: int) -> bool:
        step = float(self.step_combo.currentData())
        pose = self._arm.pose
        return self._run(lambda: self._arm.jog(dx * step, dy * step), (pose.x_mm + dx * step, pose.y_mm + dy * step))

    def jog_joint(self, axis: str, sign: int) -> bool:
        step = float(self.joint_step_combo.currentData())
        return self._run(lambda: self._arm.jog_joint(axis, sign * step))

    # -- real steppers ---------------------------------------------------------------------------------------------

    @property
    def _drive_connected(self) -> bool:
        drive = self._arm.drive
        return drive is not None and drive.connected

    def _motor_command(self, command: Callable[..., None]) -> bool:
        """A one-line command to the bench-test firmware (driver on / off, limit safety); refusals are shown."""
        drive = self._arm.drive
        if drive is None or not drive.connected:
            self.show_message(tr("manual.msg.no_hardware"), ok=False)
            return False
        try:
            command(drive)
        except Exception as exc:  # noqa: BLE001 - StepperDriveError: the link went away
            logger.info("manual: motor command refused (%s)", exc)
            self.show_message(tr("manual.msg.no_hardware"), ok=False)
            return False
        return True

    def motor_move(self, motor: int, sign: int) -> bool:
        steps = sign * self.motor_steps[motor].value()
        self._hw_motion_next = True
        return self._run(lambda: self._arm.motor_move(motor, steps, self.motor_speed[motor].value()))

    def motor_run(self, motor: int, sign: int) -> bool:
        self._hw_motion_next = True
        return self._run(lambda: self._arm.motor_run(motor, sign * self.motor_speed[motor].value()))

    def z_stop(self) -> bool:
        try:
            self._arm.z_stop()
        except ManualMoveError as exc:
            self.show_message(tr(f"manual.msg.{exc.code}", **exc.values), ok=False)
            return False
        self.show_message(tr("manual.msg.z_stopped"))
        return True

    def servo_to(self) -> bool:
        angle = self.servo_spin.value()
        try:
            self._arm.servo_to(angle)
        except ManualMoveError as exc:
            self.show_message(tr(f"manual.msg.{exc.code}", **exc.values), ok=False)
            return False
        self.show_message(tr("manual.msg.servo_sent", angle=f"{angle:g}"))
        return True

    def motor_stop(self, motor: int) -> bool:
        ok = self._motor_command(lambda drive: drive.stop(motor))
        if ok and self._arm.busy:
            self._arm.stop()
        return ok

    def set_hardware(self, on: bool) -> None:
        """Switch "send to the real motors"; the first time it syncs the drawing with the real arm."""
        self._arm.hardware = bool(on)
        drive = self._arm.drive
        if on and drive is not None and drive.connected and not drive.synced:
            if self._arm.encoder is not None and self._arm.encoder.record is not None:
                self.sync_encoder()
            else:
                self.sync_hardware()
        self.refresh_controls()

    def sync_hardware(self) -> bool:
        try:
            ok = self._arm.sync_hardware()
        except ManualMoveError as exc:
            self.show_message(tr(f"manual.msg.{exc.code}", **exc.values), ok=False)
            return False
        self.show_message(tr("manual.msg.synced") if ok else tr("manual.msg.not_synced"), ok=ok)
        self.refresh_controls()
        return ok

    def save_rest_encoder(self) -> bool:
        x, y = self._arm.model.rest_point
        answer = QMessageBox.question(self, tr("manual.enc.save"), tr("manual.enc.confirm", x=f"{x:g}", y=f"{y:g}"))
        if answer != QMessageBox.StandardButton.Yes:
            return False
        try:
            a, b = self._arm.save_rest_encoder()
        except ManualMoveError as exc:
            self.show_message(tr(f"manual.msg.{exc.code}", **exc.values), ok=False)
            return False
        self.show_message(tr("manual.msg.enc_rest_saved", a=f"{a:.2f}", b=f"{b:.2f}"))
        self.refresh_controls()
        return True

    def sync_encoder(self) -> bool:
        try:
            ok = self._arm.sync_encoder()
        except ManualMoveError as exc:
            self.show_message(tr(f"manual.msg.{exc.code}", **exc.values), ok=False)
            return False
        self.show_message(tr("manual.msg.enc_synced" if ok else "manual.msg.not_synced"), ok=ok)
        self.refresh_controls()
        return ok

    def _show_encoders(self, stat: StepperStat) -> None:
        encoder = self._arm.encoder
        if encoder is None:
            return
        now = [f"{v:.2f}°" if v >= 0 else tr("manual.enc.no_magnet" if v < -1.5 else "manual.enc.no_answer") for v in stat.angles]
        text = tr("manual.enc.now", a=now[0], b=now[1]) + "\n"
        record = encoder.record
        if record is None:
            text += tr("manual.enc.unsaved")
        else:
            known = tr("manual.enc.dir_known" if all(record.per_step) else "manual.enc.dir_unknown")
            text += tr("manual.enc.saved", a=f"{record.encoder[0]:.2f}°", b=f"{record.encoder[1]:.2f}°", dir=known)
        self.enc_label.setText(text)
        for index, motor in enumerate((1, 2)):
            self._show_turning(encoder, index, motor)

    def _show_turning(self, encoder: EncoderRest, index: int, motor: int) -> None:
        """Which way the joint turns now, seen from above like the drawing, and how its encoder and the + button go with it."""
        turning, direction = encoder.turning(index), encoder.direction(index)
        color = theme.TEXT
        if turning is None:
            key, color = "unread", theme.STATUS_ERROR
        elif turning == 0:
            key = "still"
        elif direction == 0:
            key, color = ("up" if turning > 0 else "down"), theme.STATUS_WARN
        else:
            key, color = ("ccw" if turning * direction > 0 else "cw"), theme.STATUS_OK
        lines = [tr("manual.turn.joint", n=motor, joint=JOINT_OF_MOTOR[motor], state=tr(f"manual.turn.{key}"))]
        drive = self._arm.drive
        if drive is not None:
            lines.append("   " + tr("manual.turn.plus_ccw" if drive.degrees_for(motor, 1) > 0 else "manual.turn.plus_cw"))
        if direction:
            lines.append("   " + tr("manual.turn.enc_ccw" if direction > 0 else "manual.turn.enc_cw"))
        self.turn_labels[motor].setText("\n".join(lines))
        self.turn_labels[motor].setStyleSheet(f"color: {color};")

    def _on_stepper_stat(self, stat: StepperStat) -> None:
        self._show_encoders(stat)
        real = self._arm.real_arm
        if real is not None:
            top, bottom = stat.limit[real.top_index], stat.limit[real.bottom_index]
            self.z_switch_label.setText(
                tr(
                    "manual.z.switches",
                    top=tr("manual.z.pressed" if top else "manual.z.released"),
                    bottom=tr("manual.z.pressed" if bottom else "manual.z.released"),
                    z=(f"{stat.z_rate:+d} xung/s, vị trí {stat.z_pos}" if stat.z_rate else f"đứng yên, vị trí {stat.z_pos}")
                    if stat.z_pos is not None else "firmware cũ (L298): nạp lại firmware/",
                    servo=f"{(stat.servo_us - 500) * 180.0 / 1900.0:.0f}°" if stat.servo_us else tr("manual.z.servo_off"),
                )
            )
        drive = self._arm.drive
        angles = drive.angles(stat) if drive is not None else None
        for index, motor in enumerate((1, 2)):
            angle = f" ({JOINT_OF_MOTOR[motor]} = {angles[index]:.2f}°)" if angles is not None else ""
            text = tr("manual.motor.counter", pos=stat.pos[index], angle=angle, rate=stat.rate[index])
            if stat.limit[index]:
                text += tr("manual.motor.limit")
            self.motor_counter[motor].setText(text)

    def _on_stepper_message(self, message: StepperMessage) -> None:
        if message.text.startswith("ERR,limit"):
            self.show_message(tr("manual.hw.err_limit"), ok=False)
        elif message.text.startswith("READY,"):
            # the board was reset: counters back at 0, drivers enabled, limit safety on
            if self._arm.drive is not None:
                self._arm.drive.board_reset()
            self.limsafe_check.blockSignals(True)
            self.limsafe_check.setChecked(self._arm.drive.limit_safety_on if self._arm.drive is not None else True)
            self.limsafe_check.blockSignals(False)
            for check in self.motor_enable.values():
                check.blockSignals(True)
                check.setChecked(True)
                check.blockSignals(False)
            self.refresh_controls()

    def copy_position(self) -> None:
        pose = self._arm.pose
        for spin, value in ((self.x_spin, pose.x_mm), (self.y_spin, pose.y_mm), (self.alpha_spin, pose.alpha_deg), (self.beta_spin, pose.beta_deg)):
            spin.setValue(value)

    # ------------------------------------------------------------------ #
    # What the bus says
    # ------------------------------------------------------------------ #

    def _on_pose(self, pose: ArmPose) -> None:
        self.arm_view.set_pose(pose)
        self._show_position(pose)

    def _show_position(self, pose: ArmPose) -> None:
        try:
            mu = f"{self._arm.model.kinematics.margin_at_point(pose.x_mm, pose.y_mm):.1f}"
        except KinematicsError:
            mu = "-"
        if pose.z_frac <= 0.0:
            z = tr("arm.z.top")
        elif pose.z_frac >= 1.0:
            z = tr("arm.z.bottom")
        else:
            z = tr("arm.z.moving", percent=round(pose.z_frac * 100))
        self.position_label.setText(
            tr(
                "manual.position",
                x=f"{pose.x_mm:.1f}",
                y=f"{pose.y_mm:.1f}",
                alpha=f"{pose.alpha_deg:.2f}",
                beta=f"{pose.beta_deg:.2f}",
                mu=mu,
                z=z,
                grip=tr("arm.grip.closed" if pose.gripping else "arm.grip.open"),
            )
        )

    def _sim_only_reason(self) -> str:
        """Why a finished motion moved the drawing only (a ``manual.msg.sim_only.*`` id)."""
        drive = self._arm.drive
        if drive is not None and drive.connected:
            return "manual.msg.sim_only.unchecked" if not self._arm.hardware else "manual.msg.sim_only.unsynced"
        if self._esp32_state in (Esp32State.CONNECTED.value, Esp32State.MISMATCH.value):
            return "manual.msg.sim_only.main_fw"
        return "manual.msg.sim_only.none"

    def _on_esp32_status(self, status: Esp32Status) -> None:
        self._esp32_state = status.state
        self.refresh_controls()

    def _on_status(self, status: ManualStatus) -> None:
        if not status.busy and status.message_id == "done" and not self._hw_motion:
            self.show_message(tr(self._sim_only_reason()), ok=False)  # say plainly that the real motors did not move
            self.arm_view.set_target(None)
            self.refresh_controls()
            return
        self.show_message(tr(f"manual.msg.{status.message_id}", **dict(status.values)) if status.message_id else "", ok=status.ok)
        if not status.busy and status.message_id == "done":
            self.arm_view.set_target(None)
        self.refresh_controls()

    def show_message(self, text: str, *, ok: bool = True) -> None:
        self.message_label.setText(text)
        self.message_label.setStyleSheet(f"color: {theme.STATUS_OK if ok else theme.STATUS_ERROR};")

    def _on_state_changed(self, _event: StateChanged) -> None:
        if not jog_enabled(self._bridge.state):
            self._arm.stop()
        self.refresh_controls()

    def refresh_controls(self) -> None:
        enabled = jog_enabled(self._bridge.state)
        for widget in self._controls:
            widget.setEnabled(enabled)
        drive = self._arm.drive
        connected = drive is not None and drive.connected
        hw_enabled = enabled and connected
        for widget in (
            self.hw_check,
            self.hw_sync_button,
            self.enc_save_button,
            self.enc_sync_button,
            self.limsafe_check,
            self.servo_button,
            self.servo_spin,
            *self.motor_buttons.values(),
            *self.motor_enable.values(),
            *self.motor_steps.values(),
            *self.motor_speed.values(),
        ):
            widget.setEnabled(hw_enabled)
        for motor in (1, 2):
            self.motor_buttons[(motor, "stop")].setEnabled(connected)  # stopping is always allowed
        self.z_stop_button.setEnabled(connected)
        self.skip_z_check.setEnabled(enabled)
        if drive is not None and self.limsafe_check.isChecked() != drive.limit_safety_on:
            self.limsafe_check.blockSignals(True)  # the game switches LIMSAFE off (the switches are the Z switches)
            self.limsafe_check.setChecked(drive.limit_safety_on)
            self.limsafe_check.blockSignals(False)
        if not connected and self._esp32_state in (Esp32State.CONNECTED.value, Esp32State.MISMATCH.value):
            self.hw_state_label.setText(tr("manual.hw.state.main_fw"))
            self.hw_state_label.setStyleSheet(f"color: {theme.STATUS_ERROR}; font-weight: bold;")
        elif not connected:
            self.hw_state_label.setText(tr("manual.hw.state.none"))
            self.hw_state_label.setStyleSheet(f"color: {theme.TEXT_MUTED};")
        elif drive is not None and drive.synced:
            self.hw_state_label.setText(tr("manual.hw.state.synced"))
            self.hw_state_label.setStyleSheet(f"color: {theme.STATUS_OK};")
        else:
            self.hw_state_label.setText(tr("manual.hw.state.unsynced"))
            self.hw_state_label.setStyleSheet(f"color: {theme.STATUS_WARN};")
        locked = tr("manual.msg.not_allowed")
        if not enabled:
            self.show_message(locked, ok=False)
        elif self.message_label.text() == locked:
            self.show_message("")
