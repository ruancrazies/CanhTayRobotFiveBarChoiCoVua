"""Main window: status line (FSM state), the ESP32 badge, the Emergency Stop, and four tabs (Play, Manual control, Arm dimensions,
Log).

The window owns the manual control (``ManualArm``) and the dimensions in use: ``apply_geometry`` swaps them everywhere at once (the
Play tab, the manual control, the chess session through ``on_planner``), only while the program is off and the arm stands still."""

from __future__ import annotations

import logging
from typing import Callable, Optional

from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QHBoxLayout, QLabel, QMainWindow, QPushButton, QTabWidget, QVBoxLayout, QWidget

from desktop_app.core.fsm import RequestRejected, Trigger
from desktop_app.gui.button_policy import jog_enabled
from desktop_app.gui.log_tab import LogTab
from desktop_app.utils import theme
from desktop_app.utils.settings import Settings
from fivebar_app.arm_events import Esp32Status, GeometryChanged
from fivebar_app.arm_motion import ArmMotionPlanner, MotionPlanError
from fivebar_app.arm_setup import ArmDimensionEditor
from fivebar_app.gui.bridge import FiveBarBridge
from fivebar_app.gui.control_panel import STATE_COLORS, esp32_headline
from fivebar_app.gui.dimension_tab import DimensionTab
from fivebar_app.gui.manual_tab import ManualTab
from fivebar_app.gui.play_tab import FiveBarPlayTab, GameProvider
from fivebar_app.gui.strings import STRINGS, tr
from fivebar_app.manual_control import ArmModel, ManualArm, ManualMoveError
from fivebar_app.stepper_drive import StepperDrive

logger = logging.getLogger(__name__)
BADGE_OBJECT_NAME = "esp32Badge"


class FiveBarWindow(QMainWindow):
    def __init__(
        self,
        bridge: FiveBarBridge,
        settings: Settings,
        game_provider: GameProvider,
        planner: ArmMotionPlanner,
        esp32_status: Optional[Callable[[], Esp32Status]] = None,
        parent: Optional[QWidget] = None,
        *,
        on_planner: Optional[Callable[[ArmMotionPlanner], None]] = None,
        editor: Optional[ArmDimensionEditor] = None,
        stepper_drive: Optional[StepperDrive] = None,
        on_real_arm: Optional[Callable[[bool], None]] = None,
        on_skip_z: Optional[Callable[[bool], None]] = None,
    ) -> None:
        super().__init__(parent)
        self._bridge = bridge
        self._settings = settings
        self._planner = planner
        self._on_planner = on_planner
        self.stepper_drive = stepper_drive
        self._on_real_arm = on_real_arm
        self._on_skip_z = on_skip_z
        self.manual_arm = ManualArm(
            bridge.bus, ArmModel.from_settings(settings), allowed=lambda: jog_enabled(bridge.state), drive=self.stepper_drive
        )
        self.setWindowTitle(tr("app.title"))
        self.setMinimumSize(settings.gui.window.min_width_px, settings.gui.window.min_height_px)

        self.status_label = QLabel()
        self.status_label.setObjectName(theme.STATUS_OBJECT_NAME)
        self.esp32_badge = QLabel()
        self.esp32_badge.setObjectName(BADGE_OBJECT_NAME)
        self.estop_button = QPushButton(tr("button.estop"))
        self.estop_button.setObjectName(theme.ESTOP_OBJECT_NAME)
        self.estop_button.setMinimumHeight(settings.gui.panel.estop_height_px)
        self.estop_button.clicked.connect(bridge.emergency_stop)

        self.play_tab = FiveBarPlayTab(bridge, settings, game_provider, planner)
        self.manual_tab = ManualTab(bridge, settings, self.manual_arm)
        self.dimension_tab = DimensionTab(
            settings, editor if editor is not None else ArmDimensionEditor(), self.apply_geometry, self.can_change_geometry
        )
        self.log_tab = LogTab(settings.gui)
        self.tabs = QTabWidget()
        self.tabs.addTab(self.play_tab, tr("tab.play"))
        self.tabs.addTab(self.manual_tab, tr("tab.manual"))
        self.tabs.addTab(self.dimension_tab, tr("tab.dimensions"))
        self.tabs.addTab(self.log_tab, tr("tab.log"))

        header = QHBoxLayout()
        header.addWidget(self.status_label, 1)
        header.addWidget(self.esp32_badge)
        header.addWidget(self.estop_button)
        root = QWidget()
        root.setObjectName("root")
        layout = QVBoxLayout(root)
        layout.addLayout(header)
        layout.addWidget(self.tabs, 1)
        self.setCentralWidget(root)

        self._notice_timer = QTimer(self)
        self._notice_timer.setSingleShot(True)
        self._notice_timer.setInterval(int(settings.gui.status.message_ms))
        self._notice_timer.timeout.connect(self.show_state)
        bridge.stateChanged.connect(lambda _event: self.show_state())
        bridge.stateChanged.connect(lambda _event: self.dimension_tab.refresh_controls())
        bridge.manualStatus.connect(lambda _status: self.dimension_tab.refresh_controls())
        bridge.requestRejected.connect(self._on_rejected)
        bridge.engineRestarted.connect(lambda _event: self.notice(tr("msg.engine_restart")))
        bridge.alarmRaised.connect(self.show_alarm)
        bridge.esp32Status.connect(self.show_esp32)
        real_arm_check = self.play_tab.panel.real_arm_check
        real_arm_check.setVisible(stepper_drive is not None and on_real_arm is not None)
        real_arm_check.toggled.connect(self._on_real_arm_toggled)
        skip_z_check = self.play_tab.panel.skip_z_check
        skip_z_check.setVisible(stepper_drive is not None and on_skip_z is not None)
        skip_z_check.toggled.connect(self._on_skip_z_toggled)
        bridge.stateChanged.connect(lambda _event: self.refresh_real_arm())
        bridge.esp32Status.connect(lambda _status: self.refresh_real_arm())
        bridge.stepperMessage.connect(lambda _message: self.refresh_real_arm())
        self.show_state()
        initial = esp32_status() if esp32_status is not None else None
        if initial is not None:
            self.show_esp32(initial)
            self.play_tab.panel.set_esp32(initial)  # the status published before this window existed
            self.manual_tab._on_esp32_status(initial)
        else:
            self.esp32_badge.setText("")
        self.refresh_real_arm()

    # ------------------------------------------------------------------ #
    # The real arm in the game
    # ------------------------------------------------------------------ #

    @property
    def real_arm_on(self) -> bool:
        return self.play_tab.panel.real_arm_check.isChecked()

    def refresh_real_arm(self) -> None:
        """The box can change only while the program is off and the bench-test firmware is connected."""
        check = self.play_tab.panel.real_arm_check
        drive = self.stepper_drive
        connected = drive is not None and drive.connected
        if check.isChecked() and (not connected or not drive.synced) and jog_enabled(self._bridge.state):
            check.setChecked(False)  # link lost or board reset: the game falls back to the drawing
        check.setEnabled(connected and jog_enabled(self._bridge.state) and not self.manual_arm.busy)
        self.play_tab.panel.skip_z_check.setEnabled(jog_enabled(self._bridge.state))
        self.play_tab.simulation_note.setText(tr("play.real_arm.note" if check.isChecked() else "esp32.simulation_note"))

    def _on_skip_z_toggled(self, on: bool) -> None:
        if self._on_skip_z is not None:
            self._on_skip_z(bool(on))
        logger.info("game: homing %s the Z axis", "skips" if on else "uses")

    def _on_real_arm_toggled(self, on: bool) -> None:
        drive = self.stepper_drive
        if on and drive is not None and not drive.synced:
            if not drive.sync(self.manual_arm.pose.alpha_deg, self.manual_arm.pose.beta_deg):
                self.play_tab.panel.real_arm_check.setChecked(False)
                self.notice(tr("play.real_arm.no_stat"))
                return
            self.notice(tr("play.real_arm.synced"))
        if self._on_real_arm is not None:
            self._on_real_arm(bool(on))
        logger.info("game: %s arm", "real" if on else "simulated")
        self.refresh_real_arm()

    # ------------------------------------------------------------------ #
    # Arm dimensions
    # ------------------------------------------------------------------ #

    @property
    def settings(self) -> Settings:
        """The settings in use (the dimensions of the last applied draft)."""
        return self._settings

    @property
    def planner(self) -> ArmMotionPlanner:
        return self._planner

    def can_change_geometry(self) -> bool:
        return jog_enabled(self._bridge.state) and not self.manual_arm.busy

    def apply_geometry(self, settings: Settings, saved: bool = False) -> Optional[str]:
        """Use other dimensions everywhere; an error text (nothing changed) or None."""
        if not self.can_change_geometry():
            return tr("dim.state.locked")
        try:
            planner = ArmMotionPlanner.from_settings(settings)
            model = ArmModel.from_settings(settings)
        except (MotionPlanError, ManualMoveError, ValueError) as exc:
            return str(exc)
        if self._on_planner is not None:
            self._on_planner(planner)
        self._settings, self._planner = settings, planner
        self.play_tab.set_planner(planner)
        self.manual_tab.set_model(model)
        self.manual_arm.set_model(model)  # publishes the new rest pose: every view and the session follow it
        self._bridge.publish(GeometryChanged(saved))
        logger.info(
            "arm dimensions in use: l=%g m=%g n=%g k=%g s=%g (%s)",
            settings.geometry.motor_axis_distance_mm,
            settings.geometry.driving_link_mm,
            settings.geometry.driven_link_mm,
            settings.geometry.motor_to_board_edge_mm,
            settings.geometry.square_size_mm,
            "saved" if saved else "not saved",
        )
        return None

    def show_state(self) -> None:
        self.status_label.setText(tr(f"state.{self._bridge.state.value}"))

    def notice(self, text: str) -> None:
        self.status_label.setText(text)
        self._notice_timer.start()

    def show_alarm(self, code: str) -> None:
        if f"alarm.{code}" in STRINGS or f"alarm.{code}" in __import__("desktop_app.gui.strings_vi", fromlist=["STRINGS"]).STRINGS:
            self.notice(tr(f"alarm.{code}"))

    def show_esp32(self, status: Esp32Status) -> None:
        color = STATE_COLORS.get(status.state, theme.TEXT)
        self.esp32_badge.setText(esp32_headline(status))
        self.esp32_badge.setStyleSheet(
            f"QLabel#{BADGE_OBJECT_NAME} {{ color: {color}; font-weight: bold; padding: 6px 10px; "
            f"background: {theme.SURFACE}; border: 1px solid {color}; }}"
        )
        self.esp32_badge.setToolTip(status.detail)

    def _on_rejected(self, event: RequestRejected) -> None:
        if event.trigger is Trigger.ALARM:
            return
        self.notice(tr("msg.request_refused", what=tr(f"trigger.{event.trigger.name}")))

    def closeEvent(self, event) -> None:  # noqa: N802 (Qt name)
        self.manual_arm.close()
        if self.stepper_drive is not None:
            self.stepper_drive.halt()
            self.stepper_drive.close()
        self.log_tab.close_log()
        super().closeEvent(event)
