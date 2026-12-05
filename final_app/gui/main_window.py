"""The main window of the final application.

Header: FSM state, the ESP32 badge, whether the real joints are synced, and the Emergency Stop (always clickable). Below it the
"Bù góc" strip: the encoder check of the last move of each motor. Tabs:

1. Chơi cờ               the Play tab of chessrobot (camera + YOLO, Stockfish, mode, side, PGN)
2. Điều khiển thủ công    the manual control of fivebar_app, with the real Z axis and gripper
3. Kiểm tra phần cứng     every part of the board, like thuphancung/hw_tester_gui.py, plus the automatic test
4. Kiểm tra camera & YOLO the live picture and a test detection with any model
5. Hiệu chỉnh camera      the Calibration tab of chessrobot (intrinsics, the four corners, board mapping)
6. Cấu hình phần cứng     the arm dimensions tab of fivebar_app, plus speeds, Z motor and servo values
7. Cấu hình chung         the Settings tab of chessrobot (every key of settings.yaml)
8. Nhật ký                the log
"""

from __future__ import annotations

import logging
from typing import Callable, Optional

from PySide6.QtCore import QTimer
from PySide6.QtGui import QCloseEvent
from PySide6.QtWidgets import QHBoxLayout, QLabel, QMainWindow, QPushButton, QTabWidget, QVBoxLayout, QWidget

from desktop_app.core.fsm import RequestRejected, Trigger
from desktop_app.core.ui_requests import CameraStatus, SettingsChanged
from desktop_app.gui.button_policy import jog_enabled
from desktop_app.gui.calibration_tab import CalibrationTab
from desktop_app.gui.camera_directory import CameraDirectory
from desktop_app.gui.camera_view import FrameProvider
from desktop_app.gui.log_tab import LogTab
from desktop_app.gui.play_tab import GameProvider, PlayTab
from desktop_app.gui.settings_tab import SettingsTab
from desktop_app.gui.strings_vi import STRINGS as BASE_STRINGS
from desktop_app.utils import theme
from desktop_app.utils.settings import Settings
from desktop_app.utils.settings_editor import SettingsFiles
from fivebar_app.arm_events import Esp32Status, GeometryChanged, StepperStat
from fivebar_app.arm_motion import ArmMotionPlanner, MotionPlanError
from fivebar_app.arm_setup import ArmDimensionEditor
from fivebar_app.gui.control_panel import STATE_COLORS, esp32_headline
from fivebar_app.gui.dimension_tab import DimensionTab
from fivebar_app.gui.manual_tab import ManualTab
from fivebar_app.gui.strings import STRINGS as FIVEBAR_STRINGS
from fivebar_app.gui.strings import tr
from fivebar_app.manual_control import ArmModel, ManualArm, ManualMoveError
from final_app.gui.angle_panel import AnglePanel
from final_app.gui.bridge import FinalBridge
from final_app.gui.camera_test_tab import CameraTestTab
from final_app.gui.hw_test_tab import HwTestTab
from final_app.robot import BenchRobot

logger = logging.getLogger(__name__)
BADGE_OBJECT_NAME = "esp32Badge"
TITLE = "Robot cờ vua five-bar – bản tổng hợp"


class FinalWindow(QMainWindow):
    def __init__(
        self,
        bridge: FinalBridge,
        settings: Settings,
        game_provider: GameProvider,
        planner: ArmMotionPlanner,
        *,
        robot: Optional[BenchRobot] = None,
        esp32_status: Optional[Callable[[], Esp32Status]] = None,
        frame_provider: Optional[FrameProvider] = None,
        raw_frame_provider: Optional[FrameProvider] = None,
        camera_directory: Optional[CameraDirectory] = None,
        settings_files: Optional[SettingsFiles] = None,
        editor: Optional[ArmDimensionEditor] = None,
        on_planner: Optional[Callable[[ArmMotionPlanner], None]] = None,
        hold: Callable[[float], None] = lambda _s: None,
        demo: bool = False,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._bridge = bridge
        self._settings = settings
        self._planner = planner
        self._robot = robot
        self._demo = demo
        self._on_planner = on_planner
        drive = robot.drive if robot is not None else None
        real_arm = robot.arm if robot is not None else None
        busy_elsewhere = (lambda: robot.busy) if robot is not None else (lambda: False)
        self.manual_arm = ManualArm(
            bridge.bus, ArmModel.from_settings(settings), allowed=lambda: jog_enabled(bridge.state), drive=drive,
            real_arm=real_arm, busy_elsewhere=busy_elsewhere, encoder=robot.encoder if robot is not None else None,
        )
        self.setWindowTitle(TITLE + (" (mô phỏng)" if demo else ""))
        self.setMinimumSize(settings.gui.window.min_width_px, settings.gui.window.min_height_px)

        self.status_label = QLabel()
        self.status_label.setObjectName(theme.STATUS_OBJECT_NAME)
        self.esp32_badge = QLabel("")
        self.esp32_badge.setObjectName(BADGE_OBJECT_NAME)
        self.sync_label = QLabel("")
        self.estop_button = QPushButton(tr("button.estop"))
        self.estop_button.setObjectName(theme.ESTOP_OBJECT_NAME)
        self.estop_button.setMinimumHeight(settings.gui.panel.estop_height_px)
        self.estop_button.clicked.connect(bridge.emergency_stop)

        self.play_tab = PlayTab(bridge, settings, game_provider, frame_provider=frame_provider, camera_directory=camera_directory, demo=demo)
        self.manual_tab = ManualTab(bridge, settings, self.manual_arm)
        self.hw_tab = HwTestTab(
            bridge, settings,
            send=robot.monitor.send if robot is not None and robot.monitor is not None else None,
            connected=lambda: drive is not None and drive.connected,
            hold=hold,
            z_move=(lambda down, stopped: real_arm._z(down, stopped)) if real_arm is not None else None,
            busy_elsewhere=lambda: busy_elsewhere() or self.manual_arm.busy,
            top_index=real_arm.top_index if real_arm is not None else 0,
            bottom_index=real_arm.bottom_index if real_arm is not None else 1,
        )
        self.camera_test_tab = CameraTestTab(bridge, settings, frame_provider=frame_provider, raw_frame_provider=raw_frame_provider)
        self.calibration_tab = CalibrationTab(bridge, settings, frame_provider=frame_provider, raw_frame_provider=raw_frame_provider)
        self.dimension_tab = DimensionTab(
            settings, editor if editor is not None else ArmDimensionEditor(), self.apply_geometry, self.can_change_geometry
        )
        self.settings_tab = SettingsTab(bridge, settings, files=settings_files)
        self.log_tab = LogTab(settings.gui)
        self.angle_panel = AnglePanel(bridge, settings, robot.monitor.send if robot is not None and robot.monitor is not None else None)
        self.angle_panel.setVisible(robot is not None and robot.monitor is not None)
        self.tabs = QTabWidget()
        for widget, title in (
            (self.play_tab, "Chơi cờ"),
            (self.manual_tab, "Điều khiển thủ công"),
            (self.hw_tab, "Kiểm tra phần cứng"),
            (self.camera_test_tab, "Kiểm tra camera & YOLO"),
            (self.calibration_tab, "Hiệu chỉnh camera"),
            (self.dimension_tab, "Cấu hình phần cứng"),
            (self.settings_tab, "Cấu hình chung"),
            (self.log_tab, "Nhật ký"),
        ):
            self.tabs.addTab(widget, title)

        header = QHBoxLayout()
        header.addWidget(self.status_label, 1)
        header.addWidget(self.sync_label)
        header.addWidget(self.esp32_badge)
        header.addWidget(self.estop_button)
        root = QWidget()
        root.setObjectName("root")
        layout = QVBoxLayout(root)
        layout.addLayout(header)
        layout.addWidget(self.angle_panel)
        layout.addWidget(self.tabs, 1)
        self.setCentralWidget(root)

        self._notice_timer = QTimer(self)
        self._notice_timer.setSingleShot(True)
        self._notice_timer.setInterval(int(settings.gui.status.message_ms))
        self._notice_timer.timeout.connect(self.show_state)

        bridge.stateChanged.connect(lambda _event: self.show_state())
        bridge.stateChanged.connect(lambda _event: self.dimension_tab.refresh_controls())
        bridge.manualStatus.connect(lambda _status: self.dimension_tab.refresh_controls())
        bridge.manualStatus.connect(lambda _status: self.hw_tab.refresh_controls())
        bridge.requestRejected.connect(self._on_rejected)
        bridge.engineRestarted.connect(lambda _event: self.notice(tr("msg.engine_restart")))
        bridge.cameraStatus.connect(self._on_camera_status)
        bridge.alarmRaised.connect(self.show_alarm)
        bridge.esp32Status.connect(self.show_esp32)
        bridge.stepperStat.connect(self._on_stat)
        self.calibration_tab.calibrationChanged.connect(self.play_tab.set_calibration)
        self.calibration_tab.calibrationChanged.connect(self.camera_test_tab.set_calibration)
        self.manual_tab.skip_z_check.toggled.connect(self._on_skip_z)
        self.manual_tab.skip_z_check.setVisible(real_arm is not None)
        self.play_tab.camera_view.start()
        self.calibration_tab.camera_view.start()
        self.camera_test_tab.start()
        self.show_state()
        initial = esp32_status() if esp32_status is not None else None
        if initial is not None:
            self.show_esp32(initial)
            self.manual_tab._on_esp32_status(initial)
            self.hw_tab.on_status(initial)
            self.angle_panel.on_status(initial)
        elif demo:
            self.esp32_badge.setText("Chế độ mô phỏng: không dùng ESP32")
        self._show_sync()

    # ------------------------------------------------------------------ #
    # Header
    # ------------------------------------------------------------------ #

    def show_state(self) -> None:
        self.status_label.setText(tr(f"state.{self._bridge.state.value}"))

    def notice(self, text: str) -> None:
        self.status_label.setText(text)
        self._notice_timer.start()

    def show_alarm(self, code: str) -> None:
        key = f"alarm.{code}"
        if key in FIVEBAR_STRINGS or key in BASE_STRINGS:
            self.notice(tr(key))

    def show_esp32(self, status: Esp32Status) -> None:
        color = STATE_COLORS.get(status.state, theme.TEXT)
        self.esp32_badge.setText(esp32_headline(status))
        self.esp32_badge.setStyleSheet(
            f"QLabel#{BADGE_OBJECT_NAME} {{ color: {color}; font-weight: bold; padding: 6px 10px; "
            f"background: {theme.SURFACE}; border: 1px solid {color}; }}"
        )
        self.esp32_badge.setToolTip(status.detail)
        self._show_sync()

    def _on_stat(self, _stat: StepperStat) -> None:
        self._show_sync()

    def _show_sync(self) -> None:
        robot = self._robot
        if robot is None or not robot.connected:
            self.sync_label.setText("")
            return
        if robot.synced:
            self.sync_label.setText("Vị trí khớp: đã đồng bộ")
            self.sync_label.setStyleSheet(f"color: {theme.STATUS_OK};")
        else:
            self.sync_label.setText("Vị trí khớp: CHƯA đồng bộ")
            self.sync_label.setStyleSheet(f"color: {theme.STATUS_WARN};")
            self.sync_label.setToolTip("Đặt cánh tay ở vị trí nghỉ trước khi Bật chương trình, hoặc bấm Đồng bộ ở tab Điều khiển thủ công.")

    def _on_rejected(self, event: RequestRejected) -> None:
        if event.trigger is Trigger.ALARM:
            return
        self.notice(tr("msg.request_refused", what=tr(f"trigger.{event.trigger.name}")))

    def _on_camera_status(self, event: CameraStatus) -> None:
        if event.lost:
            self.notice(tr("msg.camera_lost"))
        else:
            self.show_state()

    def _on_skip_z(self, on: bool) -> None:
        if self._robot is not None and self._robot.arm is not None:
            self._robot.arm.skip_z_homing = bool(on)
        logger.info("game: the Z axis is %s", "skipped (Z taken as always at the top)" if on else "driven")

    # ------------------------------------------------------------------ #
    # Hardware configuration (arm dimensions, speeds, Z, servo)
    # ------------------------------------------------------------------ #

    @property
    def settings(self) -> Settings:
        return self._settings

    def can_change_geometry(self) -> bool:
        robot_busy = self._robot is not None and self._robot.busy
        return jog_enabled(self._bridge.state) and not self.manual_arm.busy and not robot_busy

    def apply_geometry(self, settings: Settings, saved: bool = False) -> Optional[str]:
        """Use the values of the hardware configuration tab everywhere; an error text (nothing changed) or None."""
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
        if self._robot is not None:
            self._robot.reconfigure(settings)
        self.manual_tab.set_model(model)
        self.manual_arm.set_model(model)
        if not self._demo:
            self._bridge.publish(SettingsChanged(settings))  # the hardware owner rebuilds its Move Planner (geometry, grasp, layout)
        self._bridge.publish(GeometryChanged(saved))
        logger.info("hardware configuration in use (%s)", "saved" if saved else "not saved")
        return None

    def closeEvent(self, event: QCloseEvent) -> None:  # noqa: N802
        self.manual_arm.close()
        self.hw_tab.close_tab()
        self.camera_test_tab.stop()
        self.play_tab.camera_view.stop()
        self.calibration_tab.camera_view.stop()
        if self._robot is not None:
            self._robot.halt()
        self.log_tab.close_log()
        super().closeEvent(event)
