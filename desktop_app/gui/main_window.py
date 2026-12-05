"""The main window (SPEC 11.1): header with the status line and the Emergency Stop, then six tabs.

The Emergency Stop is in the header, outside the tabs, so it is visible and clickable on every tab and in every state: no
code path ever disables it. Minimum size, scaling and fonts come from ``gui`` of settings.yaml and ``utils/theme.py``.
"""

from __future__ import annotations

import logging
from typing import Optional

from PySide6.QtCore import QTimer
from PySide6.QtGui import QCloseEvent
from PySide6.QtWidgets import QHBoxLayout, QLabel, QMainWindow, QPushButton, QTabWidget, QVBoxLayout, QWidget

from desktop_app.core.fsm import RequestRejected, Trigger
from desktop_app.core.ui_requests import CameraStatus
from desktop_app.gui.bridge import GuiBridge
from desktop_app.gui.calibration_tab import CalibrationTab
from desktop_app.gui.camera_directory import CameraDirectory
from desktop_app.gui.camera_view import FrameProvider
from desktop_app.gui.log_tab import LogTab
from desktop_app.gui.maintenance_tab import MaintenanceTab
from desktop_app.gui.manual_tab import ManualTab
from desktop_app.gui.play_tab import GameProvider, PlayTab
from desktop_app.gui.settings_tab import SettingsTab
from desktop_app.gui.strings_vi import STRINGS, tr
from desktop_app.utils import theme
from desktop_app.utils.settings import Settings
from desktop_app.utils.settings_editor import SettingsFiles

logger = logging.getLogger(__name__)


class MainWindow(QMainWindow):
    def __init__(
        self,
        bridge: GuiBridge,
        settings: Settings,
        game_provider: GameProvider,
        *,
        frame_provider: Optional[FrameProvider] = None,
        raw_frame_provider: Optional[FrameProvider] = None,
        camera_directory: Optional[CameraDirectory] = None,
        settings_files: Optional[SettingsFiles] = None,
        demo: bool = False,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._bridge = bridge
        self._settings = settings
        self.setWindowTitle(tr("app.title"))
        self.setMinimumSize(settings.gui.window.min_width_px, settings.gui.window.min_height_px)

        self.status_label = QLabel()
        self.status_label.setObjectName(theme.STATUS_OBJECT_NAME)
        self.estop_button = QPushButton(tr("button.estop"))
        self.estop_button.setObjectName(theme.ESTOP_OBJECT_NAME)
        self.estop_button.setMinimumHeight(settings.gui.panel.estop_height_px)
        self.estop_button.clicked.connect(bridge.emergency_stop)

        self.play_tab = PlayTab(
            bridge, settings, game_provider, frame_provider=frame_provider, camera_directory=camera_directory, demo=demo
        )
        self.log_tab = LogTab(settings.gui)
        self.calibration_tab = CalibrationTab(bridge, settings, frame_provider=frame_provider, raw_frame_provider=raw_frame_provider)
        self.maintenance_tab = MaintenanceTab(bridge, settings)
        self.manual_tab = ManualTab(bridge, settings)
        self.settings_tab = SettingsTab(bridge, settings, files=settings_files)
        self.tabs = QTabWidget()
        self.tabs.addTab(self.play_tab, tr("tab.play"))
        self.tabs.addTab(self.log_tab, tr("tab.log"))
        self.tabs.addTab(self.calibration_tab, tr("tab.calibration"))
        self.tabs.addTab(self.maintenance_tab, tr("tab.maintenance"))
        self.tabs.addTab(self.manual_tab, tr("tab.manual"))
        self.tabs.addTab(self.settings_tab, tr("tab.settings"))

        header = QHBoxLayout()
        header.addWidget(self.status_label, 1)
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
        bridge.requestRejected.connect(self._on_rejected)
        bridge.engineRestarted.connect(lambda _event: self.notice(tr("msg.engine_restart")))
        bridge.cameraStatus.connect(self._on_camera_status)
        bridge.alarmRaised.connect(self.show_alarm)
        self.calibration_tab.calibrationChanged.connect(self.play_tab.set_calibration)
        self.play_tab.camera_view.start()
        self.calibration_tab.camera_view.start()
        self.show_state()

    def show_state(self) -> None:
        """The status line shows the FSM state, plus the alarm text while an error waits for the operator."""
        self.status_label.setText(tr(f"state.{self._bridge.state.value}"))

    def notice(self, text: str) -> None:
        """A transient message in the status line; the state text returns after ``gui.status.message_ms``."""
        self.status_label.setText(text)
        self._notice_timer.start()

    def show_alarm(self, code: str) -> None:
        if f"alarm.{code}" in STRINGS:
            self.notice(tr(f"alarm.{code}"))

    def _on_rejected(self, event: RequestRejected) -> None:
        if event.trigger is Trigger.ALARM:  # an Emergency Stop in IDLE has nothing to stop in the FSM: not an error
            return
        key = f"trigger.{event.trigger.name}"
        self.notice(tr("msg.request_refused", what=tr(key)))

    def _on_camera_status(self, event: CameraStatus) -> None:
        if event.lost:
            self.notice(tr("msg.camera_lost"))
        else:
            self.show_state()

    def closeEvent(self, event: QCloseEvent) -> None:  # noqa: N802 (Qt name)
        self.play_tab.camera_view.stop()
        self.calibration_tab.camera_view.stop()
        self.log_tab.close_log()
        super().closeEvent(event)

