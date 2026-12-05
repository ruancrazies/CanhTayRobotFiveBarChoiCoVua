"""Qt application, style sheet, bridge and window."""

from __future__ import annotations

import logging
from typing import Callable, Optional, Sequence

from PySide6.QtWidgets import QApplication

from desktop_app.core.event_bus import EventBus
from desktop_app.utils.settings import Settings
from desktop_app.utils.theme import build_stylesheet
from fivebar_app.arm_events import Esp32Status
from fivebar_app.arm_motion import ArmMotionPlanner
from fivebar_app.arm_setup import ArmDimensionEditor
from fivebar_app.gui.bridge import FiveBarBridge
from fivebar_app.gui.main_window import FiveBarWindow
from fivebar_app.gui.play_tab import GameProvider
from fivebar_app.stepper_drive import StepperDrive

logger = logging.getLogger(__name__)


def ensure_application(argv: Optional[Sequence[str]] = None) -> QApplication:
    app = QApplication.instance()
    if app is None:
        app = QApplication(list(argv) if argv is not None else [])
    assert isinstance(app, QApplication)
    return app


def build_window(
    bus: EventBus,
    settings: Settings,
    game_provider: GameProvider,
    planner: ArmMotionPlanner,
    esp32_status: Optional[Callable[[], Esp32Status]] = None,
    *,
    on_planner: Optional[Callable[[ArmMotionPlanner], None]] = None,
    editor: Optional[ArmDimensionEditor] = None,
    stepper_drive: Optional[StepperDrive] = None,
    on_real_arm: Optional[Callable[[bool], None]] = None,
    on_skip_z: Optional[Callable[[bool], None]] = None,
) -> FiveBarWindow:
    app = ensure_application()
    app.setStyleSheet(build_stylesheet(settings.gui))
    bridge = FiveBarBridge(bus)
    window = FiveBarWindow(
        bridge, settings, game_provider, planner, esp32_status, on_planner=on_planner, editor=editor,
        stepper_drive=stepper_drive, on_real_arm=on_real_arm, on_skip_z=on_skip_z,
    )
    bridge.setParent(window)
    return window


def run_gui(
    bus: EventBus,
    settings: Settings,
    game_provider: GameProvider,
    planner: ArmMotionPlanner,
    esp32_status: Optional[Callable[[], Esp32Status]] = None,
    argv: Optional[Sequence[str]] = None,
    *,
    on_planner: Optional[Callable[[ArmMotionPlanner], None]] = None,
    editor: Optional[ArmDimensionEditor] = None,
    stepper_drive: Optional[StepperDrive] = None,
    on_real_arm: Optional[Callable[[bool], None]] = None,
    on_skip_z: Optional[Callable[[bool], None]] = None,
) -> int:
    app = ensure_application(argv)
    window = build_window(
        bus, settings, game_provider, planner, esp32_status, on_planner=on_planner, editor=editor,
        stepper_drive=stepper_drive, on_real_arm=on_real_arm, on_skip_z=on_skip_z,
    )
    window.show()
    logger.info("GUI started")
    return int(app.exec())
