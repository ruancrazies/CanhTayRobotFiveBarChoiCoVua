"""Qt application, style sheet, bridge and the final window."""

from __future__ import annotations

import logging
from typing import Any, Optional, Sequence

from PySide6.QtWidgets import QApplication

from desktop_app.core.event_bus import EventBus
from desktop_app.utils.settings import Settings
from desktop_app.utils.theme import build_stylesheet
from fivebar_app.arm_motion import ArmMotionPlanner
from final_app.gui.bridge import FinalBridge
from final_app.gui.main_window import FinalWindow

logger = logging.getLogger(__name__)


def ensure_application(argv: Optional[Sequence[str]] = None) -> QApplication:
    app = QApplication.instance()
    if app is None:
        app = QApplication(list(argv) if argv is not None else [])
    assert isinstance(app, QApplication)
    return app


def build_window(bus: EventBus, settings: Settings, game_provider: Any, planner: ArmMotionPlanner, **kwargs: Any) -> FinalWindow:
    app = ensure_application()
    app.setStyleSheet(build_stylesheet(settings.gui))
    bridge = FinalBridge(bus)
    window = FinalWindow(bridge, settings, game_provider, planner, **kwargs)
    bridge.setParent(window)
    return window


def run_gui(bus: EventBus, settings: Settings, game_provider: Any, planner: ArmMotionPlanner, **kwargs: Any) -> int:
    app = ensure_application()
    window = build_window(bus, settings, game_provider, planner, **kwargs)
    window.show()
    logger.info("GUI started")
    return int(app.exec())
