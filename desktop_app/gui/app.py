"""Starting the GUI: Qt application, style sheet, bridge and main window.

``run_gui`` builds everything from the loaded settings and an Event Bus and blocks in the Qt event loop. Whoever owns the
camera, the engine and the robot (the console stub today, the integration phase later) is created by the caller and talks to
the window only through the bus; ``frame_provider`` and ``game_provider`` are the two read-only views the window needs.
"""

from __future__ import annotations

import logging
from typing import Optional, Sequence

from PySide6.QtWidgets import QApplication

from desktop_app.core.event_bus import EventBus
from desktop_app.gui.bridge import GuiBridge
from desktop_app.gui.camera_directory import CameraDirectory
from desktop_app.gui.camera_view import FrameProvider
from desktop_app.gui.main_window import MainWindow
from desktop_app.gui.play_tab import GameProvider
from desktop_app.utils.settings import Settings
from desktop_app.utils.settings_editor import SettingsFiles
from desktop_app.utils.theme import build_stylesheet

logger = logging.getLogger(__name__)


def ensure_application(argv: Optional[Sequence[str]] = None) -> QApplication:
    """The running QApplication, or a new one."""
    app = QApplication.instance()
    if app is None:
        app = QApplication(list(argv) if argv is not None else [])
    assert isinstance(app, QApplication)
    return app


def build_window(
    bus: EventBus,
    settings: Settings,
    game_provider: GameProvider,
    *,
    frame_provider: Optional[FrameProvider] = None,
    raw_frame_provider: Optional[FrameProvider] = None,
    camera_directory: Optional[CameraDirectory] = None,
    settings_files: Optional[SettingsFiles] = None,
    demo: bool = False,
) -> MainWindow:
    """The main window wired to ``bus``, with the style sheet applied. The QApplication must exist."""
    app = ensure_application()
    app.setStyleSheet(build_stylesheet(settings.gui))
    bridge = GuiBridge(bus)
    window = MainWindow(
        bridge, settings, game_provider, frame_provider=frame_provider, raw_frame_provider=raw_frame_provider,
        camera_directory=camera_directory, settings_files=settings_files, demo=demo,
    )
    bridge.setParent(window)
    return window


def run_gui(
    bus: EventBus,
    settings: Settings,
    game_provider: GameProvider,
    *,
    frame_provider: Optional[FrameProvider] = None,
    raw_frame_provider: Optional[FrameProvider] = None,
    settings_files: Optional[SettingsFiles] = None,
    demo: bool = False,
    argv: Optional[Sequence[str]] = None,
) -> int:
    """Show the window and run the Qt event loop until it is closed. Returns the exit code."""
    app = ensure_application(argv)
    window = build_window(
        bus, settings, game_provider, frame_provider=frame_provider, raw_frame_provider=raw_frame_provider,
        settings_files=settings_files, demo=demo,
    )
    window.show()
    logger.info("GUI started")
    return int(app.exec())
