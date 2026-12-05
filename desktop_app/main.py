"""Application entry point.

Without options it opens the desktop GUI on the real hardware. ``--no-gui`` only wires the foundations together (logging,
settings, Event Bus) and exits; ``--gui`` is still accepted and means the same as no option; ``--gui --demo`` runs a stub robot, camera and engine behind it so a whole game can be played without
hardware. Without ``--demo`` the GUI runs on the real hardware owner (``hardware_owner.py``).

Run from the repository root with: ``python -m desktop_app.main [--demo] [--no-gui]``
"""

from __future__ import annotations

import argparse
import logging
import sys
from pathlib import Path
from typing import Sequence

from desktop_app.core.event_bus import EventBus
from desktop_app.utils.settings import ConfigError, Settings, load_settings
from desktop_app.utils.logging_setup import configure_logging

logger = logging.getLogger(__name__)


def _parse_args(argv: Sequence[str] | None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Five-bar chess robot desktop application")
    parser.add_argument(
        "--settings",
        type=Path,
        default=None,
        help="path to settings.yaml (default: config/settings.yaml in the repository, plus config/local.yaml if present)",
    )
    parser.add_argument(
        "--log-level",
        choices=("DEBUG", "INFO", "WARNING", "ERROR"),
        default="INFO",
    )
    parser.add_argument("--gui", action="store_true", help="open the desktop GUI (the default; kept for old command lines)")
    parser.add_argument("--no-gui", action="store_true", help="do not open the GUI: check the settings, wire the foundations and exit")
    parser.add_argument("--demo", action="store_true", help="play against stubs instead of real hardware")
    return parser.parse_args(argv)


def _run_gui(settings: Settings, bus: EventBus, demo: bool, settings_path: Path | None = None) -> int:
    """Open the GUI behind the demo stubs (``--demo``) or behind the real hardware owner. Imported here so the plain start-up never needs a display."""
    from desktop_app.core.fsm import Fsm
    from desktop_app.core.game_state import GameState, default_games_dir
    from desktop_app.gui.app import run_gui
    from desktop_app.hardware_owner import HardwareOwner
    from desktop_app.session import DemoSession
    from desktop_app.utils.settings import DEFAULT_SETTINGS_PATH
    from desktop_app.utils.settings_editor import SettingsFiles

    files = SettingsFiles(settings_path if settings_path is not None else DEFAULT_SETTINGS_PATH)  # the Settings tab edits the file in use

    game = GameState(bus=bus)
    fsm = Fsm(game, bus)  # created before the owner: the bus then calls the FSM first for every request
    if demo:
        session = DemoSession(bus, fsm, game, settings)
        session.start()
        try:
            return run_gui(bus, settings, lambda: session.game, settings_files=files, demo=True)
        finally:
            session.stop()
    owner = HardwareOwner(bus, fsm, game, settings, data_dir=default_games_dir())
    owner.start()
    try:
        return run_gui(bus, settings, owner.current_game, frame_provider=owner.frame_provider,
                       raw_frame_provider=owner.raw_frame_provider, settings_files=files)
    finally:
        owner.stop()


def main(argv: Sequence[str] | None = None) -> int:
    args = _parse_args(argv)
    configure_logging(getattr(logging, args.log_level))

    try:
        settings = load_settings(args.settings)
    except ConfigError as exc:
        logger.error("Cannot start: %s", exc)
        return 2
    if settings.assumed:
        logger.warning(
            "%d setting(s) are assumed, not confirmed on the real hardware (see docs/CONFIG_REFERENCE.md): %s",
            len(settings.assumed),
            ", ".join(settings.assumed),
        )

    bus = EventBus()
    logger.debug("Event Bus created: %r", bus)
    if not args.no_gui:
        return _run_gui(settings, bus, args.demo, args.settings)
    logger.info(
        "Foundations ready: %d pulses/rev, %.4f deg joint resolution. Started with --no-gui.",
        settings.drive.pulses_per_rev,
        settings.drive.joint_resolution_deg,
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
