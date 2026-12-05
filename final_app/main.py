"""Entry point of the final application. Run from this folder:

    python -m final_app.main                  # play on the real robot (camera + YOLO + ESP32), every tab
    python -m final_app.main --port COM5      # another serial port than serial.port of config/local.yaml
    python -m final_app.main --no-esp32       # do not open any serial port (camera, YOLO and calibration only)
    python -m final_app.main --demo           # no hardware at all: click the moves, the arm is drawn only
    python -m final_app.main --check-esp32    # try the ESP32 once, print the result, exit
    python -m final_app.main --no-gui         # check the settings and the reach of the arm, exit
"""

from __future__ import annotations

import argparse
import logging
import sys
from pathlib import Path
from typing import Optional, Sequence

from desktop_app.core.event_bus import EventBus
from desktop_app.utils.logging_setup import configure_logging
from desktop_app.utils.settings import DEFAULT_SETTINGS_PATH, REPO_ROOT, ConfigError, Settings, load_settings
from fivebar_app.arm_motion import ArmMotionPlanner, MotionPlanError
from fivebar_app.arm_setup import check_reach

logger = logging.getLogger(__name__)


def _parse_args(argv: Optional[Sequence[str]]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Robot cờ vua five-bar, bản tổng hợp")
    parser.add_argument("--settings", type=Path, default=None, help="settings.yaml (default: config/settings.yaml + config/local.yaml)")
    parser.add_argument("--port", default=None, help="serial port of the ESP32, for example COM3 (overrides serial.port)")
    parser.add_argument("--log-level", choices=("DEBUG", "INFO", "WARNING", "ERROR"), default="INFO")
    parser.add_argument("--no-esp32", action="store_true", help="do not open any serial port")
    parser.add_argument("--demo", action="store_true", help="no hardware: the engine, the board and the drawn arm only")
    parser.add_argument("--check-esp32", action="store_true", help="only try to connect to the ESP32, print the result and exit")
    parser.add_argument("--no-gui", action="store_true", help="check the settings and the arm reach, then exit")
    return parser.parse_args(argv)


def regenerate_docs(settings_path: Path) -> tuple[str, ...]:
    """What the settings tabs regenerate after a save: docs/CONFIG_REFERENCE.md only.

    The firmware of this folder (the bench-test firmware) does not include generated headers: the PC turns its step counts into
    degrees, so nothing has to be flashed again after a change of settings.yaml."""
    if Path(settings_path).resolve() != DEFAULT_SETTINGS_PATH.resolve():
        return ()
    from tools import gen_config_reference

    text = gen_config_reference.render_reference(settings_path)
    path = gen_config_reference.REFERENCE_PATH
    if path.exists() and path.read_text(encoding="utf-8") == text:
        return ()
    path.write_text(text, encoding="utf-8")
    return (str(path.relative_to(REPO_ROOT)),)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = _parse_args(argv)
    configure_logging(getattr(logging, args.log_level))
    try:
        settings = load_settings(args.settings)
        planner = ArmMotionPlanner.from_settings(settings)
    except (ConfigError, MotionPlanError) as exc:
        logger.error("Cannot start: %s", exc)
        return 2

    from fivebar_app.main import _check_esp32, make_monitor

    if args.check_esp32:
        return _check_esp32(settings, args.port)
    if args.no_gui:
        report = check_reach(settings)
        geometry = settings.geometry
        print(
            f"arm: l={geometry.motor_axis_distance_mm:g} m={geometry.driving_link_mm:g} n={geometry.driven_link_mm:g} "
            f"k={geometry.motor_to_board_edge_mm:g} s={geometry.square_size_mm:g} mm; park {planner.rest_point}, "
            f"capture slot 1 {planner.bin_point}; reach: "
            + ("all points OK" if report.ok else ", ".join(f"{p.name}={p.status}" for p in report.problems))
        )
        return 0
    return _run_gui(args, settings, planner)


def _run_gui(args: argparse.Namespace, settings: Settings, planner: ArmMotionPlanner) -> int:
    from desktop_app.core.fsm import Fsm
    from desktop_app.core.game_state import GameState, default_games_dir
    from desktop_app.utils.settings_editor import SettingsFiles
    from fivebar_app.arm_setup import ArmDimensionEditor
    from fivebar_app.main import make_monitor
    from final_app.gui.app import run_gui
    from final_app.robot import BenchRobot

    settings_path = args.settings if args.settings is not None else DEFAULT_SETTINGS_PATH
    files = SettingsFiles(settings_path, regenerate=regenerate_docs)
    editor = ArmDimensionEditor(files=files)
    bus = EventBus()
    game = GameState(bus=bus)
    fsm = Fsm(game, bus)  # before the owner: the bus calls the FSM first for every request

    if args.demo:
        from fivebar_app.session import FiveBarSession

        session = FiveBarSession(bus, fsm, game, settings, planner)
        session.start()
        try:
            return run_gui(bus, settings, lambda: session.game, planner, settings_files=files, editor=editor,
                           on_planner=session.set_planner, demo=True)
        finally:
            session.stop()

    from final_app.owner import FinalOwner

    monitor = None if args.no_esp32 else make_monitor(bus, settings, args.port)
    robot = BenchRobot(bus, settings, monitor)
    owner = FinalOwner(bus, fsm, game, settings, robot=robot, data_dir=default_games_dir())
    owner.start()
    if monitor is not None:
        monitor.start()
    try:
        return run_gui(
            bus, settings, owner.current_game, planner,
            robot=robot,
            esp32_status=(lambda: monitor.status) if monitor is not None else None,
            frame_provider=owner.frame_provider,
            raw_frame_provider=owner.raw_frame_provider,
            settings_files=files,
            editor=editor,
            hold=monitor.hold if monitor is not None else (lambda _s: None),
        )
    finally:
        owner.stop()
        robot.close()
        if monitor is not None:
            monitor.stop()


if __name__ == "__main__":
    sys.exit(main())
