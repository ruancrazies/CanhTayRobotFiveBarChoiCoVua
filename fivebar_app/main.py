"""Entry point: ``python -m fivebar_app.main [--port COM3] [--check-esp32] [--no-gui]``, run from the repository root."""

from __future__ import annotations

import argparse
import logging
import sys
import time
from typing import Optional, Sequence

from desktop_app.core.event_bus import EventBus
from desktop_app.utils.logging_setup import configure_logging
from desktop_app.utils.settings import ConfigError, Settings, load_settings, to_seconds
from fivebar_app.arm_motion import ArmMotionPlanner, MotionPlanError
from fivebar_app.arm_setup import ArmDimensionEditor, check_reach
from fivebar_app.esp32_monitor import Esp32Monitor, Esp32State

logger = logging.getLogger(__name__)
CHECK_TIMEOUT_S = 12.0
FINAL_STATES = {
    Esp32State.CONNECTED.value,
    Esp32State.TESTER.value,
    Esp32State.MISMATCH.value,
    Esp32State.NO_PORT.value,
    Esp32State.UNREACHABLE.value,
}


def _parse_args(argv: Optional[Sequence[str]]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Five-bar chess robot: play chess, watch the arm move, see the ESP32 status")
    parser.add_argument("--settings", default=None, help="path to settings.yaml (default: config/settings.yaml plus config/local.yaml)")
    parser.add_argument("--port", default=None, help="serial port of the ESP32 (overrides serial.port), for example COM3")
    parser.add_argument("--log-level", choices=("DEBUG", "INFO", "WARNING", "ERROR"), default="INFO")
    parser.add_argument("--no-esp32", action="store_true", help="do not open any serial port")
    parser.add_argument("--check-esp32", action="store_true", help="only try to connect to the ESP32, print the result and exit")
    parser.add_argument("--no-gui", action="store_true", help="check the settings and the arm motion planner, then exit")
    return parser.parse_args(argv)


def make_monitor(bus: EventBus, settings: Settings, port: Optional[str]) -> Esp32Monitor:
    return Esp32Monitor(
        bus,
        port=port if port else settings.serial.port,
        baud=settings.serial.baud,
        expected_firmware=settings.firmware.version,
        ping_interval_s=to_seconds(settings.commander.ping_interval_ms),
        reply_timeout_s=to_seconds(settings.commander.reply_timeout_ms),
        steps_per_rev=settings.drive.pulses_per_rev,
    )


def _check_esp32(settings: Settings, port: Optional[str]) -> int:
    from PySide6.QtCore import QCoreApplication

    app = QCoreApplication.instance() or QCoreApplication([])
    monitor = make_monitor(EventBus(), settings, port)
    monitor.start()
    deadline = time.monotonic() + CHECK_TIMEOUT_S
    while time.monotonic() < deadline and monitor.status.state not in FINAL_STATES:
        app.processEvents()
        time.sleep(0.1)
    status = monitor.status
    monitor.stop()
    print(f"ESP32: {status.state}  port={status.port or '-'}  firmware={status.firmware or '-'}  alarms={','.join(status.alarms) or '-'}")
    if status.detail:
        print(f"detail: {status.detail}")
    return 0 if status.state in (Esp32State.CONNECTED.value, Esp32State.TESTER.value) else 1


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = _parse_args(argv)
    configure_logging(getattr(logging, args.log_level))
    try:
        settings = load_settings(args.settings)
        planner = ArmMotionPlanner.from_settings(settings)
    except (ConfigError, MotionPlanError) as exc:
        logger.error("Cannot start: %s", exc)
        return 2
    if args.check_esp32:
        return _check_esp32(settings, args.port)
    if args.no_gui:
        logger.info("Settings and arm planner OK: rest point %s, bin point %s", planner.rest_point, planner.bin_point)
        geometry, report = settings.geometry, check_reach(settings)
        print(
            f"arm: l={geometry.motor_axis_distance_mm:g} m={geometry.driving_link_mm:g} n={geometry.driven_link_mm:g} "
            f"k={geometry.motor_to_board_edge_mm:g} s={geometry.square_size_mm:g} mm; reach: "
            + ("all points OK" if report.ok else ", ".join(f"{p.name}={p.status}" for p in report.problems))
        )
        return 0

    from desktop_app.core.fsm import Fsm
    from desktop_app.core.game_state import GameState
    from fivebar_app.gui.app import run_gui
    from fivebar_app.real_arm import RealArm
    from fivebar_app.session import FiveBarSession
    from fivebar_app.stepper_drive import StepperDrive

    bus = EventBus()
    game = GameState(bus=bus)
    fsm = Fsm(game, bus)
    monitor = None if args.no_esp32 else make_monitor(bus, settings, args.port)
    drive = (
        StepperDrive(bus, monitor.send, settings, connected=lambda: monitor.tester) if monitor is not None else None
    )
    real_arm = RealArm(bus, drive, settings, planner.kinematics) if drive is not None else None
    session = FiveBarSession(bus, fsm, game, settings, planner, real_arm=real_arm)
    session.start()
    if monitor is not None:
        monitor.start()
    try:
        return run_gui(
            bus,
            settings,
            lambda: session.game,
            planner,
            (lambda: monitor.status) if monitor is not None else None,
            on_planner=session.set_planner,
            editor=ArmDimensionEditor(args.settings) if args.settings else ArmDimensionEditor(),
            stepper_drive=drive,
            on_real_arm=lambda on: setattr(session, "use_real_arm", on),
            on_skip_z=(lambda on: setattr(real_arm, "skip_z_homing", on)) if real_arm is not None else None,
        )
    finally:
        session.stop()
        if drive is not None:
            drive.halt()
        if monitor is not None:
            monitor.stop()


if __name__ == "__main__":
    sys.exit(main())
