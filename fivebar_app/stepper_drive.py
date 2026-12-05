"""The real steppers, driven through the firmware (firmware/src/main.cpp): the two joints (TB6600) and the Z axis (A4988, motor 3).

Pure logic: no Qt, no serial port. Commands go out through ``send`` (``Esp32Monitor.send``), the step counters come back as
``StepperStat`` on the Event Bus. Motor 1 turns joint alpha, motor 2 joint beta.

Angles and steps
    ``drive.pulses_per_rev`` steps per turn (200 * 16 * 1.0 = 3200, i.e. 8.89 steps per degree). The bench-test "+" direction is
    DIR- LOW; ``electrical.tb6600.jointN_dir_high_counts_up: false`` says that this direction makes the angle go up, so a positive
    step count is a larger angle, counter-clockwise seen from above (true flips it: "+" turns the joint clockwise).

Where is the arm? (no homing)
    The bench-test firmware counts steps from 0 at power-on and has no angle sensor. ``sync(alpha, beta)`` says "the real arm stands
    at these angles now": from then on ``angles()`` = synced angles + steps counted since, divided by steps per degree. Sync again
    whenever the real arm and the drawing disagree (put the arm by hand at the rest point and press the sync button).

Moves
    ``move_joints`` turns both motors at once, each at a speed and acceleration proportional to its share of the move, so both
    start and stop together: the joints move linearly in joint space, exactly like the simulated "Quay tới góc". ``wait_done``
    follows the counters until both motors are at their target (or stopped early, for example by a limit switch).
"""

from __future__ import annotations

import logging
import math
import threading
import time
from dataclasses import dataclass
from typing import Callable, Optional

from desktop_app.core.event_bus import EventBus
from desktop_app.core.ui_requests import EmergencyStopRequest
from desktop_app.utils.settings import Settings
from fivebar_app.arm_events import BoardLine, StepperStat

logger = logging.getLogger(__name__)

MOTORS = (1, 2)  # the joint steppers (TB6600)
Z_MOTOR = 3  # the Z stepper (A4988): "ST 3 ...", "+" raises Z
FIRMWARE_MAX_SPS = 8000  # MAX_SPS of the bench-test firmware
FIRMWARE_MIN_ACCEL = 100  # ST n ACC is clamped to at least this
FIRMWARE_MIN_SPS = 1
STOPPED_SETTLE_S = 0.3  # both rates at 0 this long (after the move started) = the move is over
START_GRACE_S = 0.25  # a fresh MOVE may still read rate 0 in the first STAT lines
FRESH_STAT_S = 0.3  # STAT comes every 50 ms: wait this long for a fresh one before a joint move
CORRECTION_S = 25.0  # after a MOVE AngleServo compares the encoder and sends the missing steps (MAX_S = 20 s there)
IDLE_WAIT_S = 2.0  # how long a joint move waits for motors that still turn (after a STOP) before it gives up


class StepperDriveError(RuntimeError):
    """A command could not be sent (bench-test firmware not connected) or the drive is not synced."""


@dataclass(frozen=True)
class MovePlan:
    """What ``move_joints`` sent: the target step counters and the longest expected duration."""

    targets: tuple[int, int]
    deltas: tuple[int, int]
    duration_s: float


class StepperDrive:
    def __init__(
        self,
        bus: EventBus,
        send: Callable[[str], bool],
        settings: Settings,
        *,
        connected: Callable[[], bool] = lambda: True,
    ) -> None:
        self._send = send
        self._connected = connected
        self._lock = threading.Lock()
        self._changed = threading.Condition(self._lock)
        self._stat: Optional[StepperStat] = None
        self._stat_count = 0
        self._ref: Optional[tuple[tuple[int, int], tuple[float, float]]] = None  # (step counters, angles) at the last sync
        self._correction_failed: Optional[str] = None  # the CL,n,fail line of the move under way
        self.limit_safety_on = True  # LIMSAFE of the firmware (1 after a reset)
        self.configure(settings)
        self._subscriptions = [
            bus.subscribe(StepperStat, self._on_stat),
            bus.subscribe(BoardLine, self._on_line),
            bus.subscribe(EmergencyStopRequest, lambda _r: self.halt()),
        ]

    def configure(self, settings: Settings) -> None:
        """Steps per degree, directions, speed and acceleration of ``settings`` (the sync is kept only if the step size
        and the directions are the same)."""
        old = getattr(self, "steps_per_deg", None)
        self.steps_per_deg = settings.drive.pulses_per_rev / 360.0
        if old is not None and abs(old - self.steps_per_deg) > 1e-9:
            self.unsync()
        tb = settings.electrical.tb6600
        old_sign = getattr(self, "_sign", None)
        self._sign = (-1 if tb.joint1_dir_high_counts_up else 1, -1 if tb.joint2_dir_high_counts_up else 1)
        if old_sign is not None and old_sign != self._sign:
            self.unsync()  # the steps counted since the sync would now mean other angles
        accel = settings.commander.acceleration_deg_s2
        self.accel_deg_s2 = float(accel) if accel else float(settings.motion.max_accel_deg_s2 or 337.5)
        self.max_speed_deg_s = float(settings.motion.max_speed_deg_s or FIRMWARE_MAX_SPS / self.steps_per_deg)

    # ------------------------------------------------------------------ #
    # State
    # ------------------------------------------------------------------ #

    @property
    def connected(self) -> bool:
        return bool(self._connected())

    @property
    def stat(self) -> Optional[StepperStat]:
        with self._lock:
            return self._stat

    @property
    def synced(self) -> bool:
        with self._lock:
            return self._ref is not None

    def _on_stat(self, stat: StepperStat) -> None:
        with self._changed:
            self._stat = stat
            self._stat_count += 1
            self._changed.notify_all()

    def _on_line(self, line: BoardLine) -> None:
        if line.text.startswith("CL,"):
            failed = ",fail," in line.text
            unchecked = ",skip" in line.text  # the motor stopped, but nobody measured where
            (logger.error if failed else logger.warning if unchecked else logger.info)("encoder correction: %s", line.text)
            if failed:
                with self._changed:
                    self._correction_failed = line.text
                    self._changed.notify_all()

    @property
    def correction_failed(self) -> Optional[str]:
        """The ``CL,n,fail,...`` line of the last move: a motor could not be brought to its angle. None: no failure."""
        with self._lock:
            return self._correction_failed

    def wait_stat(self, timeout_s: float) -> Optional[StepperStat]:
        """The next ``STAT`` line (None when none came in time)."""
        with self._changed:
            count = self._stat_count
            self._changed.wait_for(lambda: self._stat_count != count, timeout_s)
            return self._stat if self._stat_count != count else None

    def sync(self, alpha_deg: float, beta_deg: float) -> bool:
        """The real arm stands at (alpha, beta) now. False when no step counter has been read yet."""
        with self._lock:
            stat = self._stat
            if stat is None:
                return False
            self._ref = (stat.pos, (float(alpha_deg), float(beta_deg)))
        try:
            self._send("CL REF")  # the arm may have been turned by hand: AngleServo takes a new encoder reference
        except Exception:  # noqa: BLE001 - the link went away: the next command says so
            logger.exception("CL REF not sent")
        logger.info("steppers synced: counters %s = alpha %.2f, beta %.2f", stat.pos, alpha_deg, beta_deg)
        return True

    def unsync(self) -> None:
        with self._lock:
            self._ref = None

    def angles(self, stat: Optional[StepperStat] = None) -> Optional[tuple[float, float]]:
        """Real (alpha, beta) from the step counters; None before a sync or a first STAT."""
        with self._lock:
            ref = self._ref
            stat = stat if stat is not None else self._stat
        if ref is None or stat is None:
            return None
        (p1, p2), (a0, b0) = ref
        return (
            a0 + self._sign[0] * (stat.pos[0] - p1) / self.steps_per_deg,
            b0 + self._sign[1] * (stat.pos[1] - p2) / self.steps_per_deg,
        )

    def degrees_for(self, motor: int, steps: int) -> float:
        """How far ``steps`` of ``motor`` turn its joint (signed)."""
        return self._sign[motor - 1] * steps / self.steps_per_deg

    def counter_for(self, motor: int, angle_deg: float) -> int:
        """The step counter of ``motor`` at ``angle_deg`` (needs a sync)."""
        with self._lock:
            ref = self._ref
        if ref is None:
            raise StepperDriveError("steppers not synced")
        index = motor - 1
        return ref[0][index] + round(self._sign[index] * (angle_deg - ref[1][index]) * self.steps_per_deg)

    # ------------------------------------------------------------------ #
    # Raw commands (the bench-test GUI's buttons)
    # ------------------------------------------------------------------ #

    def command(self, line: str) -> None:
        if not self.connected or not self._send(line):
            raise StepperDriveError("bench-test firmware not connected")

    def move_steps(self, motor: int, steps: int, speed_sps: float) -> None:
        if steps:
            with self._lock:
                self._correction_failed = None
            self.command(f"ST {motor} MOVE {int(steps)} {_sps(speed_sps)}")

    def run(self, motor: int, speed_sps: float) -> None:
        """Turn continuously (sign = direction) until ``stop``."""
        self.command(f"ST {motor} RUN {int(math.copysign(_sps(abs(speed_sps)), speed_sps))}")

    def stop(self, motor: Optional[int] = None) -> None:
        """Slow down to a stop (one motor, or both)."""
        for m in MOTORS if motor is None else (motor,):
            self.command(f"ST {m} STOP")

    def halt(self) -> None:
        """Stop all three steppers at once (no ramp), the Z stepper too: the firmware's STOP. Never raises."""
        try:
            self._send("STOP")
        except Exception:  # noqa: BLE001 - an emergency stop must not fail on a dead port
            logger.exception("STOP not sent")

    def enable(self, motor: int, on: bool) -> None:
        self.command(f"ST {motor} EN {1 if on else 0}")

    def set_accel(self, motor: int, accel_sps2: float) -> None:
        self.command(f"ST {motor} ACC {max(FIRMWARE_MIN_ACCEL, int(round(accel_sps2)))}")

    def zero(self, motor: int) -> None:
        """Set the step counter to 0 (the sync is dropped: the counters it refers to are gone)."""
        self.command(f"ST {motor} ZERO")
        self.unsync()

    def limit_safety(self, on: bool) -> None:
        self.command(f"LIMSAFE {1 if on else 0}")
        self.limit_safety_on = bool(on)

    def board_reset(self) -> None:
        """The board rebooted (READY): counters back at 0, LIMSAFE on; the sync is gone."""
        self.unsync()
        self.limit_safety_on = True

    # ------------------------------------------------------------------ #
    # Z stepper (Nema17 + A4988, firmware motor 3) and gripper servo
    # ------------------------------------------------------------------ #

    def z_setup(self, raise_dir_high: bool, accel_sps2: float) -> None:
        """The DIR level that raises Z and the Z acceleration (firmware ``ST 3 FWD`` / ``ST 3 ACC``; Z must stand still)."""
        self.command(f"ST {Z_MOTOR} FWD {1 if raise_dir_high else 0}")
        self.set_accel(Z_MOTOR, accel_sps2)

    def z_run(self, speed_sps: float) -> None:
        """Run Z continuously: > 0 raises (toward TOP), < 0 lowers. The firmware stops Z by itself on the switch it runs into
        (``ZSTOP,top|bottom,<pos>``) and refuses to start toward a switch that is pressed (``ERR,zlimit``)."""
        self.command(f"ST {Z_MOTOR} RUN {int(math.copysign(_sps(abs(speed_sps)), speed_sps))}")

    def z_stop(self) -> None:
        """Slow Z down to a stop."""
        self.command(f"ST {Z_MOTOR} STOP")

    def z_halt(self) -> None:
        """Stop Z at once (no ramp)."""
        self.command(f"ST {Z_MOTOR} HALT")

    def servo(self, angle_deg: float) -> None:
        self.command(f"SV {max(0.0, min(180.0, float(angle_deg))):.1f}")

    # ------------------------------------------------------------------ #
    # Joint moves
    # ------------------------------------------------------------------ #

    def move_joints(self, alpha_deg: float, beta_deg: float, speed_deg_s: float) -> MovePlan:
        """Turn both joints to (alpha, beta) together (start and stop at the same time). Needs a sync and a STAT.

        ``MOVE`` is relative, so the step counters must be the real ones: a fresh STAT is read, and after a STOP the motors are
        given a moment to stand still (an old STAT would make the move land beside its target)."""
        stat = self.wait_stat(FRESH_STAT_S) or self.stat
        if stat is None:
            raise StepperDriveError("no STAT from the bench-test firmware yet")
        deadline = time.monotonic() + IDLE_WAIT_S
        while stat.rate != (0, 0) and time.monotonic() < deadline:
            stat = self.wait_stat(FRESH_STAT_S) or stat
        if stat.rate != (0, 0):
            raise StepperDriveError(f"the motors are still turning ({stat.rate[0]}, {stat.rate[1]} steps/s)")
        targets = (self.counter_for(1, alpha_deg), self.counter_for(2, beta_deg))
        deltas = (targets[0] - stat.pos[0], targets[1] - stat.pos[1])
        longest = max(abs(deltas[0]), abs(deltas[1]))
        if longest == 0:
            return MovePlan(targets, deltas, 0.0)
        speed = min(max(speed_deg_s, 0.1), self.max_speed_deg_s) * self.steps_per_deg
        accel = self.accel_deg_s2 * self.steps_per_deg
        for motor, delta in zip(MOTORS, deltas):
            if delta:
                share = abs(delta) / longest
                self.set_accel(motor, accel * share)
        with self._lock:
            self._correction_failed = None
        for motor, delta in zip(MOTORS, deltas):
            if delta:
                share = abs(delta) / longest
                self.command(f"ST {motor} MOVE {int(delta)} {_sps(speed * share)}")
        ramp_s = speed / accel
        duration = longest / speed + ramp_s  # trapezoid (an upper bound for a triangle profile)
        return MovePlan(targets, deltas, duration)

    def wait_done(
        self,
        plan: MovePlan,
        *,
        stop: threading.Event,
        on_stat: Optional[Callable[[StepperStat], None]] = None,
        timeout_s: Optional[float] = None,
    ) -> bool:
        """Follow the counters until both motors are at their target (True), or the move ended early, ``stop`` was set or the
        time ran out (False). ``on_stat`` sees every STAT on the way (the window draws the real arm with it)."""
        limit = timeout_s if timeout_s is not None else plan.duration_s * 2.0 + 3.0 + CORRECTION_S
        started = time.monotonic()
        idle_since: Optional[float] = None
        while not stop.is_set():
            now = time.monotonic()
            if now - started > limit:
                logger.warning("steppers: move not finished after %.1f s", limit)
                return False
            stat = self.wait_stat(0.2)
            if stat is None:
                if not self.connected:
                    return False
                continue
            if on_stat is not None:
                on_stat(stat)
            if self.correction_failed is not None and stat.rate == (0, 0):
                return False
            if stat.pos == plan.targets and stat.rate == (0, 0) and now - started > START_GRACE_S:
                return True
            if stat.rate == (0, 0) and now - started > START_GRACE_S:
                idle_since = idle_since if idle_since is not None else now
                if now - idle_since > STOPPED_SETTLE_S:
                    logger.warning("steppers stopped at %s before the target %s", stat.pos, plan.targets)
                    return False
            else:
                idle_since = None
        return False

    def close(self) -> None:
        for subscription in self._subscriptions:
            subscription.cancel()


def _sps(speed: float) -> int:
    if not math.isfinite(speed):
        return FIRMWARE_MIN_SPS
    return int(min(max(round(speed), FIRMWARE_MIN_SPS), FIRMWARE_MAX_SPS))
