"""Plays the planned arm motion of a chess move on the REAL arm, through the firmware (firmware/src/main.cpp).

The chess session plans a move as a list of ``ArmPose`` frames (``fivebar_app.arm_motion``). ``RealArm.run`` walks that list,
groups consecutive frames by action and does each group on the hardware:

* travel  -> the two steppers (``StepperDrive.move_joints``), in pieces of at most ``TRAVEL_SEGMENT_MM`` along the planned line,
  at ``commander.move_speed_deg_s`` and ``commander.acceleration_deg_s2``;
* descend / ascend -> the Z stepper (Nema17 + A4988, firmware motor 3: ``ST 3 RUN``) until the bottom / top limit switch
  (``pins.limit_bottom`` / ``pins.limit_top``, read from ``STAT``), at ``electrical.z_axis.speed_steps_s``, slowing to
  ``eased_speed_steps_s`` near the end, with a timeout of ``full_travel_ms`` x ``timeout_factor``. The firmware stops Z on the
  switch by itself; the PC chooses the speeds, checks the result and raises the alarms;
* grip / release -> the servo (``SV`` command) at ``grasp.close_deg.<piece>`` / ``grasp.open_deg``, then ``commander.grip_settle_ms``.

The frames published on the bus during the motion come from the real step counters, so the drawing shows the real arm.

The bench-test firmware has no homing and no angle sensor: the joints are known only after a sync (``StepperDrive.sync``, the
buttons of the "Điều khiển thủ công" tab). ``home`` opens the gripper, raises Z to the top switch and brings the joints back to
the rest point. Its limit switches stop the joint steppers by default (LIMSAFE 1, switch 1 -> motor 1): on this robot they are
the Z switches, so ``prepare`` switches that off (the Z stepper always stops on them, LIMSAFE or not).

A failure stops everything (``STOP``) and returns the alarm code the FSM knows (``Z_TIMEOUT``, ``LIMIT_Z``, ``STEP_LOSS``,
``HB_TIMEOUT``, ``SENSOR_FAULT``); ``None`` means done.
"""

from __future__ import annotations

import logging
import math
import time
from typing import Callable, Iterable, Optional

import chess

from desktop_app.core.event_bus import EventBus
from desktop_app.kinematics.five_bar import FiveBarKinematics, KinematicsError
from desktop_app.utils.settings import Settings
from fivebar_app.arm_events import (
    ACTION_ASCEND,
    ACTION_DESCEND,
    ACTION_GRIP,
    ACTION_RELEASE,
    ACTION_REST,
    ACTION_TRAVEL,
    ArmPose,
    StepperStat,
)
from fivebar_app.stepper_drive import StepperDrive, StepperDriveError

logger = logging.getLogger(__name__)

TESTER_LIMIT_PINS = (35, 34)  # LIM_PIN of the bench-test firmware: STAT lim1, lim2
TRAVEL_SEGMENT_MM = 20.0  # a straight travel goes to the motors in pieces of at most this length
STOPPED = "stopped"  # not an alarm: the state was left (Emergency Stop, program off); nothing to report
Z_START_GRACE_S = 0.4  # a Z RUN just sent may still read rate 0 in the first STAT lines
Z_MAX_KICKS = 3  # Z stopped before its switch for no known reason (a noisy switch reading): RUN again this many times

ALARM_Z_TIMEOUT = "Z_TIMEOUT"
ALARM_LIMIT_Z = "LIMIT_Z"
ALARM_STEP_LOSS = "STEP_LOSS"
ALARM_LINK = "HB_TIMEOUT"
ALARM_NO_POSITION = "SENSOR_FAULT"


def grip_angles(board: chess.Board, move: chess.Move, settings: Settings) -> list[float]:
    """The closed servo angle of every grip of ``move``, in the order of ``ArmMotionPlanner.transfers``."""
    close = settings.grasp.close_deg
    pieces: list[chess.PieceType] = []
    if board.is_en_passant(move):
        pieces.append(chess.PAWN)
    elif board.is_capture(move):
        captured = board.piece_at(move.to_square)
        pieces.append(captured.piece_type if captured is not None else chess.PAWN)
    mover = board.piece_at(move.from_square)
    pieces.append(mover.piece_type if mover is not None else chess.PAWN)
    if board.is_castling(move):
        pieces.append(chess.ROOK)
    return [float(getattr(close, chess.piece_symbol(piece).upper())) for piece in pieces]


def _groups(poses: Iterable[ArmPose]) -> list[tuple[str, list[ArmPose]]]:
    """Consecutive frames with the same action, in order (rest frames count as travel)."""
    groups: list[tuple[str, list[ArmPose]]] = []
    for pose in poses:
        action = ACTION_TRAVEL if pose.action == ACTION_REST else pose.action
        if groups and groups[-1][0] == action:
            groups[-1][1].append(pose)
        else:
            groups.append((action, [pose]))
    return groups


def _waypoints(poses: list[ArmPose], segment_mm: float) -> list[ArmPose]:
    points: list[ArmPose] = []
    last = poses[0]
    for pose in poses[1:-1]:
        if math.dist((last.x_mm, last.y_mm), (pose.x_mm, pose.y_mm)) >= segment_mm:
            points.append(pose)
            last = pose
    points.append(poses[-1])
    return points


class RealArm:
    def __init__(self, bus: EventBus, drive: StepperDrive, settings: Settings, kinematics: FiveBarKinematics) -> None:
        self._bus = bus
        self.drive = drive
        self.kinematics = kinematics
        self.z_frac = 0.0
        self.gripping = False
        self.skip_z_homing = False  # "Bỏ qua trục Z": the Z motor is never driven, Z stays at the top in the drawing
        self._uci = ""
        self.configure(settings)

    def configure(self, settings: Settings) -> None:
        """Read the Z, gripper and speed values of ``settings`` (again after the hardware configuration tab applied a draft)."""
        z = settings.electrical.z_axis
        self.z_full_s = (z.full_travel_ms or 5000) / 1000.0
        self.z_timeout_s = self.z_full_s * (z.timeout_factor or 1.5)
        self.z_ease_after_s = self.z_full_s * (z.ease_after_travel_percent or 100) / 100.0
        self.z_speed = float(z.speed_steps_s)
        self.z_eased_speed = float(z.eased_speed_steps_s)
        self.z_home_speed = float(z.home_speed_steps_s)
        # homing raises Z slower than a ZUP: the timeout grows with it
        self.z_home_timeout_s = self.z_full_s * max(z.home_timeout_factor, (z.timeout_factor or 1.5) * self.z_speed / self.z_home_speed)
        self.z_accel = float(z.accel_steps_s2)
        self.z_raise_dir_high = bool(z.raise_dir_high)
        self.z_settle_s = (z.reverse_settle_ms or 0) / 1000.0
        pins = settings.pins
        self.top_index = TESTER_LIMIT_PINS.index(pins.limit_top)
        self.bottom_index = TESTER_LIMIT_PINS.index(pins.limit_bottom)
        self.open_deg = float(settings.grasp.open_deg)
        self.grip_settle_s = (settings.commander.grip_settle_ms or 400) / 1000.0
        self.speed_deg_s = float(settings.commander.move_speed_deg_s or 20.0)
        self.close_default_deg = float(settings.grasp.close_deg.P)
        self.segment_mm = TRAVEL_SEGMENT_MM

    @property
    def ready(self) -> bool:
        """The bench-test firmware is connected and the joints are synced."""
        return self.drive.connected and self.drive.synced

    # ------------------------------------------------------------------ #

    def prepare(self) -> None:
        """Before a motion: the limit switches are Z switches here, they must not stop the steppers; drivers on."""
        self.drive.limit_safety(False)
        self.drive.enable(1, True)
        self.drive.enable(2, True)

    def pose(self, stat: Optional[StepperStat] = None) -> Optional[ArmPose]:
        angles = self.drive.angles(stat)
        if angles is None:
            return None
        try:
            x, y = self.kinematics.fk(*angles)
        except KinematicsError:
            return None
        return ArmPose(angles[0], angles[1], x, y, self.z_frac, self.gripping, ACTION_TRAVEL, self._uci)

    def _publish(self, stat: Optional[StepperStat] = None) -> None:
        pose = self.pose(stat)
        if pose is not None:
            self._bus.publish(pose)

    def _fail(self, alarm: str, why: str) -> str:
        logger.error("real arm: %s (%s)", why, alarm)
        self.drive.halt()
        return alarm

    # ------------------------------------------------------------------ #

    def run(self, poses: list[ArmPose], grips: list[float], stopped: Callable[[], bool], uci: str = "") -> Optional[str]:
        """Play the planned frames on the hardware. None when done, else an alarm code (or ``STOPPED``)."""
        if not poses:
            return None
        if not self.ready:
            return self._fail(ALARM_NO_POSITION if self.drive.connected else ALARM_LINK, "not connected or not synced")
        self._uci = uci
        grip_iter = iter(grips)
        try:
            self.prepare()
            for action, group in _groups(poses):
                if stopped():
                    self.drive.halt()
                    return STOPPED
                if action == ACTION_TRAVEL:
                    result = self._travel(group, stopped)
                elif action in (ACTION_DESCEND, ACTION_ASCEND):
                    if self.skip_z_homing:
                        self.z_frac = 0.0  # Z axis skipped: no Z command, the drawing keeps Z at the top
                        result = None
                    else:
                        result = self._z(action == ACTION_DESCEND, stopped)
                elif action == ACTION_GRIP:
                    result = self._grip(True, next(grip_iter, self.open_deg), stopped)
                elif action == ACTION_RELEASE:
                    result = self._grip(False, self.open_deg, stopped)
                else:
                    result = None
                if result is not None:
                    return result
        except StepperDriveError as exc:
            return self._fail(ALARM_LINK, f"command not sent: {exc}")
        finally:
            self._uci = ""
            if self.skip_z_homing:
                self.z_frac = 0.0
        return None

    def home(self, rest: ArmPose, stopped: Callable[[], bool]) -> Optional[str]:
        """Open the gripper, raise Z to the top switch, bring the joints to ``rest``."""
        if not self.drive.connected:
            return self._fail(ALARM_LINK, "bench-test firmware not connected")
        if not self.drive.synced:
            return self._fail(ALARM_NO_POSITION, "the joints are not synced (Điều khiển thủ công: Đồng bộ)")
        try:
            self.prepare()
            steps = [lambda: self._grip(False, self.open_deg, stopped)]
            if self.skip_z_homing:
                logger.warning("real arm: Z axis skipped (skip_z_homing), Z is taken as already at the top")
                self.z_frac = 0.0
            else:
                steps.append(lambda: self._z(False, stopped, homing=True))
            for step in steps:
                result = step()
                if result is not None:
                    return result
            here = self.pose()
            if here is None:
                return self._fail(ALARM_NO_POSITION, "the synced joint angles are not a pose of the arm")
            return self._travel([here, rest], stopped)
        except StepperDriveError as exc:
            return self._fail(ALARM_LINK, f"command not sent: {exc}")

    # ------------------------------------------------------------------ #

    def _travel(self, group: list[ArmPose], stopped: Callable[[], bool]) -> Optional[str]:
        if self.z_frac > 0.0:
            return self._fail(ALARM_LIMIT_Z, "travel asked with Z not at the top")
        for pose in _waypoints(group, self.segment_mm):
            if stopped():
                self.drive.halt()
                return STOPPED
            plan = self.drive.move_joints(pose.alpha_deg, pose.beta_deg, self.speed_deg_s)
            if plan.duration_s == 0.0:
                continue
            ok = self.drive.wait_done(plan, stop=_Flag(stopped), on_stat=self._publish)
            if not ok:
                if stopped():
                    self.drive.halt()
                    return STOPPED
                if not self.drive.connected:
                    return self._fail(ALARM_LINK, "link lost during a joint move")
                return self._fail(ALARM_STEP_LOSS, f"joints stopped before ({pose.x_mm:.1f}, {pose.y_mm:.1f}) mm")
        self._publish()
        return None

    def _z(self, down: bool, stopped: Callable[[], bool], *, homing: bool = False) -> Optional[str]:
        """Z to the bottom (down) or top limit switch; nothing to do when that switch is actuated already. ``homing``: raise at
        ``home_speed_steps_s`` without easing, with the longer homing timeout."""
        want, other = (self.bottom_index, self.top_index) if down else (self.top_index, self.bottom_index)
        where = "bottom" if down else "top"
        stat = self.drive.stat or self.drive.wait_stat(0.5)
        if stat is None:
            return self._fail(ALARM_LINK, "no STAT from the firmware")
        if stat.z_pos is None:
            return self._fail(ALARM_LINK, "the ESP32 runs the old firmware (Z on an L298, no Z stepper): flash firmware/ again")
        if stat.limit[want] and stat.limit[other]:
            return self._fail(ALARM_LIMIT_Z, "both Z switches read actuated (NC: a broken wire reads as actuated)")
        end = 1.0 if down else 0.0
        if stat.limit[want]:
            self.z_frac = end
            return None
        sign = -1 if down else 1  # "+" steps of motor 3 raise Z
        speed = self.z_home_speed if homing else self.z_speed
        timeout_s = self.z_home_timeout_s if homing else self.z_timeout_s
        if stat.z_rate != 0:  # Z still turns (the other way, or a leftover run): stop it and let it settle first
            self.drive.z_halt()
            if self.z_settle_s:
                time.sleep(self.z_settle_s)
        self.drive.z_setup(self.z_raise_dir_high, self.z_accel)
        self.drive.z_run(sign * speed)
        begin_frac = self.z_frac
        started = kicked = time.monotonic()
        eased = homing
        kicks = 0
        while True:
            if stopped():
                self.drive.halt()
                return STOPPED
            stat = self.drive.wait_stat(0.2)
            now = time.monotonic()
            elapsed = now - started
            if stat is not None:
                if stat.limit[want]:
                    if stat.z_rate != 0:
                        self.drive.z_halt()  # the firmware stops Z on the switch itself; this is only a second line
                    self.z_frac = end
                    self._publish(stat)
                    return None
                if stat.z_rate == 0 and now - kicked > Z_START_GRACE_S:
                    if stat.limit[other]:
                        # never left the switch behind (the firmware said ZSTOP,leave) or came back to it: DIR is the wrong way
                        return self._fail(
                            ALARM_LIMIT_Z,
                            f"Z ran away from the {where} switch (it stopped on the {'top' if down else 'bottom'} one): "
                            "flip electrical.z_axis.raise_dir_high",
                        )
                    if kicks >= Z_MAX_KICKS:
                        return self._fail(ALARM_Z_TIMEOUT, f"Z keeps stopping before the {where} switch")
                    kicks += 1
                    logger.warning("real arm: Z stopped before the %s switch, run again (%d/%d)", where, kicks, Z_MAX_KICKS)
                    self.drive.z_run(sign * (self.z_eased_speed if eased else speed))
                    kicked = now
            if not self.drive.connected:
                return self._fail(ALARM_LINK, "link lost while Z moved")
            if elapsed > timeout_s:
                return self._fail(ALARM_Z_TIMEOUT, f"Z did not reach the {where} switch in {timeout_s:.1f} s")
            if not eased and elapsed > self.z_ease_after_s:
                self.drive.z_run(sign * self.z_eased_speed)  # same direction: the firmware ramps down to the new speed
                eased = True
            share = min(1.0, elapsed / (self.z_full_s * (self.z_speed / speed)))
            self.z_frac = begin_frac + (end - begin_frac) * share
            self._publish(stat)

    def _grip(self, closed: bool, angle: float, stopped: Callable[[], bool]) -> Optional[str]:
        self.drive.servo(angle)
        deadline = time.monotonic() + self.grip_settle_s
        while time.monotonic() < deadline:
            if stopped():
                self.drive.halt()
                return STOPPED
            time.sleep(0.02)
        self.gripping = closed
        self._publish()
        return None


class _Flag:
    """``threading.Event``-like view of a ``stopped()`` callable (what ``StepperDrive.wait_done`` polls)."""

    def __init__(self, stopped: Callable[[], bool]) -> None:
        self._stopped = stopped

    def is_set(self) -> bool:
        return bool(self._stopped())
