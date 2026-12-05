"""Manual control of the (simulated) five-bar arm: send the gripper to a point, a square, the rest point or the bin, jog it in X / Y
or one joint at a time, raise or lower Z, open or close the gripper (pure logic: no Qt, no chess, no serial).

Every motion is planned completely and checked BEFORE the first frame is shown: each sample of the path must be reachable
(inverse kinematics), keep the singularity margin ``motion.singularity_margin_deg`` and, unless the operator switches it off, stay
inside the soft joint limits ``motion.joint_limits``. A refused motion does not move the arm at all and raises
``ManualMoveError`` whose ``code`` is the reason (a ``manual.msg.*`` string id of the GUI).

Like the real robot (the Robot Commander refuses a joint move with Z down), the gripper travels only with Z at the top.

``ManualArm`` plays a planned motion on the Event Bus, one ``ArmPose`` per frame from a worker thread, the same way the chess
session does, so every arm view follows it. It refuses to start while ``allowed()`` is False (the window passes "the program is
off", the state in which the desktop application allows jogging too) and stops on ``stop()`` or an Emergency Stop.

Real steppers: with a ``StepperDrive`` (the bench-test firmware is connected) and ``hardware`` switched on, a planned motion is
also sent to the two motors: a joint move as one move of both motors together, a straight line as short pieces of at most
``HARDWARE_SEGMENT_MM`` (each piece is a joint move, so the gripper stays close to the straight line). The frames on the bus then
come from the real step counters, so the drawing shows where the real arm is. ``motor_move`` / ``motor_run`` are the raw controls
of the bench-test GUI (steps of one motor).

Real Z and gripper (final application): with a ``RealArm`` and ``hardware`` switched on, "Nâng Z" / "Hạ Z" drive the Z stepper (Nema17,
A4988) until the top / bottom limit switch with the speeds and the timeout of ``electrical.z_axis`` (``RealArm._z``), and "Mở kẹp" /
"Đóng kẹp" send the servo to ``grasp.open_deg`` / the chosen close angle (``RealArm._grip``). Z and the gripper need no sync (they
do not depend on the joint angles); ``servo_to`` and ``z_stop`` are the raw servo / Z controls.
"""

from __future__ import annotations

import logging
import math
import threading
import time
from dataclasses import dataclass, replace
from typing import TYPE_CHECKING, Callable, Optional

from desktop_app.core.event_bus import EventBus
from desktop_app.core.ui_requests import EmergencyStopRequest
from desktop_app.kinematics.dimension import BoardGeometry
from desktop_app.kinematics.five_bar import FiveBarKinematics, KinematicsError, Point
from desktop_app.utils.settings import Settings
from fivebar_app.arm_events import (
    ACTION_ASCEND,
    ACTION_DESCEND,
    ACTION_GRIP,
    ACTION_RELEASE,
    ACTION_REST,
    ACTION_TRAVEL,
    MANUAL_TAG,
    ArmPose,
    ManualStatus,
)
from fivebar_app.arm_setup import (
    DEFAULT_FRAME_S,
    DEFAULT_GRIP_S,
    DEFAULT_Z_S,
    MIN_TRAVEL_S,
    REACH_LIMIT,
    REACH_OUT,
    REACH_SINGULAR,
    classify,
    joint_limits_of,
    special_points,
)
from fivebar_app.encoder_rest import EncoderRestError

if TYPE_CHECKING:
    from fivebar_app.arm_events import StepperStat
    from fivebar_app.encoder_rest import EncoderRest
    from fivebar_app.real_arm import RealArm
    from fivebar_app.stepper_drive import StepperDrive

logger = logging.getLogger(__name__)

HARDWARE_SEGMENT_MM = 5.0  # a straight line is sent to the real motors in pieces of at most this length
DEFAULT_MANUAL_SPEED_MM_S = 120.0
DEFAULT_JOINT_SPEED_DEG_S = 45.0
MIN_SPEED = 1.0
MAX_SPEED_MM_S = 1000.0
MAX_JOINT_SPEED_DEG_S = 720.0
CHECK_STEP_MM = 1.0  # the path is checked at least this densely, between the frames too
CHECK_STEP_DEG = 0.5

# Reasons (string ids ``manual.msg.<code>`` in fivebar_app/gui/strings.py).
CODE_NOT_ALLOWED = "not_allowed"
CODE_BUSY = "busy"
CODE_OUT_OF_REACH = "out_of_reach"
CODE_SINGULAR = "singular"
CODE_JOINT_LIMIT = "joint_limit"
CODE_PATH_BLOCKED = "path_blocked"
CODE_Z_DOWN = "z_down"
CODE_BAD_SQUARE = "bad_square"
CODE_BAD_JOINTS = "bad_joints"
CODE_NO_MOVE = "no_move"
CODE_NO_HARDWARE = "no_hardware"  # the bench-test firmware is not connected
CODE_NOT_SYNCED = "not_synced"  # the real arm position is not known yet
MSG_HW_FAILED = "hw_failed"  # the real motors stopped before the target (limit switch, STOP, lost link)
MSG_HW_Z_TIMEOUT = "hw_z_timeout"  # the Z motor did not reach its limit switch in time
MSG_HW_Z_LIMIT = "hw_z_limit"  # both Z switches read actuated (a broken wire) or travel with Z down
MSG_HW_LINK = "no_hardware"
MSG_DONE = "done"
MSG_STOPPED = "stopped"
MSG_MOVING = "moving"

_STATUS_TO_CODE = {REACH_OUT: CODE_OUT_OF_REACH, REACH_SINGULAR: CODE_SINGULAR, REACH_LIMIT: CODE_JOINT_LIMIT}


class ManualMoveError(ValueError):
    """A manual motion is refused; nothing moved. ``code`` is the reason, ``values`` fill the GUI message."""

    def __init__(self, code: str, **values: object) -> None:
        self.code = code
        self.values = {k: (f"{v:.1f}" if isinstance(v, float) else str(v)) for k, v in values.items()}
        super().__init__(f"{code} {self.values}" if self.values else code)


def _smoothstep(t: float) -> float:
    return t * t * (3.0 - 2.0 * t)


# --------------------------------------------------------------------------- #
# The arm model the manual control works on
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class ArmModel:
    """Kinematics, board, special points and the safety limits of one set of dimensions."""

    kinematics: FiveBarKinematics
    geometry: BoardGeometry
    rest_point: Point
    bin_point: Point
    margin_deg: float
    joint_limits: Optional[tuple[float, float, float, float]]

    @classmethod
    def from_settings(cls, settings: Settings) -> "ArmModel":
        kinematics = FiveBarKinematics.from_config(settings)
        geometry = BoardGeometry.from_config(settings)
        rest, bin_point = special_points(settings, kinematics, geometry)
        return cls(
            kinematics=kinematics,
            geometry=geometry,
            rest_point=rest,
            bin_point=bin_point,
            margin_deg=settings.motion.singularity_margin_deg,
            joint_limits=joint_limits_of(settings),
        )

    def pose_at(self, x: float, y: float, z_frac: float, gripping: bool, action: str, tag: str = MANUAL_TAG) -> ArmPose:
        try:
            alpha, beta = self.kinematics.ik(x, y)
        except KinematicsError as exc:
            raise ManualMoveError(CODE_OUT_OF_REACH, x=x, y=y) from exc
        return ArmPose(alpha, beta, x, y, z_frac, gripping, action, tag)

    def rest_pose(self) -> ArmPose:
        return self.pose_at(*self.rest_point, 0.0, False, ACTION_REST, "")


# --------------------------------------------------------------------------- #
# Planning (pure: returns frames, raises ManualMoveError)
# --------------------------------------------------------------------------- #


class ManualPlanner:
    def __init__(
        self,
        model: ArmModel,
        *,
        frame_s: float = DEFAULT_FRAME_S,
        z_s: float = DEFAULT_Z_S,
        grip_s: float = DEFAULT_GRIP_S,
    ) -> None:
        self.model = model
        self.frame_s = frame_s
        self.z_s = z_s
        self.grip_s = grip_s

    # -- checks ----------------------------------------------------------------------------------------------------

    def check_point(self, x: float, y: float, *, check_limits: bool = True) -> tuple[float, float, float]:
        """(alpha, beta, singularity margin) at (x, y), or ManualMoveError with the reason."""
        model = self.model
        reach = classify(model.kinematics, x, y, model.margin_deg, model.joint_limits if check_limits else None)
        if reach.status != "ok":
            raise ManualMoveError(
                _STATUS_TO_CODE[reach.status],
                x=x,
                y=y,
                alpha=reach.alpha_deg,
                beta=reach.beta_deg,
                margin=reach.margin_deg,
                required=model.margin_deg,
            )
        return (reach.alpha_deg, reach.beta_deg, reach.margin_deg)

    def _check_path(self, points: list[Point], check_limits: bool, target: Point) -> None:
        for x, y in points:
            try:
                self.check_point(x, y, check_limits=check_limits)
            except ManualMoveError as exc:
                raise ManualMoveError(
                    CODE_PATH_BLOCKED, x=target[0], y=target[1], at_x=x, at_y=y, reason=exc.code
                ) from exc

    # -- motions ---------------------------------------------------------------------------------------------------

    def line_to(self, start: ArmPose, x: float, y: float, speed_mm_s: float, *, check_limits: bool = True) -> list[ArmPose]:
        """A straight line of the gripper from ``start`` to (x, y), Z at the top."""
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ManualMoveError(CODE_OUT_OF_REACH, x=0.0, y=0.0)
        self.check_point(x, y, check_limits=check_limits)  # the target first: its reason is the clearest message
        if start.z_frac > 0.0:
            raise ManualMoveError(CODE_Z_DOWN)
        begin = (start.x_mm, start.y_mm)
        distance = math.dist(begin, (x, y))
        if distance < 1e-6:
            raise ManualMoveError(CODE_NO_MOVE)
        checks = max(2, math.ceil(distance / CHECK_STEP_MM))
        self._check_path([(begin[0] + (x - begin[0]) * i / checks, begin[1] + (y - begin[1]) * i / checks) for i in range(1, checks + 1)], check_limits, (x, y))
        frames = max(1, round(max(distance / _clamp_speed(speed_mm_s, MAX_SPEED_MM_S), MIN_TRAVEL_S) / self.frame_s))
        poses = []
        for index in range(1, frames + 1):
            t = _smoothstep(index / frames)
            px, py = begin[0] + (x - begin[0]) * t, begin[1] + (y - begin[1]) * t
            poses.append(self.model.pose_at(px, py, 0.0, start.gripping, ACTION_TRAVEL))
        return poses

    def joints_to(self, start: ArmPose, alpha: float, beta: float, speed_deg_s: float, *, check_limits: bool = True) -> list[ArmPose]:
        """Both joints turned together (joint-space interpolation) from ``start`` to (alpha, beta); the gripper path is a curve."""
        kin = self.model.kinematics
        if not (math.isfinite(alpha) and math.isfinite(beta)):
            raise ManualMoveError(CODE_BAD_JOINTS, alpha=0.0, beta=0.0)
        try:
            tx, ty = kin.fk(alpha, beta)
        except KinematicsError as exc:
            raise ManualMoveError(CODE_BAD_JOINTS, alpha=alpha, beta=beta) from exc
        try:
            target_alpha, target_beta = kin.ik(tx, ty)
        except KinematicsError as exc:
            raise ManualMoveError(CODE_BAD_JOINTS, alpha=alpha, beta=beta) from exc
        if abs(target_alpha - alpha) > 1e-3 or abs(target_beta - beta) > 1e-3:
            raise ManualMoveError(CODE_BAD_JOINTS, alpha=alpha, beta=beta)  # an elbows-in pose: not supported
        self.check_point(tx, ty, check_limits=check_limits)
        if start.z_frac > 0.0:
            raise ManualMoveError(CODE_Z_DOWN)
        a0, b0 = start.alpha_deg, start.beta_deg
        span = max(abs(alpha - a0), abs(beta - b0))
        if span < 1e-6:
            raise ManualMoveError(CODE_NO_MOVE)
        checks = max(2, math.ceil(span / CHECK_STEP_DEG))
        path: list[Point] = []
        for i in range(1, checks + 1):
            try:
                path.append(kin.fk(a0 + (alpha - a0) * i / checks, b0 + (beta - b0) * i / checks))
            except KinematicsError as exc:
                raise ManualMoveError(CODE_PATH_BLOCKED, x=tx, y=ty, at_x=math.nan, at_y=math.nan, reason=CODE_BAD_JOINTS) from exc
        self._check_path(path, check_limits, (tx, ty))
        frames = max(1, round(max(span / _clamp_speed(speed_deg_s, MAX_JOINT_SPEED_DEG_S), MIN_TRAVEL_S) / self.frame_s))
        poses = []
        for index in range(1, frames + 1):
            t = _smoothstep(index / frames)
            a, b = a0 + (alpha - a0) * t, b0 + (beta - b0) * t
            px, py = kin.fk(a, b)
            poses.append(ArmPose(a, b, px, py, 0.0, start.gripping, ACTION_TRAVEL, MANUAL_TAG))
        return poses

    def z_to(self, start: ArmPose, down: bool) -> list[ArmPose]:
        """Z all the way down (BOTTOM) or up (TOP) from wherever it is."""
        end = 1.0 if down else 0.0
        if abs(start.z_frac - end) < 1e-9:
            raise ManualMoveError(CODE_NO_MOVE)
        frames = max(1, round(self.z_s * abs(end - start.z_frac) / self.frame_s))
        action = ACTION_DESCEND if down else ACTION_ASCEND
        return [
            ArmPose(start.alpha_deg, start.beta_deg, start.x_mm, start.y_mm, start.z_frac + (end - start.z_frac) * _smoothstep(i / frames), start.gripping, action, MANUAL_TAG)
            for i in range(1, frames + 1)
        ]

    def grip(self, start: ArmPose, closed: bool) -> list[ArmPose]:
        if start.gripping == closed:
            raise ManualMoveError(CODE_NO_MOVE)
        frames = max(1, round(self.grip_s / self.frame_s))
        action = ACTION_GRIP if closed else ACTION_RELEASE
        return [ArmPose(start.alpha_deg, start.beta_deg, start.x_mm, start.y_mm, start.z_frac, closed, action, MANUAL_TAG) for _ in range(frames)]

    def square_point(self, name: str) -> Point:
        try:
            return self.model.geometry.square_center_by_name(name)
        except KinematicsError as exc:
            raise ManualMoveError(CODE_BAD_SQUARE, square=name) from exc


def _clamp_speed(speed: float, maximum: float) -> float:
    if not math.isfinite(speed):
        return MIN_SPEED
    return min(max(speed, MIN_SPEED), maximum)


# --------------------------------------------------------------------------- #
# Playing a motion on the bus
# --------------------------------------------------------------------------- #


class ManualArm:
    """The manual control: plans a motion, then plays it frame by frame on the bus from a worker thread."""

    def __init__(
        self,
        bus: EventBus,
        model: ArmModel,
        *,
        allowed: Callable[[], bool] = lambda: True,
        frame_s: float = DEFAULT_FRAME_S,
        z_s: float = DEFAULT_Z_S,
        grip_s: float = DEFAULT_GRIP_S,
        drive: Optional["StepperDrive"] = None,
        real_arm: Optional["RealArm"] = None,
        busy_elsewhere: Callable[[], bool] = lambda: False,
        encoder: Optional["EncoderRest"] = None,
    ) -> None:
        self._bus = bus
        self._allowed = allowed
        self.drive = drive
        self.real_arm = real_arm
        self.encoder = encoder
        self._busy_elsewhere = busy_elsewhere  # the chess side moves the real arm (hover of the calibration tab)
        self.grip_close_deg = float(real_arm.close_default_deg) if real_arm is not None else 60.0
        self.hardware = False  # send the motions to the real steppers too (only while the drive is connected)
        self._planner = ManualPlanner(model, frame_s=frame_s, z_s=z_s, grip_s=grip_s)
        self._lock = threading.Lock()
        self._last: Optional[ArmPose] = None
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self.speed_mm_s = DEFAULT_MANUAL_SPEED_MM_S
        self.joint_speed_deg_s = DEFAULT_JOINT_SPEED_DEG_S
        self.check_limits = True
        self._subscriptions = [
            bus.subscribe(ArmPose, self._on_pose),
            bus.subscribe(EmergencyStopRequest, lambda _r: self.stop()),
        ]

    # -- state -----------------------------------------------------------------------------------------------------

    @property
    def model(self) -> ArmModel:
        return self._planner.model

    @property
    def planner(self) -> ManualPlanner:
        return self._planner

    @property
    def pose(self) -> ArmPose:
        """Where the arm is: the last frame seen on the bus (a chess move or a manual motion), else the rest pose."""
        with self._lock:
            last = self._last
        return last if last is not None else self.model.rest_pose()

    @property
    def tool_hardware_active(self) -> bool:
        """Z and the gripper go to the real motor / servo: switched on and the bench-test firmware connected (no sync needed)."""
        drive = self.drive
        return self.hardware and self.real_arm is not None and drive is not None and drive.connected

    @property
    def hardware_active(self) -> bool:
        """The motions go to the real steppers: switched on, drive connected and synced."""
        drive = self.drive
        return self.hardware and drive is not None and drive.connected and drive.synced

    def real_pose(self, stat: Optional["StepperStat"] = None) -> Optional[ArmPose]:
        """The arm at the angles of the real step counters (Z and gripper from the last frame); None when unknown or not a pose."""
        drive = self.drive
        angles = drive.angles(stat) if drive is not None else None
        if angles is None:
            return None
        try:
            x, y = self.model.kinematics.fk(*angles)
        except KinematicsError:
            return None
        last = self.pose
        return ArmPose(angles[0], angles[1], x, y, last.z_frac, last.gripping, ACTION_TRAVEL, MANUAL_TAG)

    def sync_hardware(self) -> bool:
        """The real arm stands where the drawing shows it: remember the step counters for this pose."""
        drive = self.drive
        if drive is None or not drive.connected:
            raise ManualMoveError(CODE_NO_HARDWARE)
        if self.busy:
            raise ManualMoveError(CODE_BUSY)
        pose = self.pose
        return drive.sync(pose.alpha_deg, pose.beta_deg)

    def _encoder_ready(self) -> tuple["StepperDrive", "EncoderRest"]:
        self._guard()
        drive, encoder = self.drive, self.encoder
        if drive is None or encoder is None or not drive.connected:
            raise ManualMoveError(CODE_NO_HARDWARE)
        return drive, encoder

    def save_rest_encoder(self) -> tuple[float, float]:
        """The real arm stands at the rest point: remember the encoder angles of it, and sync. Returns the encoder angles."""
        drive, encoder = self._encoder_ready()
        rest = self.model.rest_pose()
        try:
            reading = encoder.save_rest(rest.alpha_deg, rest.beta_deg)
        except EncoderRestError as exc:
            raise ManualMoveError(exc.code) from exc
        except OSError as exc:
            raise ManualMoveError("enc_not_written") from exc
        drive.sync(rest.alpha_deg, rest.beta_deg)
        self._bus.publish(replace(rest, z_frac=self.pose.z_frac, gripping=self.pose.gripping))
        return reading

    def sync_encoder(self) -> bool:
        """Sync at the joint angles the encoders show, and draw the arm there."""
        drive, encoder = self._encoder_ready()
        try:
            alpha, beta = encoder.joints(self.model.joint_limits)
            x, y = self.model.kinematics.fk(alpha, beta)
        except EncoderRestError as exc:
            raise ManualMoveError(exc.code) from exc
        except KinematicsError as exc:
            raise ManualMoveError("enc_outside") from exc
        if not drive.sync(alpha, beta):
            return False
        last = self.pose
        self._bus.publish(ArmPose(alpha, beta, x, y, last.z_frac, last.gripping, ACTION_TRAVEL, MANUAL_TAG))
        return True

    @property
    def busy(self) -> bool:
        thread = self._thread
        return thread is not None and thread.is_alive()

    def _on_pose(self, pose: ArmPose) -> None:
        with self._lock:
            self._last = pose

    def set_model(self, model: ArmModel) -> None:
        """New dimensions: the arm is put back at the new rest point (published, so every view shows it)."""
        if self.busy:
            raise ManualMoveError(CODE_BUSY)
        self._planner = ManualPlanner(model, frame_s=self._planner.frame_s, z_s=self._planner.z_s, grip_s=self._planner.grip_s)
        self._bus.publish(model.rest_pose())

    # -- commands (each raises ManualMoveError when refused; nothing moves then) ------------------------------------

    def _guard(self) -> ArmPose:
        if not self._allowed():
            raise ManualMoveError(CODE_NOT_ALLOWED)
        if self.busy or self._busy_elsewhere():
            raise ManualMoveError(CODE_BUSY)
        if self.hardware_active:
            real = self.real_pose()
            if real is not None:
                return real  # plan from where the real arm is, not from the drawing
        return self.pose

    def go_to(self, x: float, y: float) -> None:
        start = self._guard()
        self._play(self._planner.line_to(start, x, y, self.speed_mm_s, check_limits=self.check_limits), segment_mm=HARDWARE_SEGMENT_MM)

    def jog(self, dx: float, dy: float) -> None:
        start = self._guard()
        self._play(
            self._planner.line_to(start, start.x_mm + dx, start.y_mm + dy, self.speed_mm_s, check_limits=self.check_limits),
            segment_mm=HARDWARE_SEGMENT_MM,
        )

    def go_to_square(self, name: str) -> None:
        self.go_to(*self._planner.square_point(name))

    def go_rest(self) -> None:
        self.go_to(*self.model.rest_point)

    def go_bin(self) -> None:
        self.go_to(*self.model.bin_point)

    def go_joints(self, alpha: float, beta: float) -> None:
        start = self._guard()
        self._play(self._planner.joints_to(start, alpha, beta, self.joint_speed_deg_s, check_limits=self.check_limits))

    def jog_joint(self, axis: str, delta_deg: float) -> None:
        start = self._guard()
        if axis == "alpha":
            self.go_joints(start.alpha_deg + delta_deg, start.beta_deg)
        elif axis == "beta":
            self.go_joints(start.alpha_deg, start.beta_deg + delta_deg)
        else:
            raise ValueError(f"axis must be alpha or beta, got {axis!r}")

    def z(self, down: bool) -> None:
        start = self._guard()
        if self.tool_hardware_active:
            self._run_tool(start, lambda arm, stopped: arm._z(down, stopped), f"Z {'down' if down else 'up'}")
            return
        self._play(self._planner.z_to(start, down))

    def grip(self, closed: bool) -> None:
        start = self._guard()
        if self.tool_hardware_active:
            assert self.real_arm is not None
            angle = self.grip_close_deg if closed else self.real_arm.open_deg
            self._run_tool(start, lambda arm, stopped: arm._grip(closed, angle, stopped), f"gripper {'closed' if closed else 'open'} at {angle:g} deg")
            return
        self._play(self._planner.grip(start, closed))

    def servo_to(self, angle_deg: float) -> None:
        """Raw servo angle (0..180), like the slider of the bench-test GUI; the drawing shows "closed" below the open angle."""
        drive = self._raw_guard()
        if not math.isfinite(angle_deg):
            raise ManualMoveError(CODE_BAD_JOINTS, alpha=0.0, beta=0.0)
        try:
            drive.servo(angle_deg)
        except Exception as exc:  # noqa: BLE001
            raise ManualMoveError(CODE_NO_HARDWARE) from exc
        if self.real_arm is not None:
            closed = angle_deg < self.real_arm.open_deg - 0.5
            self.real_arm.gripping = closed
            pose = self.pose
            self._bus.publish(ArmPose(pose.alpha_deg, pose.beta_deg, pose.x_mm, pose.y_mm, pose.z_frac, closed, ACTION_GRIP if closed else ACTION_RELEASE, MANUAL_TAG))

    def z_stop(self) -> None:
        """Stop the Z stepper at once (always allowed while connected); the A4988 stays on and holds Z where it is."""
        drive = self.drive
        if drive is None or not drive.connected:
            raise ManualMoveError(CODE_NO_HARDWARE)
        self._stop.set()
        try:
            drive.z_halt()
        except Exception as exc:  # noqa: BLE001
            raise ManualMoveError(CODE_NO_HARDWARE) from exc

    def _run_tool(self, start: ArmPose, action: Callable[["RealArm", Callable[[], bool]], Optional[str]], label: str) -> None:
        """Run one Z or gripper action of the RealArm on a worker; the drawing follows ``RealArm.z_frac`` / ``gripping``."""
        arm = self.real_arm
        assert arm is not None
        from fivebar_app.real_arm import ALARM_LIMIT_Z, ALARM_LINK, ALARM_Z_TIMEOUT, STOPPED

        arm.z_frac, arm.gripping = start.z_frac, start.gripping
        self._stop.clear()
        self._bus.publish(ManualStatus(True, MSG_MOVING))
        stopped = lambda: self._stop.is_set() or not self._allowed()  # noqa: E731

        def run() -> None:
            try:
                result = action(arm, stopped)
            except Exception as exc:  # noqa: BLE001 - StepperDriveError or a dead port
                logger.error("manual: %s failed: %s", label, exc)
                self.drive.halt() if self.drive is not None else None
                result = ALARM_LINK
            pose = self.pose
            action_name = ACTION_GRIP if arm.gripping else ACTION_RELEASE
            if arm.z_frac != pose.z_frac:
                action_name = ACTION_DESCEND if arm.z_frac > pose.z_frac else ACTION_ASCEND
            self._bus.publish(ArmPose(pose.alpha_deg, pose.beta_deg, pose.x_mm, pose.y_mm, arm.z_frac, arm.gripping, action_name, MANUAL_TAG))
            if result is None:
                logger.info("manual (real): %s done", label)
                self._bus.publish(ManualStatus(False, MSG_DONE))
            elif result == STOPPED:
                self._bus.publish(ManualStatus(False, MSG_STOPPED, ok=False))
            else:
                message = {ALARM_Z_TIMEOUT: MSG_HW_Z_TIMEOUT, ALARM_LIMIT_Z: MSG_HW_Z_LIMIT}.get(result, MSG_HW_LINK if result == ALARM_LINK else MSG_HW_FAILED)
                logger.warning("manual (real): %s failed: %s", label, result)
                self._bus.publish(ManualStatus(False, message, ok=False))

        self._thread = threading.Thread(target=run, name="manual-tool", daemon=True)
        self._thread.start()

    # -- raw motor commands (like thuphancung/hw_tester_gui.py; no path check, the real counters are followed) -----------

    def _raw_guard(self) -> "StepperDrive":
        drive = self.drive
        if not self._allowed():
            raise ManualMoveError(CODE_NOT_ALLOWED)
        if drive is None or not drive.connected:
            raise ManualMoveError(CODE_NO_HARDWARE)
        if self.busy or self._busy_elsewhere():
            raise ManualMoveError(CODE_BUSY)
        return drive

    def motor_move(self, motor: int, steps: int, speed_sps: float) -> None:
        """Turn one motor by ``steps`` (sign = direction) at ``speed_sps`` steps/s."""
        if steps == 0:
            raise ManualMoveError(CODE_NO_MOVE)
        drive = self._raw_guard()
        self._check_raw_target(drive, motor, steps)
        self._run_hardware(lambda: drive.move_steps(motor, steps, speed_sps))

    def motor_run(self, motor: int, speed_sps: float) -> None:
        """Turn one motor continuously until Dừng (or a soft joint limit when the drive is synced and the check is on)."""
        drive = self._raw_guard()
        self._run_hardware(lambda: drive.run(motor, speed_sps), watch_limits=True)

    def _check_raw_target(self, drive: "StepperDrive", motor: int, steps: int) -> None:
        limits = self.model.joint_limits
        angles = drive.angles()
        if not self.check_limits or limits is None or angles is None:
            return
        index = motor - 1
        target = list(angles)
        target[index] += drive.degrees_for(motor, steps)
        low, high = limits[2 * index], limits[2 * index + 1]
        if not low <= target[index] <= high:
            raise ManualMoveError(CODE_JOINT_LIMIT, x=self.pose.x_mm, y=self.pose.y_mm, alpha=target[0], beta=target[1])

    def stop(self) -> None:
        """Stop where the arm is (the current frame stays); the real motors stop at once."""
        self._stop.set()
        drive = self.drive
        if drive is not None and drive.connected:
            drive.halt()

    def wait(self, timeout_s: Optional[float] = None) -> bool:
        """Block until the current motion ends (tests and scripts); True when the arm is idle."""
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout_s)
        return not self.busy

    def close(self) -> None:
        self.stop()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=2.0)
        for subscription in self._subscriptions:
            subscription.cancel()

    # -- playback --------------------------------------------------------------------------------------------------

    def _play(self, poses: list[ArmPose], *, segment_mm: Optional[float] = None) -> None:
        travel = bool(poses) and all(pose.action == ACTION_TRAVEL for pose in poses)
        if travel and self.hardware_active:
            self._play_hardware(poses, segment_mm)
            return
        self._stop.clear()
        frame_s = self._planner.frame_s
        self._bus.publish(ManualStatus(True, MSG_MOVING))

        def run() -> None:
            for pose in poses:
                if self._stop.is_set() or not self._allowed():
                    logger.info("manual: motion stopped at (%.1f, %.1f)", self.pose.x_mm, self.pose.y_mm)
                    self._bus.publish(ManualStatus(False, MSG_STOPPED, ok=False))
                    return
                self._bus.publish(pose)
                self._stop.wait(frame_s)
            end = poses[-1]
            logger.info("manual: at (%.1f, %.1f) mm, alpha %.2f, beta %.2f", end.x_mm, end.y_mm, end.alpha_deg, end.beta_deg)
            self._bus.publish(ManualStatus(False, MSG_DONE))

        self._thread = threading.Thread(target=run, name="manual-arm", daemon=True)
        self._thread.start()

    # -- the real steppers -----------------------------------------------------------------------------------------

    def _publish_real(self, stat: "StepperStat") -> None:
        pose = self.real_pose(stat)
        if pose is not None and pose != self._last:
            self._bus.publish(pose)

    def _play_hardware(self, poses: list[ArmPose], segment_mm: Optional[float]) -> None:
        """Send the motion to the motors piece by piece; the frames on the bus come from the real counters."""
        drive = self.drive
        assert drive is not None
        waypoints = _waypoints(poses, segment_mm)
        self._stop.clear()
        self._bus.publish(ManualStatus(True, MSG_MOVING))
        speed = self.joint_speed_deg_s

        def run() -> None:
            try:
                for pose in waypoints:
                    if self._stop.is_set() or not self._allowed():
                        drive.halt()
                        self._bus.publish(ManualStatus(False, MSG_STOPPED, ok=False))
                        return
                    plan = drive.move_joints(pose.alpha_deg, pose.beta_deg, speed)
                    if plan.duration_s == 0.0:
                        continue
                    if not drive.wait_done(plan, stop=self._stop, on_stat=self._publish_real):
                        stopped = self._stop.is_set() or not self._allowed()
                        drive.halt()
                        self._bus.publish(ManualStatus(False, MSG_STOPPED if stopped else MSG_HW_FAILED, ok=False))
                        return
            except Exception as exc:  # noqa: BLE001 - StepperDriveError or a dead port: the motors stop, the GUI says why
                logger.error("manual: real steppers failed: %s", exc)
                drive.halt()
                self._bus.publish(ManualStatus(False, MSG_HW_FAILED, ok=False))
                return
            end = self.real_pose() or waypoints[-1]
            self._bus.publish(end)
            logger.info("manual (real): at (%.1f, %.1f) mm, alpha %.2f, beta %.2f", end.x_mm, end.y_mm, end.alpha_deg, end.beta_deg)
            self._bus.publish(ManualStatus(False, MSG_DONE))

        self._thread = threading.Thread(target=run, name="manual-arm-hw", daemon=True)
        self._thread.start()

    def _run_hardware(self, start: Callable[[], None], *, watch_limits: bool = False) -> None:
        """Start a raw motor command, then follow the counters (drawing the real arm) until both motors stand still."""
        drive = self.drive
        assert drive is not None
        self._stop.clear()
        try:
            start()
        except Exception as exc:  # noqa: BLE001
            raise ManualMoveError(CODE_NO_HARDWARE) from exc
        self._bus.publish(ManualStatus(True, MSG_MOVING))
        limits = self.model.joint_limits

        def run() -> None:
            began = time.monotonic()
            idle_since: Optional[float] = None
            while not self._stop.is_set() and drive.connected:
                stat = drive.wait_stat(0.2)
                if stat is None:
                    continue
                self._publish_real(stat)
                angles = drive.angles(stat)
                if watch_limits and self.check_limits and limits is not None and angles is not None:
                    alpha, beta = angles
                    if not (limits[0] <= alpha <= limits[1] and limits[2] <= beta <= limits[3]):
                        drive.halt()
                        logger.warning("manual: motor stopped at the soft joint limit (alpha %.2f, beta %.2f)", alpha, beta)
                        self._bus.publish(ManualStatus(False, CODE_JOINT_LIMIT, (("x", f"{self.pose.x_mm:.1f}"), ("y", f"{self.pose.y_mm:.1f}"), ("alpha", f"{alpha:.1f}"), ("beta", f"{beta:.1f}")), ok=False))
                        return
                now = time.monotonic()
                if stat.rate == (0, 0) and now - began > 0.25:
                    idle_since = idle_since if idle_since is not None else now
                    if now - idle_since > 0.3:
                        break
                else:
                    idle_since = None
            if self._stop.is_set():
                drive.halt()
                self._bus.publish(ManualStatus(False, MSG_STOPPED, ok=False))
            elif drive.correction_failed is not None:
                self._bus.publish(ManualStatus(False, MSG_HW_FAILED, ok=False))
            else:
                self._bus.publish(ManualStatus(False, MSG_DONE))

        self._thread = threading.Thread(target=run, name="manual-motor", daemon=True)
        self._thread.start()


def _waypoints(poses: list[ArmPose], segment_mm: Optional[float]) -> list[ArmPose]:
    """The poses sent to the motors: the last one only (a joint move), or one every ``segment_mm`` along the path."""
    if segment_mm is None or len(poses) < 2:
        return [poses[-1]]
    points: list[ArmPose] = []
    last = poses[0]  # the first frame is next to the start
    for pose in poses[1:-1]:
        if math.dist((last.x_mm, last.y_mm), (pose.x_mm, pose.y_mm)) >= segment_mm:
            points.append(pose)
            last = pose
    points.append(poses[-1])
    return points
