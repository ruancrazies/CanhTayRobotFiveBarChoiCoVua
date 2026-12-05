"""The real arm of the final application: the ESP32 monitor, the two steppers, the Z motor and the gripper servo.

One serial port, one firmware (``firmware/``, the bench-test firmware of ``thuphancung``): the ``Esp32Monitor`` owns the port and
publishes every ``STAT`` line; ``StepperDrive`` sends the joint / Z stepper and servo commands; ``RealArm`` knows how to travel, raise and
lower Z to its limit switches and grip. ``BenchRobot`` adds what the chess game of ``desktop_app`` needs on top of that: it runs the
abstract steps of a ``MoveChain`` (``MoveStep`` / ``ZDownStep`` / ``ZUpStep`` / ``GripStep``, the plan of the Move Planner) on the
hardware, homes the arm to the park position and keeps the firmware set up for this robot:

* the two limit switches of the board are the Z switches (TOP 35, BOTTOM 34), so ``LIMSAFE 0`` is sent whenever the firmware
  (re)starts: otherwise the firmware would stop stepper 1 / 2 whenever the TOP / BOTTOM switch is pressed. The Z stepper
  (A4988, motor 3) gets its raise direction and acceleration (``ST 3 FWD`` / ``ST 3 ACC``) at the same time;
* the firmware has no joint homing: the joint angles are known after a sync (``StepperDrive.sync``). The manual control tab has the
  sync buttons; when it was not done, homing syncs from the encoders if the rest position was saved with them
  (``EncoderRest``), else at the last pose seen on the bus (the park position after start-up).

Every motion returns ``None`` when done, ``STOPPED`` when the caller's ``stopped()`` became true, or an alarm code the FSM knows.
"""

from __future__ import annotations

import logging
import math
import threading
from typing import Callable, Iterable, Optional

from desktop_app.core.event_bus import EventBus
from desktop_app.core.move_planner import GripAction, GripStep, MoveStep, Step, ZDownStep, ZUpStep
from desktop_app.kinematics.five_bar import FiveBarKinematics, KinematicsError
from desktop_app.utils.settings import Settings
from fivebar_app.arm_events import ACTION_REST, ACTION_TRAVEL, ArmPose, Esp32Status, StepperMessage
from fivebar_app.encoder_rest import EncoderRest, EncoderRestError
from fivebar_app.esp32_monitor import Esp32Monitor, Esp32State
from fivebar_app.real_arm import ALARM_LINK, ALARM_NO_POSITION, STOPPED, RealArm
from fivebar_app.manual_control import joint_limits_of
from fivebar_app.stepper_drive import StepperDrive, StepperDriveError

logger = logging.getLogger(__name__)

START_TOLERANCE_MM = 1.0  # the arm farther than this from the first point of a leg: go there first


class BenchRobot:
    def __init__(self, bus: EventBus, settings: Settings, monitor: Optional[Esp32Monitor]) -> None:
        self._bus = bus
        self.settings = settings
        self.monitor = monitor
        self.kinematics = FiveBarKinematics.from_config(settings)
        self.drive: Optional[StepperDrive] = (
            StepperDrive(bus, monitor.send, settings, connected=lambda: monitor.tester) if monitor is not None else None
        )
        self.arm: Optional[RealArm] = RealArm(bus, self.drive, settings, self.kinematics) if self.drive is not None else None
        self.encoder: Optional[EncoderRest] = EncoderRest(bus, self.drive.degrees_for) if self.drive is not None else None
        self._busy = threading.Event()  # a chain, a homing or a hover is running on the hardware
        self._pose_lock = threading.Lock()
        self._last_pose: Optional[ArmPose] = None
        self._subscriptions = [
            bus.subscribe(ArmPose, self._on_pose),
            bus.subscribe(Esp32Status, self._on_status),
            bus.subscribe(StepperMessage, self._on_message),
        ]

    # ------------------------------------------------------------------ #
    # State
    # ------------------------------------------------------------------ #

    @property
    def connected(self) -> bool:
        return self.drive is not None and self.drive.connected

    @property
    def synced(self) -> bool:
        return self.drive is not None and self.drive.synced

    @property
    def busy(self) -> bool:
        return self._busy.is_set()

    @property
    def last_pose(self) -> Optional[ArmPose]:
        with self._pose_lock:
            return self._last_pose

    def why_not_ready(self) -> str:
        """English, for the log: why the arm cannot move now ("" when it can)."""
        if self.monitor is None:
            return "the program was started with --no-esp32"
        if not self.connected:
            status = self.monitor.status
            if status.state in (Esp32State.CONNECTED.value, Esp32State.MISMATCH.value):
                return "the ESP32 runs the old chessrobot firmware: flash firmware/ of this folder"
            return f"the ESP32 is not connected ({status.state}{': ' + status.detail if status.detail else ''})"
        return ""

    def _on_pose(self, pose: ArmPose) -> None:
        with self._pose_lock:
            self._last_pose = pose

    def _on_status(self, status: Esp32Status) -> None:
        if status.state == Esp32State.TESTER.value:
            self._setup_firmware("connected")

    def _on_message(self, message: StepperMessage) -> None:
        if message.text.startswith("READY,") and self.drive is not None:
            self.drive.board_reset()  # counters back at 0: the sync is gone
            if self.arm is not None:
                self.arm.z_frac, self.arm.gripping = 0.0, False
            self._setup_firmware("reset")

    def _setup_firmware(self, why: str) -> None:
        drive = self.drive
        if drive is None:
            return
        z = self.settings.electrical.z_axis
        try:
            drive.limit_safety(False)  # the switches are the Z switches here: they must not stop the joint steppers
            drive.z_setup(z.raise_dir_high, z.accel_steps_s2)
        except StepperDriveError as exc:
            logger.warning("LIMSAFE 0 / Z setup not sent (%s): %s", why, exc)
            return
        logger.info("ESP32 firmware %s: LIMSAFE 0 sent (limit switches are the Z switches), Z raise DIR %s", why, "HIGH" if z.raise_dir_high else "LOW")

    def reconfigure(self, settings: Settings) -> None:
        """New settings (the hardware configuration tab or the Settings tab applied them): kinematics, speeds, Z and servo values."""
        self.settings = settings
        self.kinematics = FiveBarKinematics.from_config(settings)
        if self.drive is not None:
            self.drive.configure(settings)
        if self.arm is not None:
            self.arm.configure(settings)
            self.arm.kinematics = self.kinematics

    def halt(self) -> None:
        if self.drive is not None:
            self.drive.halt()

    def close(self) -> None:
        for subscription in self._subscriptions:
            subscription.cancel()
        if self.encoder is not None:
            self.encoder.close()
        if self.drive is not None:
            self.drive.halt()
            self.drive.close()

    # ------------------------------------------------------------------ #
    # Poses
    # ------------------------------------------------------------------ #

    def park_pose(self) -> ArmPose:
        park = self.settings.layout.park
        alpha, beta = self.kinematics.ik(park.x_mm, park.y_mm)
        return ArmPose(alpha, beta, park.x_mm, park.y_mm, 0.0, False, ACTION_REST, "")

    def ensure_synced(self) -> bool:
        """Sync when the joints are not known yet: from the encoders, else at the last pose seen on the bus (else the park pose).
        False: no STAT yet."""
        drive = self.drive
        if drive is None:
            return False
        if drive.synced:
            return True
        pose = self.last_pose or self.park_pose()
        if drive.stat is None and drive.wait_stat(1.0) is None:
            return False
        if self.encoder is not None and self.encoder.record is not None:
            try:
                alpha, beta = self.encoder.joints(joint_limits_of(self.settings))
                self.kinematics.fk(alpha, beta)  # not a pose of the arm: do not use it
                if drive.sync(alpha, beta):
                    return True
            except (EncoderRestError, KinematicsError) as exc:
                logger.warning("the joints cannot be synced from the encoders: %s", exc)
        ok = drive.sync(pose.alpha_deg, pose.beta_deg)
        if ok:
            logger.warning(
                "the joints were not synced: the real arm is taken to stand where the drawing shows it (alpha %.2f, beta %.2f, "
                "(%.1f, %.1f) mm). Sync in the manual control tab if it does not.",
                pose.alpha_deg, pose.beta_deg, pose.x_mm, pose.y_mm,
            )
        return ok

    def angles(self) -> Optional[tuple[float, float]]:
        return self.drive.angles() if self.drive is not None else None

    # ------------------------------------------------------------------ #
    # Motions (call them from one worker thread; they block)
    # ------------------------------------------------------------------ #

    def home(self, stopped: Callable[[], bool]) -> Optional[str]:
        """Open the gripper, raise Z to the TOP switch, bring the joints to the park position."""
        arm = self.arm
        if arm is None or not self.connected:
            logger.error("homing: %s", self.why_not_ready())
            return ALARM_LINK
        if not self.ensure_synced():
            logger.error("homing: no STAT from the ESP32, the joints cannot be synced")
            return ALARM_NO_POSITION
        self._busy.set()
        try:
            result = arm.home(self.park_pose(), stopped)
        finally:
            self._busy.clear()
        if result is None:
            self._bus.publish(self.park_pose())
        return result

    def run_steps(self, steps: Iterable[Step], stopped: Callable[[], bool], label: str = "") -> Optional[str]:
        """Run the abstract steps of the Move Planner on the hardware (a chain, its park leg, a hover leg)."""
        arm = self.arm
        if arm is None or not self.connected:
            logger.error("%s: %s", label or "motion", self.why_not_ready())
            return ALARM_LINK
        if not self.synced:
            logger.error("%s: the joints are not synced (manual control tab: Đồng bộ, or home first)", label or "motion")
            return ALARM_NO_POSITION
        self._busy.set()
        try:
            arm.prepare()
            arm._uci = label
            for step in steps:
                if stopped():
                    self.halt()
                    return STOPPED
                result = self._run_step(arm, step, stopped)
                if result is not None:
                    return result
            return None
        except StepperDriveError as exc:
            logger.error("%s: command not sent: %s", label or "motion", exc)
            self.halt()
            return ALARM_LINK
        finally:
            arm._uci = ""
            if arm.skip_z_homing:
                arm.z_frac = 0.0
            self._busy.clear()

    def _run_step(self, arm: RealArm, step: Step, stopped: Callable[[], bool]) -> Optional[str]:
        if isinstance(step, MoveStep):
            return arm._travel(self._leg_poses(arm, step), stopped)
        if isinstance(step, (ZDownStep, ZUpStep)):
            if arm.skip_z_homing:
                arm.z_frac = 0.0
                return None
            return arm._z(isinstance(step, ZDownStep), stopped)
        if isinstance(step, GripStep):
            return arm._grip(step.action is GripAction.CLOSE, float(step.angle_deg), stopped)
        logger.warning("unknown step %r skipped", step)
        return None

    def _leg_poses(self, arm: RealArm, step: MoveStep) -> list[ArmPose]:
        """The frames of a straight leg, from where the real arm stands (a first point is added when it is not at the start)."""
        trajectory = step.trajectory
        poses = [
            ArmPose(float(a), float(b), float(x), float(y), 0.0, arm.gripping, ACTION_TRAVEL, arm._uci)
            for (x, y), (a, b) in zip(trajectory.points_xy.tolist(), trajectory.joints_deg.tolist())
        ]
        here = arm.pose()
        if here is not None and poses:
            if math.dist((here.x_mm, here.y_mm), (poses[0].x_mm, poses[0].y_mm)) > START_TOLERANCE_MM:
                logger.info(
                    "leg to %s: the arm stands at (%.1f, %.1f), %.1f mm from the start of the leg: it goes there first",
                    step.target, here.x_mm, here.y_mm, math.dist((here.x_mm, here.y_mm), (poses[0].x_mm, poses[0].y_mm)),
                )
                poses = [here, poses[0], *poses]  # _waypoints never sends the first frame: it is where the arm is
            else:
                poses = [here, *poses[1:]] if len(poses) > 1 else [here, poses[0]]
        return poses

