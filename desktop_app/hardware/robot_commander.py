"""Robot Commander: Move Planner chains to protocol commands, heartbeat, alarms (SPEC 5.3, 6.4, 7.2).

What it does
------------
* Translates a :class:`MoveChain` into commands (:func:`build_plan`): one ``MOVE`` per trajectory
  point, ``WAIT`` to drain the motion queue before every Z move and every ``GRIP``, ``ZDOWN`` /
  ``ZUP`` with their ``done``, ``GRIP`` with a settle time. The plan checks itself: MOVE only with Z
  at TOP, GRIP only with Z at BOTTOM, Z never moves while MOVEs are still queued.
* Refuses a chain with a point outside the joint soft limits before it sends anything (:meth:`RobotCommander._check_joint_limits`):
  the firmware would answer ``error:2`` to that MOVE, with the arm already half way through the chain.
* Sends the commands through the :class:`SerialLink`, waits for every ``ok`` and for every ``done``, and stops at
  the first problem (MOVEs one at a time, see below).
* Sends ``PING`` periodically in its own thread, bypassing the in-flight window so the heartbeat can
  never queue behind a saturated MOVE stream (SPEC 5.3, 10.2).
* Publishes every alarm on the Event Bus as an FSM ``ALARM`` request, BEFORE it releases the thread
  that was waiting on the chain, so when ``execute_chain`` raises the FSM is already in ERROR_RECOVER.

The placeholder guard (SPEC 7.2, "Rules clarified in phase 2")
--------------------------------------------------------------
Through a real serial port the Commander refuses to send a pick-and-place chain (or the park leg)
while ``MovePlanner.placeholders()`` is not empty: grasp angles, reserve slot contents and the
capture/reserve/park layout are [TO CONFIRM]. The refusal comes before any byte is sent.
The in-process loopback transport is not subject to the guard. A transport that does not say it is
simulated counts as real. The operator may explicitly enable the no-load bench mode
(:meth:`enable_bench_mode`): it logs a loud warning, allows single commands one at a time
(:meth:`bench_command`) and STILL refuses every chain, so a full pick-and-place never runs on
placeholder values.

Decisions the SPEC leaves open (reported in the phase 3 summary)
-----------------------------------------------------------------
* Any alarm, or a lost link, makes homing mandatory for the Commander (and a ``RESET`` goes before
  the next ``HOME``). The FSM agrees: every firmware alarm is in ``HOMING_MANDATORY_ALARMS`` (SPEC 5.3, 7.2).
* MOVEs are sent one at a time, each waited for, and a MOVE refused with ``error:3`` is sent again after a
  pause: ``ok`` means "queued", so the in-flight limit (SPEC 5.3) cannot bound the firmware queue, and with
  several MOVEs in flight a refused one could be followed by an accepted one (out of order).
* Every deadline and the PING schedule read an injectable ``clock`` (default ``time.monotonic``).
* A lost serial link is reported to the FSM as ``HB_TIMEOUT``: the ESP32 will have hit its own
  heartbeat timeout, and it is the same consequence (stopped, homing mandatory).
* An alarm code that is not declared triggers an emergency stop at once.
* ``HOME`` leaves the arm where it is (the AS5600 gives the absolute angle), and the planner assumes
  every chain starts at the park position. So before a chain the Commander checks ``POS`` against the
  chain's first point and refuses to start when the arm is somewhere else.
* ``F`` is sent in degrees per second.
* ``HOME`` never enables the drivers (SPEC 5.1), so :meth:`home` sends ``ENABLE`` before it (after ``RESET`` when an
  alarm is latched): RESET, ENABLE, HOME.
* The Commander's own ``DISABLE`` (:meth:`disable_drivers`, also a bench ``DISABLE``) ends every pending wait for
  a ``done``. The firmware cancels the ``done`` of a pending ``WAIT`` and of a ``HOME`` that still had the joints
  to do (SPEC 5.1, "DISABLE rules"), so waiting for them would hang until the timeout. The operation that was
  running stops with :class:`OperationAbortedError`; the Commander is no longer homed. A running ``ZUP`` / ``ZDOWN``
  is NOT cancelled by DISABLE and still sends its ``done``: that one is counted and ignored when it arrives, and
  no new operation starts until it has (``NotReadyError``), so it cannot be taken for the ``done`` of a later
  command. An alarm or a lost link resets that count (the firmware stopped everything).

No Qt and no gui imports here; only ``core.event_bus`` and ``core.fsm`` (for the request type) are
used, and only this module of the ``hardware`` package touches the core.
"""

from __future__ import annotations

import logging
import math
import threading
import time
from collections import deque
from dataclasses import dataclass
from enum import Enum
from typing import Callable, Deque, Optional, Protocol, Union

import numpy as np

from config.protocol_commands import COMMANDS, AlarmCode, CommandName, Completion, ErrorCode, ZState
from desktop_app.core.event_bus import EventBus
from desktop_app.core.fsm import FsmRequest, Trigger
from desktop_app.core.move_planner import GripStep, MoveChain, MoveStep, Step, ZDownStep, ZUpStep
from desktop_app.hardware.firmware_check import FirmwareCheck, verify_firmware
from desktop_app.hardware.protocol import (
    Alarm,
    Command,
    DataLine,
    Done,
    EncodeError,
    ErrorResponse,
    Ok,
    frame,
)
from desktop_app.hardware.serial_link import (
    BadLine,
    Connected,
    Desynced,
    Disconnected,
    LinkDownError,
    LinkError,
    LinkMessage,
    LinkState,
    Reply,
    SerialLink,
    Unsolicited,
)
from desktop_app.kinematics.trajectory import first_joint_limit_violation
from desktop_app.utils.settings import ConfigError, JointLimitsConfig, Settings, get_settings, to_seconds

logger = logging.getLogger(__name__)

_PING = CommandName.PING.value
_WAIT = CommandName.WAIT.value
_POS = CommandName.POS.value
_INFO = CommandName.INFO.value
_MOVE = CommandName.MOVE.value
_JOG = CommandName.JOG.value
_ZUP = CommandName.ZUP.value
_ZDOWN = CommandName.ZDOWN.value
_ZSTOP = CommandName.ZSTOP.value
_GRIP = CommandName.GRIP.value
_HOME = CommandName.HOME.value
_RESET = CommandName.RESET.value
_DISABLE = CommandName.DISABLE.value
_ENABLE = CommandName.ENABLE.value
_ESTOP = CommandName.ESTOP.value
_ACCEL = CommandName.ACCEL.value

JOG_JOINT_AXES = ("alpha", "beta")  # the axes a jog_joint() step may name; Z has its own jog_z()


# --------------------------------------------------------------------------- #
# Errors
# --------------------------------------------------------------------------- #


class CommanderError(RuntimeError):
    """Base class of every Robot Commander error."""


class GuardRefusedError(CommanderError):
    """A chain was refused because the planner still holds placeholders and the port is real."""

    def __init__(self, message: str, placeholders: tuple[str, ...]) -> None:
        super().__init__(message)
        self.placeholders = placeholders


class BenchModeError(CommanderError):
    """Bench mode is off (for a bench command) or on (for a chain, which it never runs)."""


class NotReadyError(CommanderError):
    """The Commander cannot start the operation: link down, homing required, arm not at the start point."""


class NotAtStartError(NotReadyError):
    """The arm is not where the chain starts (the park position)."""


class OperationAbortedError(CommanderError):
    """The operation was ended by the Commander's own DISABLE (:meth:`RobotCommander.disable_drivers`).

    Not an alarm: DISABLE is a command, so the FSM is not told. The Commander is no longer homed.
    """


class JointLimitError(CommanderError):
    """A point of the chain is outside the joint soft limits. Raised before the first command of the chain is sent."""


class PlanError(CommanderError):
    """A chain cannot be turned into a safe command sequence. A bug in the caller or the planner."""


class RobotAlarmError(CommanderError):
    """An alarm (or a lost link) stopped the operation. The FSM has already been told."""

    def __init__(self, code: str, detail: str = "") -> None:
        super().__init__(f"alarm {code}" + (f": {detail}" if detail else ""))
        self.code = code
        self.detail = detail


class CommandFailedError(CommanderError):
    """The ESP32 answered a command with ``error:<code>``."""

    def __init__(self, command: Command, code: ErrorCode) -> None:
        super().__init__(f"{command.encode()} was refused with error:{int(code)} ({code.name})")
        self.command = command
        self.code = code


class ReplyTimeoutError(CommanderError):
    """The ESP32 did not answer in time."""


class HomingFailedError(CommanderError):
    """HOME said ``done`` but ``POS`` shows Z is not at TOP: the Commander is NOT homed (and has sent an ESTOP)."""


# --------------------------------------------------------------------------- #
# Settings
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class CommanderSettings:
    """Every value here is a setting, not a constant, and none has a default: :meth:`from_settings` reads the
    ``commander`` section of config/settings.yaml and refuses while a value there is still null (not decided)."""

    move_speed_deg_s: float  # F of every MOVE ([TO CONFIRM])
    ping_interval_s: float  # must be well below the firmware heartbeat threshold ([TO CONFIRM])
    reply_timeout_s: float  # how long an ``ok`` may take
    done_timeout_s: float  # how long a ``done`` may take (HOME, ZUP, ZDOWN, WAIT): above the Z timeout
    grip_settle_s: float  # the servo gives no feedback: wait this long after a GRIP ([TO CONFIRM])
    start_tolerance_deg: float  # how far the arm may be from the chain's first point (AS5600 is about +/-1 deg)
    send_timeout_s: float  # how long a send may wait for a free in-flight slot
    queue_retry_s: float  # pause before a MOVE refused with error:3 (queue full) is sent again
    queue_full_timeout_s: float  # give up (and stop the chain) when the queue stays full this long
    acceleration: Optional[float] = None  # ACCEL S= sent before each chain, if set ([TO CONFIRM])
    jog_speed_deg_s: Optional[float] = None  # F of a manual jog step; None = jogging is refused ([TO CONFIRM])

    def __post_init__(self) -> None:
        for name in (
            "move_speed_deg_s",
            "ping_interval_s",
            "reply_timeout_s",
            "done_timeout_s",
            "start_tolerance_deg",
            "send_timeout_s",
            "queue_retry_s",
            "queue_full_timeout_s",
        ):
            value = getattr(self, name)
            if not value > 0:
                raise ValueError(f"{name} must be > 0, got {value!r}")
        if self.grip_settle_s < 0:
            raise ValueError("grip_settle_s must be >= 0")
        if self.acceleration is not None and not self.acceleration > 0:
            raise ValueError("acceleration must be > 0 or None")
        if self.jog_speed_deg_s is not None and not self.jog_speed_deg_s > 0:
            raise ValueError("jog_speed_deg_s must be > 0 or None")

    @classmethod
    def from_settings(cls, config: Optional[Settings] = None) -> "CommanderSettings":
        """The ``commander`` section of settings.yaml, in seconds.

        Raises:
            ConfigError: a value the Commander needs is still null there (the owner has not decided it yet).
        """
        cfg = (config if config is not None else get_settings()).commander
        if unset := cfg.unset():
            raise ConfigError(f"the Robot Commander needs a value for {', '.join(unset)} in config/settings.yaml (they are null)")
        assert cfg.move_speed_deg_s is not None and cfg.ping_interval_ms is not None and cfg.grip_settle_ms is not None
        assert cfg.start_tolerance_deg is not None and cfg.reply_timeout_ms is not None and cfg.done_timeout_ms is not None
        assert cfg.send_timeout_ms is not None and cfg.queue_retry_ms is not None and cfg.queue_full_timeout_ms is not None
        return cls(
            move_speed_deg_s=cfg.move_speed_deg_s,
            ping_interval_s=to_seconds(cfg.ping_interval_ms),
            reply_timeout_s=to_seconds(cfg.reply_timeout_ms),
            done_timeout_s=to_seconds(cfg.done_timeout_ms),
            grip_settle_s=to_seconds(cfg.grip_settle_ms),
            start_tolerance_deg=cfg.start_tolerance_deg,
            send_timeout_s=to_seconds(cfg.send_timeout_ms),
            queue_retry_s=to_seconds(cfg.queue_retry_ms),
            queue_full_timeout_s=to_seconds(cfg.queue_full_timeout_ms),
            acceleration=cfg.acceleration_deg_s2,
            jog_speed_deg_s=cfg.jog_speed_deg_s,
        )


class PlaceholderSource(Protocol):
    """What the guard needs from the Move Planner."""

    def placeholders(self) -> tuple[str, ...]: ...


# --------------------------------------------------------------------------- #
# The plan: a chain as protocol commands
# --------------------------------------------------------------------------- #


class PlanKind(str, Enum):
    MOVE = "move"  # streamed, acknowledged by ok only
    DRAIN = "drain"  # WAIT: ok, then done once the motion queue is empty
    Z = "z"  # ZUP / ZDOWN: ok, then done
    GRIP = "grip"  # ok, then the servo settle time


@dataclass(frozen=True)
class PlanItem:
    kind: PlanKind
    command: Command


def build_plan(chain: MoveChain, settings: CommanderSettings) -> tuple[PlanItem, ...]:
    """The commands of a whole chain: its transfers, then nothing else (the park leg is separate).

    Raises:
        PlanError: the steps break a rule of the sequence (SPEC 6.4).
    """
    return _plan_steps(chain.steps, settings)


def build_park_plan(chain: MoveChain, settings: CommanderSettings) -> tuple[PlanItem, ...]:
    """The commands of the return trip from the last drop point to the park position."""
    return _plan_steps((chain.park_leg,), settings)


def chain_start_joints(chain: MoveChain) -> tuple[float, float]:
    """The joint angles of the first point of the chain: where the planner assumes the arm is."""
    return _first_point(chain.steps[0] if chain.steps else chain.park_leg)


def park_start_joints(chain: MoveChain) -> tuple[float, float]:
    return _first_point(chain.park_leg)


def _first_point(step: Step) -> tuple[float, float]:
    if not isinstance(step, MoveStep):
        raise PlanError(f"a chain must start with a MoveStep, got {type(step).__name__}")
    alpha, beta = step.trajectory.joints_deg[0]
    return float(alpha), float(beta)


def _plan_steps(steps: tuple[Step, ...], settings: CommanderSettings) -> tuple[PlanItem, ...]:
    items: list[PlanItem] = []
    z_down = False
    moves_pending = False

    def drain() -> None:
        nonlocal moves_pending
        if moves_pending:
            items.append(PlanItem(PlanKind.DRAIN, Command(_WAIT, {})))
            moves_pending = False

    for step in steps:
        if isinstance(step, MoveStep):
            if z_down:
                raise PlanError("MOVE with Z not at TOP")
            # Point 0 is where the arm already is (the end of the previous leg, or the checked start).
            for alpha, beta in step.trajectory.joints_deg[1:]:
                command = Command(_MOVE, {"A": float(alpha), "B": float(beta), "F": settings.move_speed_deg_s})
                items.append(PlanItem(PlanKind.MOVE, command))
                moves_pending = True
        elif isinstance(step, ZDownStep):
            if z_down:
                raise PlanError("ZDOWN with Z already down")
            drain()  # Z must never move while the joints still do
            items.append(PlanItem(PlanKind.Z, Command(_ZDOWN, {})))
            z_down = True
        elif isinstance(step, ZUpStep):
            if not z_down:
                raise PlanError("ZUP with Z already at TOP")
            items.append(PlanItem(PlanKind.Z, Command(_ZUP, {})))
            z_down = False
        elif isinstance(step, GripStep):
            if not z_down:
                raise PlanError("GRIP with Z not at BOTTOM")
            items.append(PlanItem(PlanKind.GRIP, Command(_GRIP, {"S": float(step.angle_deg)})))
        else:
            raise PlanError(f"unknown step {step!r}")
    if z_down:
        raise PlanError("the chain ends with Z down")
    drain()
    _encode_every_command(items)
    return tuple(items)


def _encode_every_command(items: list[PlanItem]) -> None:
    """Encode (and frame) EVERY command of the plan now, before the first one is sent.

    A command that cannot be written (a NaN or an angle outside its declared range, from a bad trajectory or a bad setting) would
    otherwise show up in the middle of the chain, when the link refuses it: with Z possibly already down, a piece in the gripper
    and the commands before it already carried out. Found here, nothing has been sent and nothing has moved.
    """
    longest = get_settings().serial.max_line_bytes  # the firmware's limit: a longer line is dropped there, mid-chain
    for number, item in enumerate(items, start=1):
        try:
            wire = frame(item.command.encode()).encode("ascii")
            if len(wire) > longest:
                raise EncodeError(f"the line is {len(wire)} bytes, the limit is {longest}")
        except (EncodeError, ValueError) as exc:
            raise PlanError(f"command {number} of {len(items)} ({item.kind.name}: {item.command.name}) cannot be encoded: {exc}") from exc


# --------------------------------------------------------------------------- #
# Alarms to the FSM
# --------------------------------------------------------------------------- #


def publish_alarm(bus: EventBus, code: str) -> None:
    """Tell the FSM about an alarm: a request with the ALARM trigger (the FSM decides what follows)."""
    bus.publish(FsmRequest(Trigger.ALARM, {"alarm": code}))


# --------------------------------------------------------------------------- #
# The commander
# --------------------------------------------------------------------------- #


@dataclass(eq=False)
class _Request:
    """One command sent and not yet fully answered."""

    command: Command
    wants_done: bool
    acknowledged: bool = False
    finished: bool = False  # the done arrived (or it never needed one)
    error: Optional[ErrorCode] = None
    data: Optional[DataLine] = None
    dead: bool = False  # our own DISABLE ended the operation that sent it: its done is not waited for any more
    done_cancelled: bool = False  # our own ZSTOP cancelled the done of this ZUP / ZDOWN: none will come, so none is owed

    @property
    def answered(self) -> bool:
        return self.acknowledged or self.error is not None


class RobotCommander:
    """Drives the robot through a :class:`SerialLink`. One operation at a time; alarms and PING any time."""

    def __init__(
        self,
        link: SerialLink,
        planner: PlaceholderSource,
        settings: CommanderSettings,
        bus: Optional[EventBus] = None,
        clock: Callable[[], float] = time.monotonic,
        joint_limits: Optional[JointLimitsConfig] = None,
    ) -> None:
        self._joint_limits = joint_limits if joint_limits is not None else get_settings().motion.joint_limits
        self._jog_max_step_deg = get_settings().motion.jog_max_step_deg  # the firmware's cap of one JOG (error:2 above it)
        self._clock = clock  # every deadline and the heartbeat schedule read it; tests inject a manual clock
        shared = get_settings()
        self._join_timeout_s = to_seconds(shared.timeouts.thread_join_ms)  # how long stop() waits for the PING thread
        self._clock_poll_s = to_seconds(shared.commander.clock_poll_ms)  # waits wake this often to re-read the clock
        servo = shared.electrical.servo
        self._servo_range_deg = (servo.angle_min_deg, servo.angle_max_deg)  # what the firmware accepts for GRIP S (else error:2)
        self._link = link
        self._planner = planner
        self._settings = settings
        self._bus = bus
        self._cond = threading.Condition()
        self._op_lock = threading.Lock()
        self._requests: dict[int, _Request] = {}
        self._done_fifo: Deque[_Request] = deque()
        self._epoch = 0  # bumped by every alarm and by our own DISABLE: an operation that started earlier must stop
        self._last_alarm: Optional[RobotAlarmError] = None
        self._stop_cause: Optional[CommanderError] = None  # what the last epoch bump was: an alarm or our DISABLE
        self._stale_z_dones = 0  # dones still owed by a ZUP / ZDOWN that DISABLE did not cancel: ignore them
        self._homed = False
        self._homing = False  # a HOME is in flight: a SENSOR_FAULT now stops the firmware (and this HOME), as when homed
        # True from the start: the firmware may still be latched in an ESTOP / alarm from an earlier run of the program, and then
        # ENABLE is error:5 and home() would raise before it ever sent RESET. RESET is harmless when nothing is latched.
        self._needs_reset = True
        self._bench = False
        self._comms_dead = False
        self._ping_thread: Optional[threading.Thread] = None
        self._ping_stop = threading.Event()
        self._started = False
        self.firmware: Optional[FirmwareCheck] = None  # the last check_firmware() result
        self.alarms_published: list[str] = []

    # ------------------------------------------------------------------ #
    # Read-only view
    # ------------------------------------------------------------------ #

    @property
    def homed(self) -> bool:
        return self._homed

    @property
    def needs_homing(self) -> bool:
        return not self._homed

    @property
    def bench_mode(self) -> bool:
        return self._bench

    @property
    def last_alarm(self) -> Optional[RobotAlarmError]:
        return self._last_alarm

    @property
    def settings(self) -> CommanderSettings:
        return self._settings

    # ------------------------------------------------------------------ #
    # Lifecycle
    # ------------------------------------------------------------------ #

    def start(self) -> None:
        """Listen to the link and start sending PING. The link itself is started by its owner."""
        if self._started:
            raise CommanderError("the commander is already started")
        self._started = True
        self._link.add_listener(self._on_message)
        self._ping_stop.clear()
        self._ping_thread = threading.Thread(target=self._ping_loop, name="commander-ping", daemon=True)
        self._ping_thread.start()

    def stop(self) -> None:
        self._ping_stop.set()
        thread = self._ping_thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=self._join_timeout_s)
        self._ping_thread = None
        if self._started:
            self._link.remove_listener(self._on_message)
            self._started = False
        with self._cond:
            self._cond.notify_all()

    def __enter__(self) -> "RobotCommander":
        self.start()
        return self

    def __exit__(self, *_exc: object) -> None:
        self.stop()

    # ------------------------------------------------------------------ #
    # Guard and bench mode
    # ------------------------------------------------------------------ #

    def enable_bench_mode(self, *, confirm_no_load: bool) -> None:
        """Allow single commands on a real port while placeholders remain. Never runs a chain.

        ``confirm_no_load`` must be passed as True: the operator states that the arm carries no load,
        the links are disconnected or the arm is in a safe position, and no piece is on the board
        (SPEC 14, step 1).
        """
        if confirm_no_load is not True:
            raise BenchModeError("bench mode needs confirm_no_load=True (no load, no pieces, arm in a safe position)")
        self._bench = True
        logger.warning(
            "!!! BENCH MODE ENABLED: no-load bench commands are allowed through the real serial port. "
            "NO PICK-AND-PLACE CHAIN WILL BE RUN. Placeholders still open: %s !!!",
            ", ".join(self._planner.placeholders()) or "none",
        )

    def disable_bench_mode(self) -> None:
        if self._bench:
            logger.warning("bench mode disabled")
        self._bench = False

    def _guard_chain(self, what: str) -> None:
        """Refuse a pick-and-place chain on a real port while placeholders remain (loopback is exempt)."""
        if self._link.transport.is_simulated:
            return
        found = tuple(self._planner.placeholders())
        if not found:
            return
        if self._bench:
            logger.warning(
                "!!! BENCH MODE: %s refused. A full pick-and-place chain is NEVER run in bench mode "
                "(placeholders: %s) !!!", what, ", ".join(found),
            )
            raise BenchModeError(
                f"{what} refused: bench mode never runs a pick-and-place chain (placeholders: {', '.join(found)})"
            )
        logger.error("%s refused on a real serial port: still placeholders: %s", what, ", ".join(found))
        raise GuardRefusedError(
            f"{what} refused: the real serial port is not allowed to run a pick-and-place chain while "
            f"these are still placeholders: {', '.join(found)}",
            found,
        )

    # ------------------------------------------------------------------ #
    # Operations
    # ------------------------------------------------------------------ #

    def execute_chain(self, chain: MoveChain) -> None:
        """Run the pick-and-place chain of one engine move (FSM state ROBOT_EXEC).

        Raises:
            GuardRefusedError / BenchModeError: the placeholder guard (nothing was sent).
            NotReadyError: link down, homing required, or the arm is not at the start point.
            RobotAlarmError: an alarm or a lost link stopped the chain (the FSM was told).
            CommandFailedError / ReplyTimeoutError: the ESP32 refused or did not answer a command.
        """
        self._guard_chain("the pick-and-place chain")
        plan = build_plan(chain, self._settings)
        self._check_joint_limits(chain.steps, f"chain {chain.move_uci}")
        self._run(plan, chain_start_joints(chain), f"chain {chain.move_uci}")

    def park(self, chain: MoveChain) -> None:
        """Return the arm to the park position (FSM state VERIFY). Guarded like a chain."""
        self._guard_chain("the park leg")
        plan = build_park_plan(chain, self._settings)
        self._check_joint_limits((chain.park_leg,), f"park after {chain.move_uci}")
        self._run(plan, park_start_joints(chain), f"park after {chain.move_uci}", accelerate=False)

    def _check_joint_limits(self, steps: tuple[Step, ...], label: str) -> None:
        """Every point of every leg against the joint soft limits, BEFORE the first command is sent.

        The firmware answers a MOVE outside ``motion.joint_limits`` with ``error:2``. Found out at the MOVE, the arm has already
        carried out everything before it and the chain stops half way. So a chain with a point outside is refused here, with
        nothing sent and nothing changed (no alarm, the homing stays). The first point of a leg is checked too, although it is
        never sent: it is where the previous leg ends, and the start check compares the arm with it.

        Raises:
            JointLimitError: a point is outside the limits. Not raised while the limits are not configured (null).
        """
        for step in steps:
            if not isinstance(step, MoveStep):
                continue
            violation = first_joint_limit_violation(step.trajectory.joints_deg, self._joint_limits)
            if violation is not None:
                message = (
                    f"{label}: the MOVE to {step.target} (point {violation.index} of {len(step.trajectory)}) needs "
                    f"{violation.reason}; nothing was sent"
                )
                logger.error("%s", message)
                raise JointLimitError(message)

    def hover(self, leg: MoveStep, label: str) -> DataLine:
        """Take the arm along one straight leg with Z at TOP and no piece: the Maintenance and Calibration tabs take the gripper
        over a square to measure its offset (SPEC 6.5), or back to the park point.

        The leg is the planner's (``MovePlanner.plan_hover``), so it was checked point by point already; the Commander checks the
        joint limits again before it sends anything and then runs it like the first leg of a chain, at ``move_speed_deg_s``: the
        homed arm, the link up, Z at TOP and the arm standing at the first point of the leg (``start_tolerance_deg``, commanded and
        AS5600 angle alike). It moves nothing a placeholder describes (no pick, no drop), so unlike a chain it is not held back by
        the placeholder guard; it is the operator's tool for measuring the board those placeholders are waiting for.

        Returns:
            The ``POS`` data line after the move.

        Raises:
            JointLimitError: a point is outside the joint limits (nothing was sent).
            NotReadyError / NotAtStartError: link down, homing required, Z not at TOP, or the arm is not at the start of the leg.
            RobotAlarmError / CommandFailedError / ReplyTimeoutError: as for a chain.
        """
        plan = _plan_steps((leg,), self._settings)
        self._check_joint_limits((leg,), label)
        self._run(plan, _first_point(leg), label)
        return self.position()

    def home(self) -> None:
        """Homing (FSM state HOMING): RESET first when an alarm is latched, then HOME and its ``done``, then a ``POS`` that must say Z=TOP.

        Allowed through a real port even with placeholders: it moves nothing the placeholders describe.
        """
        with self._op_lock:
            epoch = self._begin()
            if self._needs_reset:
                self._finish(self._submit(Command(_RESET, {}), epoch=epoch), epoch)
                self._needs_reset = False
            # HOME never enables the drivers (SPEC 5.1) and a HOME that moves the joints is error:6 while they are
            # disabled, so the PC enables them first. ENABLE is idempotent, and it comes after RESET (error:5 before).
            self._finish(self._submit(Command(_ENABLE, {}), epoch=epoch), epoch)
            with self._cond:
                self._homing = True
            try:
                self._finish(self._submit(Command(_HOME, {}), epoch=epoch), epoch)
            finally:
                with self._cond:
                    self._homing = False
            # A done is not proof: it may be a stale one, or Z may have moved since. Look at Z before believing in the homing.
            data = self._finish(self._submit(Command(_POS, {}), epoch=epoch), epoch).data
            assert data is not None
            if data.fields["Z"] != ZState.TOP.value:
                logger.error("HOME was done but Z is %s, not at the top: emergency stop, not homed", data.fields["Z"])
                self._best_effort_estop()
                raise HomingFailedError(f"HOME was acknowledged with done but Z is {data.fields['Z']}, not at the top")
            with self._cond:  # an alarm that came meanwhile (the epoch moved) wins: never mark a homing that an alarm has just cancelled
                if (alarm := self._alarm_since(epoch)) is not None:
                    raise alarm
                self._homed = True
            logger.info("homed")

    def position(self) -> DataLine:
        """The ``POS`` data line (A, B, SA, SB, NA, NB, Z)."""
        with self._op_lock:
            epoch = self._begin()
            data = self._finish(self._submit(Command(_POS, {}), epoch=epoch), epoch).data
            assert data is not None
            return data

    def info(self) -> DataLine:
        """The ``INFO`` data line (FW, PROTO). INFO is accepted in every state, ESTOP included."""
        with self._op_lock:
            epoch = self._begin()
            data = self._finish(self._submit(Command(_INFO, {}), epoch=epoch), epoch).data
            assert data is not None
            return data

    def check_firmware(self, expected_firmware: str) -> FirmwareCheck:
        """Ask ``INFO`` and compare it with ``expected_firmware`` and ``PROTOCOL_VERSION``; the result is kept in ``firmware``."""
        check = verify_firmware(self.info(), expected_firmware)
        self.firmware = check
        if check.ok:
            logger.info("%s", check.describe())
        else:
            logger.error("the firmware does not match the configuration: %s", check.describe())
        return check

    def jog_joint(self, axis: str, delta_deg: float) -> DataLine:
        """Turn one joint by ``delta_deg`` (relative): the Manual and Maintenance tabs' jog, only with the FSM idle.

        **Not homed** (the independent manual control): one ``JOG`` (SPEC 5.1), which needs neither homing nor the AS5600 sensors.
        The step must be at most ``motion.jog_max_step_deg`` and Z must be at TOP; the soft limits are NOT checked, because before
        homing the angles are counted from power-up and say nothing about where the arm really is. The operator watches the arm.

        **Homed**: the checks a chain gets. A chain is checked point by point before it is sent; a jog is one MOVE, checked here
        before it is sent:

        * homed, with the link up, and Z at TOP (the Z-joint interlock; the firmware refuses it too);
        * the commanded angle and the AS5600 angle of each joint agree within ``start_tolerance_deg`` (a joint that lost steps is
          not jogged from where the PC thinks it is);
        * ``motion.joint_limits`` are configured and the target is inside them (inclusive). Unlike a chain, a jog with the limits
          null is refused: there is no planner behind it to have checked the point;
        * ``commander.jog_speed_deg_s`` is set (``F`` of the MOVE).

        Nothing is sent when a check fails. The arm is left where the jog put it; the next chain starts with the start check
        (``NotAtStartError``), so the operator jogs it back to the park point or homes it again.

        Returns:
            The ``POS`` data line after the move.

        Raises:
            CommanderError: unknown axis, zero or non-finite step, or no jog speed.
            NotReadyError: link down, homing required, Z not at TOP, or an angle that disagrees with its sensor.
            JointLimitError: the limits are null, or the target is outside them.
            CommandFailedError / ReplyTimeoutError / RobotAlarmError: as for a chain.
        """
        if axis not in JOG_JOINT_AXES:
            raise CommanderError(f"unknown jog axis {axis!r}: {', '.join(JOG_JOINT_AXES)}")
        if isinstance(delta_deg, bool) or not isinstance(delta_deg, (int, float)) or not math.isfinite(delta_deg) or delta_deg == 0:
            raise CommanderError(f"a jog step must be a finite number of degrees other than 0, got {delta_deg!r}")
        step = float(delta_deg)
        label = f"jog {axis} by {delta_deg:+g} deg"
        with self._cond:
            homed = self._homed
        if not homed:
            return self._jog_unhomed(label, (step, 0.0) if axis == "alpha" else (0.0, step))

        def target(alpha: float, beta: float) -> tuple[float, float]:
            return (alpha + step, beta) if axis == "alpha" else (alpha, beta + step)

        return self._move_joints(label, target)

    def _jog_unhomed(self, label: str, steps: tuple[float, float]) -> DataLine:
        """One ``JOG`` of the independent manual control: no homing, no sensor, no soft limit; a capped step with Z at TOP."""
        speed = self._settings.jog_speed_deg_s
        if speed is None:
            raise CommanderError("jogging is refused: commander.jog_speed_deg_s is null in config/settings.yaml (not decided yet)")
        cap = self._jog_max_step_deg
        if cap is None:
            raise CommanderError("jogging without homing is refused: motion.jog_max_step_deg is null in config/settings.yaml")
        if any(abs(step) > cap for step in steps):
            raise JointLimitError(f"{label}: a step above motion.jog_max_step_deg ({cap:g} deg) is refused; nothing was sent")
        with self._op_lock:
            epoch = self._begin()
            try:
                self._finish(self._submit(Command(_WAIT, {}), epoch=epoch), epoch)
                data = self._finish(self._submit(Command(_POS, {}), epoch=epoch), epoch).data
                assert data is not None
                if data.fields["Z"] != ZState.TOP.value:
                    raise NotReadyError(f"Z is {data.fields['Z']}, not at the top: the joints are not jogged until Z is up")
                if self._settings.acceleration is not None:
                    self._finish(self._submit(Command(_ACCEL, {"S": self._settings.acceleration}), epoch=epoch), epoch)
                self._finish(self._submit(Command(_JOG, {"A": steps[0], "B": steps[1], "F": speed}), epoch=epoch), epoch)
                self._finish(self._submit(Command(_WAIT, {}), epoch=epoch), epoch)
                data = self._finish(self._submit(Command(_POS, {}), epoch=epoch), epoch).data
                assert data is not None
            except ReplyTimeoutError:
                logger.error("%s: no reply in time, emergency stop", label)
                self._best_effort_estop()
                raise
            except CommanderError as exc:
                logger.error("%s stopped: %s", label, exc)
                raise
            logger.info("%s done (not homed, JOG): A=%s B=%s", label, data.fields["A"], data.fields["B"])
            return data

    def move_joints_to(self, alpha_deg: Optional[float] = None, beta_deg: Optional[float] = None) -> DataLine:
        """Turn one or both joints to an absolute angle (the Manual tab's "go to"), with exactly the checks of :meth:`jog_joint`.

        A joint given as ``None`` stays at its commanded angle. The move is one MOVE at ``commander.jog_speed_deg_s``, checked
        against ``motion.joint_limits`` before anything is sent; see :meth:`jog_joint` for the rest (homed, Z at TOP, sensors).

        Returns:
            The ``POS`` data line after the move.

        Raises:
            CommanderError: no angle given, or an angle that is not a finite number; or no jog speed.
            NotReadyError / JointLimitError / CommandFailedError / ReplyTimeoutError / RobotAlarmError: as for :meth:`jog_joint`.
        """
        if alpha_deg is None and beta_deg is None:
            raise CommanderError("move_joints_to needs at least one angle")
        for name, value in (("alpha", alpha_deg), ("beta", beta_deg)):
            if value is None:
                continue
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise CommanderError(f"the {name} angle must be a finite number of degrees, got {value!r}")

        def target(alpha: float, beta: float) -> tuple[float, float]:
            return (alpha if alpha_deg is None else float(alpha_deg), beta if beta_deg is None else float(beta_deg))

        parts = [f"{name}={value:g}" for name, value in (("alpha", alpha_deg), ("beta", beta_deg)) if value is not None]
        return self._move_joints(f"move joints to {' '.join(parts)} deg", target)

    def _move_joints(self, label: str, target_for: Callable[[float, float], tuple[float, float]]) -> DataLine:
        """The one MOVE of a jog or a "go to": ``target_for(commanded alpha, commanded beta)`` gives the target angles."""
        speed = self._settings.jog_speed_deg_s
        if speed is None:
            raise CommanderError("jogging is refused: commander.jog_speed_deg_s is null in config/settings.yaml (not decided yet)")
        if not self._joint_limits.configured:
            raise JointLimitError("jogging is refused: motion.joint_limits are null, so the target of a jog cannot be checked")
        with self._op_lock:
            epoch = self._begin(require_homed=True)
            try:
                self._finish(self._submit(Command(_WAIT, {}), epoch=epoch), epoch)
                data = self._finish(self._submit(Command(_POS, {}), epoch=epoch), epoch).data
                assert data is not None
                self._check_jog_start(data)
                target_alpha, target_beta = target_for(float(data.fields["A"]), float(data.fields["B"]))
                violation = first_joint_limit_violation(np.array([[target_alpha, target_beta]]), self._joint_limits)
                if violation is not None:
                    message = f"{label}: the target needs {violation.reason}; nothing was sent"
                    logger.error("%s", message)
                    raise JointLimitError(message)
                if self._settings.acceleration is not None:
                    self._finish(self._submit(Command(_ACCEL, {"S": self._settings.acceleration}), epoch=epoch), epoch)
                self._send_move(Command(_MOVE, {"A": target_alpha, "B": target_beta, "F": speed}), epoch)
                self._finish(self._submit(Command(_WAIT, {}), epoch=epoch), epoch)
                data = self._finish(self._submit(Command(_POS, {}), epoch=epoch), epoch).data
                assert data is not None
            except ReplyTimeoutError:
                logger.error("%s: no reply in time, emergency stop", label)
                self._best_effort_estop()
                raise
            except CommanderError as exc:
                logger.error("%s stopped: %s", label, exc)
                raise
            logger.info("%s done: A=%s B=%s", label, data.fields["A"], data.fields["B"])
            return data

    def _check_jog_start(self, data: DataLine) -> None:
        """Z at TOP, and each joint's commanded angle within ``start_tolerance_deg`` of its AS5600 angle."""
        if data.fields["Z"] != ZState.TOP.value:
            raise NotReadyError(f"Z is {data.fields['Z']}, not at the top: the joints are not jogged until Z is up")
        tolerance = self._settings.start_tolerance_deg
        for name in ("A", "B"):
            commanded, measured = float(data.fields[name]), float(data.fields["S" + name])
            if abs(commanded - measured) > tolerance:
                raise NotReadyError(
                    f"joint {name} is not where it was sent: commanded {commanded:.3f} but the AS5600 reads {measured:.3f} "
                    f"(tolerance {tolerance:g} deg); home again before jogging"
                )

    def jog_z(self, up: bool) -> DataLine:
        """Move Z to the end of its travel: ``ZUP`` to the top switch, or ``ZDOWN`` to the bottom one (the Maintenance tab's Z jog).

        The firmware has no Z position, only the two limit switches and a timeout, so a Z jog always runs the whole travel and the
        step in millimetres of the request is not a distance. Raising is the safe direction and is allowed without homing (it
        is how the operator recovers); lowering needs the homed arm and the drivers' interlock: the firmware answers ``error:4`` while
        the joints are busy, and ``error:2`` while ``electrical.z_axis.full_travel_ms`` is unmeasured.

        Returns:
            The ``POS`` data line after the move.
        """
        with self._op_lock:
            epoch = self._begin(require_homed=not up)
            label = "jog Z up" if up else "jog Z down"
            try:
                if not up:
                    self._finish(self._submit(Command(_WAIT, {}), epoch=epoch), epoch)  # Z never moves while the joints still do
                self._finish(self._submit(Command(_ZUP if up else _ZDOWN, {}), epoch=epoch), epoch)
                data = self._finish(self._submit(Command(_POS, {}), epoch=epoch), epoch).data
                assert data is not None
            except ReplyTimeoutError:
                logger.error("%s: no reply in time, emergency stop", label)
                self._best_effort_estop()
                raise
            except CommanderError as exc:
                logger.error("%s stopped: %s", label, exc)
                raise
            logger.info("%s done: Z=%s", label, data.fields["Z"])
            return data

    def grip(self, angle_deg: float) -> None:
        """Turn the gripper servo to ``angle_deg`` and wait ``commander.grip_settle_ms`` (the servo gives no feedback): the Manual tab.

        The firmware needs neither the drivers nor homing nor a Z position for ``GRIP`` (SPEC 5.1); a chain sequences it with Z
        at the bottom, but an operator testing the gripper by hand may close and open it at any height, so no Z check is made here.
        The angle is checked against ``electrical.servo.angle_min_deg`` .. ``angle_max_deg`` before anything is sent.

        Raises:
            CommanderError: the angle is not a finite number inside the servo range (nothing was sent).
            NotReadyError / CommandFailedError / ReplyTimeoutError / RobotAlarmError: as for every command.
        """
        low, high = self._servo_range_deg
        if isinstance(angle_deg, bool) or not isinstance(angle_deg, (int, float)) or not math.isfinite(angle_deg):
            raise CommanderError(f"the gripper angle must be a finite number of degrees, got {angle_deg!r}")
        if not low <= angle_deg <= high:
            raise CommanderError(f"the gripper angle {angle_deg:g} is outside the servo range {low:g} .. {high:g} deg; nothing was sent")
        label = f"grip {angle_deg:g} deg"
        with self._op_lock:
            epoch = self._begin()
            try:
                self._finish(self._submit(Command(_GRIP, {"S": float(angle_deg)}), epoch=epoch), epoch)
                self._settle(self._settings.grip_settle_s, epoch)
            except ReplyTimeoutError:
                logger.error("%s: no reply in time, emergency stop", label)
                self._best_effort_estop()
                raise
            except CommanderError as exc:
                logger.error("%s stopped: %s", label, exc)
                raise
            logger.info("%s done", label)

    def stop_z(self) -> None:
        """``ZSTOP`` now, from any thread (the Manual tab's Z stop): brake Z where it is. Not behind the operation lock.

        The firmware cancels the ``done`` of the ZUP / ZDOWN that was running (SPEC 5.1). So, BEFORE ZSTOP is sent, the Commander
        stops waiting for it: a ZUP / ZDOWN that was acknowledged loses its wait, one that was not answered yet is marked so its
        late ``ok`` does not leave a done owed, and the operation that waits (a Z jog) ends with :class:`OperationAbortedError`
        at its next wait instead of hanging until the done timeout. When no Z move is in flight, nothing is aborted: a joint move
        that is running is none of ZSTOP's business and keeps going.

        Z is left wherever it stopped (``MID``): raising it is the safe next step, and lowering needs the homed arm as always.

        Raises:
            NotReadyError / ReplyTimeoutError: ZSTOP could not be sent or was not answered (the waiting Z jog is ended anyway).
            CommandFailedError: the ESP32 refused it.
        """
        with self._cond:
            z_in_flight = [r for r in self._done_fifo if r.command.name in (_ZUP, _ZDOWN)]
            z_in_flight += [r for r in self._requests.values() if not r.answered and r.command.name in (_ZUP, _ZDOWN)]
            for request in z_in_flight:
                request.dead = True
                request.done_cancelled = True
            stopped = {id(r) for r in z_in_flight}
            self._done_fifo = deque(r for r in self._done_fifo if id(r) not in stopped)
            if z_in_flight:
                self._stop_cause = OperationAbortedError("the operation was ended by ZSTOP")
                self._epoch += 1
            epoch = self._epoch
            self._cond.notify_all()
        request = self._submit(Command(_ZSTOP, {}), urgent=True)
        self._wait_ok(request, epoch)
        self._forget(request)

    def enable_drivers(self) -> None:
        """``ENABLE`` the two joint drivers (the Manual tab), after a ``RESET`` when one is owed, as :meth:`home` does.

        ENABLE does not restore the homing that a DISABLE or an alarm took (SPEC 5.1): the arm still needs :meth:`home` before
        a joint moves. Needs the operation lock, so it waits for an operation that is running.

        Raises:
            NotReadyError / CommandFailedError / ReplyTimeoutError / RobotAlarmError: as for every command.
        """
        with self._op_lock:
            epoch = self._begin()
            try:
                if self._needs_reset:
                    self._finish(self._submit(Command(_RESET, {}), epoch=epoch), epoch)
                    self._needs_reset = False
                self._finish(self._submit(Command(_ENABLE, {}), epoch=epoch), epoch)
            except ReplyTimeoutError:
                logger.error("ENABLE: no reply in time, emergency stop")
                self._best_effort_estop()
                raise
            except CommanderError as exc:
                logger.error("ENABLE stopped: %s", exc)
                raise
            logger.info("drivers enabled")

    def emergency_stop(self) -> None:
        """ESTOP now, from any thread (the GUI button). Does not wait behind the in-flight window.

        If the command cannot be delivered the alarm is still published: the operator pressed the
        button, and the ESP32 stops by itself on its heartbeat timeout.
        """
        try:
            self._submit(Command(_ESTOP, {}), urgent=True)
        except CommanderError as exc:
            logger.error("ESTOP could not be delivered: %s", exc)
            self._raise_alarm(AlarmCode.ESTOP.value, "the ESTOP command could not be delivered")

    def bench_command(self, name: str, **params: Union[float, bool]) -> Optional[DataLine]:
        """One declared command, alone, in bench mode (or on the loopback). Returns the data line, if any.

        This is the building block of the phase 4 bring-up. It cannot be used to run a chain: each call
        is one command, with no sequencing.
        """
        if not (self._bench or self._link.transport.is_simulated):
            raise BenchModeError("bench commands need bench mode (enable_bench_mode) on a real serial port")
        try:
            command = Command(name, params)
            command.encode()  # validate against the declaration before anything is sent
        except EncodeError as exc:
            raise CommanderError(f"invalid bench command: {exc}") from exc
        if not self._link.transport.is_simulated:
            logger.warning("BENCH MODE command: %s", command.encode())
        if name == _DISABLE:
            self.disable_drivers()  # not behind the operation lock: it ends the operation that holds it
            return None
        with self._op_lock:
            epoch = self._begin(require_homed=False)
            request = self._finish(self._submit(command, epoch=epoch), epoch)
            return request.data

    def disable_drivers(self) -> None:
        """DISABLE now, from any thread, and end every pending wait for a ``done`` (SPEC 5.1, "DISABLE rules").

        The firmware stops the joint pulses, clears the whole motion queue, cancels the ``done`` of a pending WAIT and
        of a HOME that still had the joints to do, and clears its homed flag. So here, BEFORE the command is sent
        (the outcome of a timeout is unknown, and believing in a homing that is gone is the unsafe error):

        * the Commander forgets its homing;
        * the running operation, if any, stops with :class:`OperationAbortedError` at its next wait (no hang);
        * a ``done`` still owed by a ZUP / ZDOWN (DISABLE does not stop Z) is counted and ignored when it arrives.

        Not behind the in-flight window or the operation lock, like the ESTOP.

        Raises:
            NotReadyError / ReplyTimeoutError: the DISABLE could not be sent (the state above is changed anyway).
            CommandFailedError: the ESP32 refused it.
        """
        with self._cond:
            self._homed = False
            for waiting in self._done_fifo:  # acknowledged, done owed
                waiting.dead = True
                if waiting.command.name in (_ZUP, _ZDOWN):
                    self._stale_z_dones += 1  # DISABLE does not cancel the done of a Z move
            self._done_fifo.clear()
            for request in self._requests.values():  # not answered yet: _on_reply decides when the answer arrives
                if not request.answered:
                    request.dead = True
            self._stop_cause = OperationAbortedError("the operation was ended by DISABLE")
            self._epoch += 1
            epoch = self._epoch
            self._cond.notify_all()
        request = self._submit(Command(_DISABLE, {}), urgent=True)
        self._wait_ok(request, epoch)
        self._forget(request)

    # ------------------------------------------------------------------ #
    # Running a plan
    # ------------------------------------------------------------------ #

    def _begin(self, *, require_homed: bool = False) -> int:
        if self._link.state is not LinkState.CONNECTED:
            raise NotReadyError(f"the serial link is {self._link.state.value}")
        with self._cond:
            stale = self._stale_z_dones
        if stale:
            raise NotReadyError("Z is still finishing the move that was running when DISABLE was sent")
        if require_homed and not self._homed:
            reason = f" after alarm {self._last_alarm.code}" if self._last_alarm else ""
            raise NotReadyError(f"homing is required{reason}")
        with self._cond:
            return self._epoch

    def _run(self, plan: tuple[PlanItem, ...], start: tuple[float, float], label: str, *, accelerate: bool = True) -> None:
        with self._op_lock:
            epoch = self._begin(require_homed=True)
            logger.info("%s: %d command(s)", label, len(plan))
            try:
                self._check_start(start, epoch)
                if accelerate and self._settings.acceleration is not None:
                    self._finish(self._submit(Command(_ACCEL, {"S": self._settings.acceleration}), epoch=epoch), epoch)
                self._execute(plan, epoch)
            except ReplyTimeoutError:
                logger.error("%s: no reply in time, emergency stop", label)
                self._best_effort_estop()
                raise
            except CommanderError as exc:
                logger.error("%s stopped: %s", label, exc)
                raise

    def _check_start(self, start: tuple[float, float], epoch: int) -> None:
        """Drain the queue, then compare POS with the chain's first point and Z with TOP."""
        self._finish(self._submit(Command(_WAIT, {}), epoch=epoch), epoch)
        data = self._finish(self._submit(Command(_POS, {}), epoch=epoch), epoch).data
        assert data is not None
        tolerance = self._settings.start_tolerance_deg
        for name, wanted in zip(("A", "B"), start):
            for field_name in (name, "S" + name):  # commanded and AS5600 angle
                actual = float(data.fields[field_name])
                if abs(actual - wanted) > tolerance:
                    raise NotAtStartError(
                        f"the arm is not at the start point: {field_name}={actual:.3f} but the chain starts at "
                        f"{wanted:.3f} (tolerance {tolerance:g} deg)"
                    )
        if data.fields["Z"] != ZState.TOP.value:
            raise NotAtStartError(f"Z is {data.fields['Z']}, not at the top")

    def _execute(self, plan: tuple[PlanItem, ...], epoch: int) -> None:
        for item in plan:
            if item.kind is PlanKind.MOVE:
                self._send_move(item.command, epoch)
                continue
            request = self._submit(item.command, epoch=epoch)
            self._wait_ok(request, epoch)
            if item.kind in (PlanKind.DRAIN, PlanKind.Z):
                self._wait_done(request, epoch)
            elif item.kind is PlanKind.GRIP:
                self._settle(self._settings.grip_settle_s, epoch)
            self._forget(request)

    def _send_move(self, command: Command, epoch: int) -> None:
        """Send one MOVE and wait for its ok. error:3 means "not queued": pause and send the same MOVE again.

        MOVEs are sent one at a time on purpose. The SPEC's in-flight limit (5.3) cannot bound the firmware
        queue, because ``ok`` means "queued" and arrives long before the move runs. With several MOVEs in
        flight a refused one could be followed by an accepted one, and the trajectory would run out of order.
        """
        give_up_at = self._clock() + self._settings.queue_full_timeout_s
        while True:
            request = self._submit(command, epoch=epoch)
            try:
                self._wait_ok(request, epoch)
            except CommandFailedError as exc:
                if exc.code is not ErrorCode.QUEUE_FULL:
                    raise
                if self._clock() >= give_up_at:
                    raise
                self._settle(self._settings.queue_retry_s, epoch)
                continue
            self._forget(request)
            return

    # ------------------------------------------------------------------ #
    # Sending and waiting
    # ------------------------------------------------------------------ #

    def _submit(self, command: Command, *, urgent: bool = False, epoch: Optional[int] = None) -> _Request:
        """Send ``command``. With ``epoch`` (every command of an operation passes it) nothing is sent when an alarm, or our own
        DISABLE, came after the operation started: the firmware still accepts ZDOWN, ZUP and GRIP after SENSOR_FAULT, Z_TIMEOUT,
        HB_TIMEOUT or DISABLE, so a chain that only noticed the alarm while waiting would otherwise go on with the next step.
        The check and the registration of the request are one step under the lock; urgent commands (ESTOP, DISABLE, PING) pass no epoch.
        """
        request = _Request(command, wants_done=COMMANDS[command.name].completion is Completion.DONE)
        with self._cond:
            if epoch is not None and (alarm := self._alarm_since(epoch)) is not None:
                raise alarm
            self._requests[id(command)] = request
        try:
            self._link.send(command, self._settings.send_timeout_s, urgent=urgent)
        except LinkError as exc:
            self._forget(request)
            if isinstance(exc, LinkDownError):
                raise NotReadyError(f"{command.name} was not sent: {exc}") from exc
            raise ReplyTimeoutError(f"{command.name} was not sent: {exc}") from exc
        return request

    def _forget(self, request: _Request) -> None:
        with self._cond:
            self._requests.pop(id(request.command), None)

    def _alarm_since(self, epoch: int) -> Optional[CommanderError]:
        """A fresh copy of what stopped the operation after ``epoch``: the latest alarm, or our own DISABLE.

        Call with the lock held. (Named for the alarm, which is by far the usual cause.)
        """
        if self._epoch == epoch:
            return None
        cause = self._stop_cause
        if isinstance(cause, RobotAlarmError):
            return RobotAlarmError(cause.code, cause.detail)
        assert cause is not None
        return OperationAbortedError(str(cause))

    def _check_epoch(self, epoch: int) -> None:
        """Raise what stopped the operation after ``epoch`` (an alarm or our DISABLE); the steps of a chain also reach this
        through :meth:`_submit`, which refuses to send while the epoch has moved on."""
        with self._cond:
            if (alarm := self._alarm_since(epoch)) is not None:
                raise alarm

    def _wait_for(self, predicate: Callable[[], bool], timeout_s: float, epoch: int, what: str) -> None:
        deadline = self._clock() + timeout_s
        with self._cond:
            while True:
                if (alarm := self._alarm_since(epoch)) is not None:
                    raise alarm
                if predicate():
                    return
                remaining = deadline - self._clock()
                if remaining <= 0:
                    raise ReplyTimeoutError(f"no {what} within {timeout_s:g} s")
                self._cond.wait(min(remaining, self._clock_poll_s))

    def _abandon(self, request: _Request) -> None:
        """Forget a request whose wait ended in a timeout, an alarm or our DISABLE.

        Left in ``_requests`` it leaks; left in ``_done_fifo`` (a HOME that timed out waiting for its done) it would take the
        done of the retry, which then waits for ever."""
        with self._cond:
            self._requests.pop(id(request.command), None)
            try:
                self._done_fifo.remove(request)
            except ValueError:
                pass

    def _wait_ok(self, request: _Request, epoch: int) -> _Request:
        try:
            self._wait_for(lambda: request.answered, self._settings.reply_timeout_s, epoch, f"reply to {request.command.name}")
        except CommanderError:
            self._abandon(request)
            raise
        if request.error is not None:
            self._forget(request)
            if request.error is ErrorCode.DRIVERS_DISABLED:
                with self._cond:
                    self._homed = False  # the drivers are off, so the firmware's homed flag is gone (SPEC 5.1)
            raise CommandFailedError(request.command, request.error)
        return request

    def _wait_done(self, request: _Request, epoch: int) -> None:
        try:
            self._wait_for(lambda: request.finished, self._settings.done_timeout_s, epoch, f"done after {request.command.name}")
        except CommanderError:
            self._abandon(request)
            raise

    def _finish(self, request: _Request, epoch: int) -> _Request:
        """Wait for the ok and, when the command has one, for the done."""
        self._wait_ok(request, epoch)
        if request.wants_done:
            self._wait_done(request, epoch)
        self._forget(request)
        return request

    def _settle(self, seconds: float, epoch: int) -> None:
        deadline = self._clock() + seconds
        with self._cond:
            while (alarm := self._alarm_since(epoch)) is None:
                remaining = deadline - self._clock()
                if remaining <= 0:
                    return
                self._cond.wait(min(remaining, self._clock_poll_s))
            raise alarm

    def _best_effort_estop(self) -> None:
        try:
            self._submit(Command(_ESTOP, {}), urgent=True)
        except CommanderError:
            logger.error("the emergency stop after a timeout could not be sent either")

    # ------------------------------------------------------------------ #
    # Heartbeat
    # ------------------------------------------------------------------ #

    def _ping_loop(self) -> None:
        next_at = self._clock()
        while not self._ping_stop.is_set():
            now = self._clock()
            if now >= next_at:
                next_at = now + self._settings.ping_interval_s  # from when this PING starts: the rate does not drift
                if self._link.state is LinkState.CONNECTED:
                    self._ping_once()
            self._ping_stop.wait(min(self._settings.ping_interval_s, self._clock_poll_s))

    def _ping_once(self) -> None:
        try:
            request = self._submit(Command(_PING, {}), urgent=True)
        except CommanderError as exc:
            logger.debug("PING not sent: %s", exc)
            return
        deadline = self._clock() + self._settings.reply_timeout_s
        with self._cond:
            while not request.answered:
                remaining = deadline - self._clock()
                if remaining <= 0:
                    break
                self._cond.wait(min(remaining, self._clock_poll_s))
            alive = request.answered  # even error:N proves the ESP32 is listening
        self._forget(request)
        if alive:
            self._comms_dead = False
        elif not self._comms_dead and self._link.state is LinkState.CONNECTED:
            self._comms_dead = True  # raise it once per episode
            self._raise_alarm(AlarmCode.HB_TIMEOUT.value, "PING was not answered")

    # ------------------------------------------------------------------ #
    # What the link tells us
    # ------------------------------------------------------------------ #

    def _on_message(self, message: LinkMessage) -> None:
        if isinstance(message, Reply):
            self._on_reply(message)
        elif isinstance(message, Unsolicited):
            if isinstance(message.response, Done):
                self._on_done()
            elif isinstance(message.response, Alarm):
                self._raise_alarm(message.response.code.value, "reported by the ESP32")
        elif isinstance(message, BadLine):
            if message.alarm_code is not None:
                logger.critical("undeclared alarm %r from the ESP32: emergency stop", message.alarm_code)
                self._best_effort_estop()
                self._abort_operations(RobotAlarmError(AlarmCode.ESTOP.value, f"undeclared alarm {message.alarm_code!r}"))
        elif isinstance(message, Disconnected):
            self._on_disconnected(message)
        elif isinstance(message, Desynced):
            self._on_desynced(message)
        elif isinstance(message, Connected) and message.reconnected:
            logger.warning("serial link is back: homing is required before the robot moves again")
            with self._cond:
                self._homed = False
                self._needs_reset = True

    def _on_reply(self, reply: Reply) -> None:
        with self._cond:
            request = self._requests.get(id(reply.command))
            if request is not None:
                response = reply.response
                if isinstance(response, DataLine):
                    request.data = response
                elif isinstance(response, ErrorResponse):
                    request.error = response.code
                elif isinstance(response, (Ok, Alarm)):  # an ESTOP is acknowledged by its alarm
                    request.acknowledged = True
                    if request.dead:
                        # Sent before our DISABLE and answered after it. A WAIT or HOME loses its done (SPEC 5.1); the
                        # done of an accepted ZUP / ZDOWN still comes and must not be taken for a later command's.
                        if (
                            request.wants_done
                            and isinstance(response, Ok)
                            and request.command.name in (_ZUP, _ZDOWN)
                            and not request.done_cancelled  # ZSTOP does cancel the done of a Z move (SPEC 5.1)
                        ):
                            self._stale_z_dones += 1
                    elif request.wants_done:
                        self._done_fifo.append(request)
                    else:
                        request.finished = True
                self._cond.notify_all()
        if isinstance(reply.response, Alarm):
            self._raise_alarm(reply.response.code.value, "reported by the ESP32")

    def _on_done(self) -> None:
        with self._cond:
            if self._stale_z_dones:
                self._stale_z_dones -= 1  # the done of a Z move that DISABLE left running: nobody waits for it
                logger.info("ignored the done of a Z move that was running when DISABLE was sent")
                return
            if not self._done_fifo:
                logger.warning("done arrived but no command is waiting for it")
                return
            self._done_fifo.popleft().finished = True
            self._cond.notify_all()

    def _on_disconnected(self, message: Disconnected) -> None:
        with self._cond:
            self._requests.clear()  # their outcome is unknown; the alarm below releases whoever waits
            self._done_fifo.clear()
            self._stale_z_dones = 0  # the link is gone: no done will come
        self._raise_alarm(AlarmCode.HB_TIMEOUT.value, f"serial link lost: {message.reason}")

    def _on_desynced(self, message: Desynced) -> None:
        """The link lost track of which reply belongs to which command (a lost or damaged line).

        What was in flight has an unknown outcome (a MOVE may or may not be queued, a Z move may be running), and a chain that
        went on would act on answers that may belong to other commands. So: forget every request, stop the machine with an ESTOP
        (its ``!alarm:ESTOP`` reply cannot be confused with anything), then raise the alarm, which releases the chain and makes
        homing mandatory, as for a lost link. The link itself re-aligns and refuses every other command until it has.
        """
        logger.critical("serial link out of sync (%s): emergency stop, homing required", message.reason)
        with self._cond:
            self._requests.clear()
            self._done_fifo.clear()
            self._stale_z_dones = 0
        self._best_effort_estop()
        self._raise_alarm(AlarmCode.ESTOP.value, f"serial link out of sync: {message.reason}")

    # ------------------------------------------------------------------ #
    # Alarms
    # ------------------------------------------------------------------ #

    def _raise_alarm(self, code: str, detail: str) -> None:
        """Publish the alarm to the FSM FIRST, then release whoever waits for the chain."""
        error = RobotAlarmError(code, detail)
        with self._cond:
            independent = code == AlarmCode.SENSOR_FAULT.value and not self._homed and not self._homing
            if independent:
                # Not homed and no HOME: the firmware latches and reports the fault but stops nothing (SPEC 5.1, JOG), so the manual
                # control goes on. HOME stays refused until a RESET clears the fault, which home() sends first.
                self._last_alarm = error
                self._needs_reset = True
        if independent:
            logger.warning("ALARM %s (%s) while not homed: the manual jog is not stopped; HOME needs working sensors", code, detail or "no detail")
            self.alarms_published.append(code)
            if self._bus is not None:
                publish_alarm(self._bus, code)
            return
        logger.error("ALARM %s (%s)", code, detail or "no detail")
        with self._cond:  # the state first, so a bus listener that looks at the Commander sees the alarm
            self._last_alarm = error
            self._homed = False
            self._needs_reset = True
            self._done_fifo.clear()
            self._stale_z_dones = 0  # an alarm stops Z too: the firmware owes no done any more
        self.alarms_published.append(code)
        if self._bus is not None:
            publish_alarm(self._bus, code)
        self._abort_operations(error)  # waiters are released only now: the FSM has already been told

    def _abort_operations(self, error: RobotAlarmError) -> None:
        with self._cond:
            self._last_alarm = error
            self._stop_cause = error
            self._epoch += 1
            self._homed = False
            self._needs_reset = True
            self._cond.notify_all()
