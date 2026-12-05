"""The hardware owner (SPEC 12, phase 8): the real thing behind the GUI, in place of ``session.py``.

It owns the engine, the Move Planner, the Robot Commander on the serial port, the camera, the detector and the Move
Detector, and it does the work of every FSM state, exactly as the console runner does it with stubs: it listens to the
state on the Event Bus, does the work of that state and reports the outcome to the FSM with a trigger. The GUI talks to it
only through the bus (``core/ui_requests.py``); it never holds a handle on any of this.

Who tells the FSM about an alarm
--------------------------------
Every alarm reaches the FSM as an ``FsmRequest(ALARM)``; the FSM decides what follows and publishes ``AlarmRaised`` (and the
``StateChanged`` it causes) itself, so there is one ``AlarmRaised`` per accepted alarm and its ``homing_required`` is the FSM's
own. The sources are:

* the Robot Commander: firmware alarms, a lost or out-of-sync link, a lost heartbeat (it already publishes them);
* this module: a lost camera (``CAMERA_LOST``, only while the FSM is running), a robot that cannot be reached when a state
  needs it (``HB_TIMEOUT``) and an unexpected failure in a state that has no failure trigger (an emergency stop);
* the GUI's Emergency Stop button, which also reaches the robot through ``EmergencyStopRequest``: it is handled in the
  publishing thread at once, never queued behind the worker.

Threads
-------
Bus handlers run in the publisher's thread (often the GUI's), so they only record or queue. One worker thread does all the
slow work (engine, homing, a chain, loading a model...) in order; the vision station has its own two threads. Nothing here
blocks the GUI thread except the Emergency Stop, which sends one urgent command.

The robot is never invented: a null value in ``commander`` or ``link`` of settings.yaml, a missing ``serial.port`` or a port that
does not open leaves the robot unavailable; the states that need it then raise ``HB_TIMEOUT`` ("the ESP32 cannot be reached")
and the log says what is missing.
"""

from __future__ import annotations

import logging
import math
import queue
import threading
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Deque, Optional, Protocol, Sequence, Union

import chess

from desktop_app.core.engine import Engine, EngineError, engine_config_from_settings
from desktop_app.core.event_bus import EventBus
from desktop_app.core.fsm import (
    CAMERA_LOST,
    CAMERA_SELECT_STATES,
    MAINTENANCE_STATES,
    MODEL_SWITCH_STATES,
    RUNNING_STATES,
    AlarmRaised,
    Fsm,
    FsmRequest,
    State,
    StateChanged,
    Trigger,
)
from desktop_app.core.game_state import GameState, GameStateError, GameUpdated, MoveSource, PersistenceError
from desktop_app.core.move_planner import (
    GraspProfiles,
    MoveChain,
    MovePlanError,
    MovePlanner,
    ZoneInventory,
    reserve_slots_from_settings,
)
from desktop_app.core.ui_requests import (
    MAINTENANCE_CHECK_CONNECTIONS,
    MAINTENANCE_HOVER,
    MAINTENANCE_MEASURE_OFFSET,
    MAINTENANCE_JOG,
    MAINTENANCE_REHOME,
    MAINTENANCE_RESET_CORRECTION_MAP,
    MAINTENANCE_SET_OFFSETS,
    MAINTENANCE_SHOW_CORRECTION_MAP,
    MANUAL_ACTIONS,
    MANUAL_DISABLE,
    MANUAL_ENABLE,
    MANUAL_JOINT_GOTO,
    MANUAL_JOINT_STEP,
    MANUAL_READ_POSITION,
    MANUAL_SERVO,
    MANUAL_Z_DOWN,
    MANUAL_Z_STOP,
    MANUAL_Z_UP,
    ConnectionReport,
    CorrectionMapChanged,
    EmergencyStopRequest,
    FirmwareChecked,
    HoverRequest,
    MeasureOffsetRequest,
    OffsetMeasured,
    JogRequest,
    LoadModelRequest,
    MaintenanceDone,
    MaintenanceRequest,
    ManualDone,
    ManualPosition,
    ManualRequest,
    ModelLoadFailed,
    PromotionChoiceRequest,
    ResumeOrNewAsked,
    ResumeOrNewRequest,
    SelectCameraRequest,
    SetModeRequest,
    SetOffsetsRequest,
    SettingsApplied,
    SettingsChanged,
    SuspectSquares,
    UseFallbackRequest,
)
from desktop_app.core.zone_ledger import ZoneLedger
from desktop_app.hardware.firmware_check import FirmwareCheck
from desktop_app.hardware.robot_commander import (
    JOG_JOINT_AXES,
    BenchModeError,
    CommanderError,
    CommanderSettings,
    GuardRefusedError,
    JointLimitError,
    NotReadyError,
    PlanError,
    RobotAlarmError,
    RobotCommander,
    publish_alarm,
)
from desktop_app.hardware.serial_link import (
    LinkError,
    LinkSettings,
    LinkState,
    PySerialTransport,
    SerialLink,
    TransportError,
)
from desktop_app.kinematics.correction_map import CorrectionMap, CorrectionMapError
from desktop_app.kinematics.dimension import BoardGeometry, Workspace, Zones
from desktop_app.kinematics.five_bar import FiveBarKinematics
from desktop_app.utils.settings import ConfigError, Settings, to_seconds
from desktop_app.vision.camera_manager import Frame
from desktop_app.vision.observation import ObservedGrid
from desktop_app.vision_station import (
    BackendLoader,
    CameraSourceFactoryBuilder,
    FallbackBuilder,
    VisionError,
    VisionStation,
)

logger = logging.getLogger(__name__)

HB_TIMEOUT = "HB_TIMEOUT"
FIRMWARE_MISMATCH = "the firmware does not match the configuration"
ESTOP = "ESTOP"
OUTCOME_BEFORE = "before"
OUTCOME_AFTER = "after"
OUTCOME_NEITHER = "neither"

# Raised before the first command of a chain is sent: nothing moved, the arm is where it was (the FSM may skip homing).
_NOTHING_SENT = (GuardRefusedError, BenchModeError, JointLimitError, PlanError)

# Manual actions that must not queue behind the move they stop: the worker is busy running it.
_URGENT_MANUAL_ACTIONS = frozenset({MANUAL_Z_STOP, MANUAL_DISABLE})


class EngineLike(Protocol):
    def best_move(self, fen: str) -> chess.Move: ...

    def set_mode(self, key: str) -> None: ...

    def close(self) -> None: ...


# --------------------------------------------------------------------------- #
# Pure helpers: what the camera says about a position
# --------------------------------------------------------------------------- #


def trusted_mismatches(grid: ObservedGrid, board: chess.Board, trusted_confidence: float) -> tuple[list[int], int]:
    """The trusted squares where ``grid`` disagrees with ``board``, and how many squares were trusted.

    A square seen with low confidence (a hand over it, a piece in the air) proves nothing and is left out, like in the Move
    Detector (SPEC 8.3)."""
    wrong: list[int] = []
    trusted = 0
    for square in chess.SQUARES:
        seen = grid.at(square)
        if seen is None or seen.confidence < trusted_confidence:
            continue
        trusted += 1
        if not seen.matches(board.piece_at(square)):
            wrong.append(square)
    return wrong, trusted


def classify_pending(
    grid: ObservedGrid, before: chess.Board, after: chess.Board, trusted_confidence: float, min_trusted: int
) -> str:
    """Does the camera show the position before a pending move, after it, or neither (a piece half way)? SPEC 7.1."""
    for name, board in ((OUTCOME_BEFORE, before), (OUTCOME_AFTER, after)):
        wrong, trusted = trusted_mismatches(grid, board, trusted_confidence)
        if trusted >= min_trusted and not wrong:
            return name
    return OUTCOME_NEITHER


def square_names(squares: Sequence[int]) -> tuple[str, ...]:
    return tuple(chess.square_name(square) for square in sorted(squares))


@dataclass(frozen=True)
class BoardCheck:
    """The outcome of looking at the board after the robot parked (VERIFY)."""

    ok: bool
    reason: str = ""
    suspects: tuple[str, ...] = ()


# --------------------------------------------------------------------------- #
# Building the parts from settings (no value is invented: a null one raises ConfigError)
# --------------------------------------------------------------------------- #


def build_planner(settings: Settings, correction_map_path: Optional[Path] = None) -> MovePlanner:
    """The Move Planner of config/settings.yaml, with the CorrectionMap saved at ``correction_map_path``.

    The path defaults to ``correction_map.file`` of the settings. No file means no measurements yet (an empty map); a file that cannot
    be used raises ``ConfigError``, because planning without the operator's measurements would quietly lose accuracy.
    """
    workspace = Workspace(FiveBarKinematics.from_config(settings))
    geometry = BoardGeometry.from_config(settings)
    zones = Zones.from_settings(geometry, workspace, settings)
    correction_map = CorrectionMap.from_settings(geometry.all_square_centers(), settings)
    try:
        correction_map.load(correction_map_path if correction_map_path is not None else settings.correction_map_path)
    except CorrectionMapError as exc:
        raise ConfigError(str(exc)) from exc
    return MovePlanner(
        workspace,
        geometry,
        zones,
        GraspProfiles.from_settings(settings),
        reserve_pieces=reserve_slots_from_settings(settings),
        correction_map=correction_map,
    )


def build_serial_link(settings: Settings) -> SerialLink:
    """The ESP32 link on ``serial.port``. Raises ``ConfigError`` while the port or the write timeout is still null."""
    port = settings.serial.port
    if port is None:
        raise ConfigError("serial.port is not set: put it in config/local.yaml")
    write_timeout = settings.link.write_timeout_ms
    if write_timeout is None:
        raise ConfigError("link.write_timeout_ms is null in config/settings.yaml (not decided yet)")
    transport = PySerialTransport(port, settings.serial.baud, write_timeout_s=to_seconds(write_timeout))
    return SerialLink(transport, LinkSettings.from_settings(settings))


# --------------------------------------------------------------------------- #
# The owner
# --------------------------------------------------------------------------- #

_Job = Callable[[], None]
_WorkItem = Union[State, _Job, None]


class HardwareOwner:
    """Does the work of every FSM state with the real engine, robot and camera. Create it after the FSM; ``start`` / ``stop``.

    Everything that talks to hardware can be replaced (``engine``, ``planner``, ``link_factory``, ``commander_settings``, the
    camera and detector builders) so tests drive the same code with the ESP32 simulator and a fake camera.
    """

    def __init__(
        self,
        bus: EventBus,
        fsm: Fsm,
        game: GameState,
        settings: Settings,
        *,
        data_dir: Optional[Path] = None,
        engine: Optional[EngineLike] = None,
        engine_factory: Optional[Callable[[], EngineLike]] = None,
        planner: Optional[MovePlanner] = None,
        correction_map_path: Optional[Path] = None,
        link_factory: Optional[Callable[[], SerialLink]] = None,
        commander_settings: Optional[CommanderSettings] = None,
        source_builder: Optional[CameraSourceFactoryBuilder] = None,
        backend_loader: Optional[BackendLoader] = None,
        fallback_builder: Optional[FallbackBuilder] = None,
        expected_firmware: Optional[str] = None,
    ) -> None:
        self._bus = bus
        self._fsm = fsm
        self.game = game
        self._settings = settings
        self._data_dir = data_dir
        self._correction_map_path = correction_map_path if correction_map_path is not None else settings.correction_map_path
        self._planner = planner if planner is not None else build_planner(settings, self._correction_map_path)
        self._engine = engine
        self._engine_factory: Callable[[], EngineLike] = engine_factory if engine_factory is not None else (
            lambda: Engine(engine_config_from_settings(settings), bus=bus)
        )
        self._mode: Optional[str] = None
        self._link_factory = link_factory if link_factory is not None else (lambda: build_serial_link(self._settings))
        self._commander_settings = commander_settings
        self._commander_settings_injected = commander_settings is not None
        self._planner_injected = planner is not None
        # FW= that INFO must report: firmware.version, unless a test talks to the simulator (which reports its own version)
        self._expected_firmware = expected_firmware
        self.firmware_check: Optional[FirmwareCheck] = None  # the last INFO comparison
        self._link: Optional[SerialLink] = None
        self._commander: Optional[RobotCommander] = None
        self.robot_error = ""  # why the robot is unavailable (for the log and the tests)

        self._ledger: Optional[ZoneLedger] = None
        self._capture_slots = len(settings.layout.capture_slots.slots())
        self._inventory = ZoneInventory()
        self._chain: Optional[MoveChain] = None  # planned in PLAN, run in ROBOT_EXEC, settled in VERIFY
        self._last_suspects: Optional[tuple[str, ...]] = None

        self._cv = threading.Condition()  # wakes a worker that waits for an answer or a human move
        self._offers: Deque[chess.Move] = deque()  # HUMAN_MOVE requests seen while COMMIT_HUMAN waits for its move
        self._resume_answer: Optional[bool] = None
        self._fallback_answer: Optional[bool] = None
        self._new_game_pending = False

        self._vision = VisionStation(
            bus,
            settings,
            may_detect=lambda: fsm.move_detector_enabled,
            on_move=self._on_detected_move,
            on_camera_lost=self._on_camera_lost,
            on_camera_recovered=lambda: logger.info("camera is back"),
            source_builder=source_builder,
            backend_loader=backend_loader,
            fallback_builder=fallback_builder,
        )
        self._work: "queue.Queue[_WorkItem]" = queue.Queue()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._join_s = to_seconds(settings.timeouts.thread_join_ms)
        self._poll_s = to_seconds(settings.vision.camera.read_poll_ms)
        self._camera_timeout_s = to_seconds(settings.vision.camera.lost_frame_timeout_ms)
        self.alarms_seen: list[AlarmRaised] = []
        self._subscriptions = [
            bus.subscribe(StateChanged, self._on_state_changed),
            bus.subscribe(FsmRequest, self._on_fsm_request),
            bus.subscribe(AlarmRaised, self._on_alarm_raised),
            bus.subscribe(EmergencyStopRequest, self._on_emergency_stop),
            bus.subscribe(SetModeRequest, self._on_mode),
            bus.subscribe(SelectCameraRequest, self._on_select_camera),
            bus.subscribe(JogRequest, self._on_jog),
            bus.subscribe(ManualRequest, self._on_manual),
            bus.subscribe(HoverRequest, self._on_hover),
            bus.subscribe(MeasureOffsetRequest, self._on_measure_offset),
            bus.subscribe(SetOffsetsRequest, self._on_set_offsets),
            bus.subscribe(LoadModelRequest, self._on_load_model),
            bus.subscribe(UseFallbackRequest, self._on_use_fallback),
            bus.subscribe(ResumeOrNewRequest, self._on_resume_or_new),
            bus.subscribe(PromotionChoiceRequest, self._on_promotion_choice),
            bus.subscribe(MaintenanceRequest, self._on_maintenance),
            bus.subscribe(SettingsChanged, self._on_settings_changed),
        ]

    # ------------------------------------------------------------------ #
    # Lifecycle and read-only views
    # ------------------------------------------------------------------ #

    def start(self) -> None:
        """Start the worker and the vision station, and connect the ESP32 (IDLE keeps it connected, with the heartbeat)."""
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="hardware-owner", daemon=True)
        self._thread.start()
        self._vision.start()
        self._work.put(self._connect_in_background)
        self._work.put(self._publish_correction_map)  # the Maintenance tab shows the saved offsets from the start

    def _connect_in_background(self) -> None:
        self._connect_robot()

    def stop(self) -> None:
        self._stop.set()
        self._vision.disable()
        with self._cv:
            self._cv.notify_all()
        self._work.put(None)
        thread, self._thread = self._thread, None
        if thread is not None:
            thread.join(timeout=self._join_s)
        for subscription in self._subscriptions:
            subscription.cancel()
        self._vision.stop()
        if self._commander is not None:
            self._commander.stop()
        if self._link is not None:
            self._link.stop()
        if self._engine is not None:
            self._engine.close()

    def frame_provider(self) -> Optional[Frame]:
        """The newest camera frame, undistorted when camera intrinsics exist, for the GUI's camera view (``run_gui(..., frame_provider=owner.frame_provider)``)."""
        return self._vision.latest()

    def raw_frame_provider(self) -> Optional[Frame]:
        """The newest camera frame exactly as the camera gave it: the camera intrinsics must be measured on these, not on undistorted frames."""
        return self._vision.latest_raw()

    def current_game(self) -> GameState:
        """The game in play (it is replaced by a new or a reloaded one): the GUI's ``game_provider``."""
        return self.game

    @property
    def commander(self) -> Optional[RobotCommander]:
        return self._commander

    @property
    def vision(self) -> VisionStation:
        return self._vision

    @property
    def inventory(self) -> ZoneInventory:
        return self._inventory

    # ------------------------------------------------------------------ #
    # Bus handlers (publisher's thread: record, queue, or act at once)
    # ------------------------------------------------------------------ #

    def _on_state_changed(self, event: StateChanged) -> None:
        if event.current is not State.WAIT_HUMAN:
            self._vision.disable()  # SPEC rule 4: locked at once, whatever the worker is doing
        with self._cv:
            self._cv.notify_all()  # a worker that waits for a human move must see that its state ended
        if event.trigger is Trigger.NEW_GAME:
            self._new_game_pending = True
        if self._new_game_pending and event.current is State.SETUP_CHECK:
            self._new_game_pending = False  # a NEW_GAME that went through HOMING first gets here after it
            self._fresh_game()
        self._work.put(event.current)

    def _on_fsm_request(self, request: FsmRequest) -> None:
        """Remember a human move (the detector's or the operator's Confirm) for COMMIT_HUMAN.

        A move is kept only while the FSM is in WAIT_HUMAN or COMMIT_HUMAN, and COMMIT_HUMAN takes the first LEGAL one, so a request
        that the FSM refused (an illegal move) cannot become the committed move. It works whichever of the FSM and this owner the bus
        calls first."""
        if request.trigger is not Trigger.HUMAN_MOVE:
            return
        move = request.payload.get("move")
        if not isinstance(move, chess.Move) or self._fsm.state not in (State.WAIT_HUMAN, State.COMMIT_HUMAN):
            return
        with self._cv:
            self._offers.append(move)
            self._cv.notify_all()

    def _on_alarm_raised(self, event: AlarmRaised) -> None:
        logger.warning("alarm %s accepted by the FSM (homing required: %s)", event.code, event.homing_required)
        self.alarms_seen.append(event)

    def _on_emergency_stop(self, _request: EmergencyStopRequest) -> None:
        """The button: ESTOP now, from this thread. The GUI also raises ALARM ESTOP to the FSM, and the ESP32's own alarm reply
        raises it again through the Commander (the FSM accepts it twice: it only makes homing mandatory)."""
        commander = self._commander
        if commander is None:
            logger.warning("Emergency Stop pressed, but there is no robot connection to stop")
            return
        try:
            commander.emergency_stop()
        except Exception:  # noqa: BLE001 - the stop must never raise into the GUI
            logger.exception("the Emergency Stop failed")

    def _on_mode(self, request: SetModeRequest) -> None:
        self._mode = request.mode
        if self._engine is not None:
            try:
                self._engine.set_mode(request.mode)
            except EngineError as exc:
                logger.warning("mode %s refused: %s", request.mode, exc)

    def _on_select_camera(self, request: SelectCameraRequest) -> None:
        def job() -> None:
            if self._fsm.state not in CAMERA_SELECT_STATES:
                logger.warning("camera %s not changed: not allowed in %s (SPEC 8.1)", request.name, self._fsm.state.value)
                return
            self._vision.select_camera(request.index)

        self._work.put(job)

    def _on_jog(self, request: JogRequest) -> None:
        self._work.put(lambda: self._jog(request))

    def _jog(self, request: JogRequest) -> None:
        """One jog step on the worker (Maintenance tab): only while the FSM is idle, and only a step the GUI offers.

        The joint checks (homed, Z at TOP, sensors, limits, speed) are the Commander's. Z has no position in the firmware, so a Z
        jog runs the whole travel in the direction of the sign of the step; its size must still be one the Maintenance tab offers.
        """

        def done(ok: bool, detail: str = "") -> None:
            (logger.info if ok else logger.warning)("jog %s by %g: %s", request.axis, request.delta, detail or ("done" if ok else "refused"))
            self._bus.publish(MaintenanceDone(MAINTENANCE_JOG, ok, detail))

        gui = self._settings.gui.maintenance
        if self._fsm.state not in MAINTENANCE_STATES:
            done(False, f"not allowed in {self._fsm.state.value}: only while the FSM is idle")
            return
        is_z = request.axis == "z"
        if not is_z and request.axis not in JOG_JOINT_AXES:
            done(False, f"unknown jog axis {request.axis!r}")
            return
        allowed = gui.jog_z_steps_mm if is_z else gui.jog_steps_deg
        if not abs(request.delta) <= max(allowed):  # also false for NaN
            done(False, f"a step of {request.delta:g} is larger than the largest the Maintenance tab offers ({max(allowed):g})")
            return
        if request.delta == 0:
            done(False, "a jog step of zero")
            return
        commander = self._robot_ready()
        if commander is None:
            done(False, self.robot_error or "the ESP32 is not reachable")
            return
        try:
            data = commander.jog_z(request.delta > 0) if is_z else commander.jog_joint(request.axis, request.delta)
        except CommanderError as exc:
            done(False, str(exc))
            return
        done(True, f"A={data.fields['A']} B={data.fields['B']} Z={data.fields['Z']}")

    def _on_manual(self, request: ManualRequest) -> None:
        """The Manual tab. A Z stop and a DISABLE must not wait behind the move they are meant to stop (the worker is busy with
        it), so they run on a thread of their own, like the Emergency Stop does not wait for anybody; the rest queues on the worker."""
        if request.action in _URGENT_MANUAL_ACTIONS:
            threading.Thread(target=self._manual, args=(request,), name="manual-urgent", daemon=True).start()
        else:
            self._work.put(lambda: self._manual(request))

    def _manual(self, request: ManualRequest) -> None:
        """One action of the Manual tab: only while the FSM is idle. The checks of each move (homed, Z at TOP, sensors, joint limits,
        servo range) are the Commander's; here are only the ones that belong to the GUI's own offer (a step it offers) and the state."""
        action = request.action

        def done(ok: bool, detail: str = "") -> None:
            (logger.info if ok else logger.warning)("manual %s: %s", action, detail or ("done" if ok else "refused"))
            self._bus.publish(ManualDone(action, ok, detail))

        if action not in MANUAL_ACTIONS:
            done(False, f"unknown manual action {action!r}")
            return
        if self._fsm.state not in MAINTENANCE_STATES:
            done(False, f"not allowed in {self._fsm.state.value}: only while the FSM is idle")
            return
        problem = self._manual_request_problem(request)
        if problem:
            done(False, problem)
            return
        # The urgent actions never connect the robot: they act on the connection that is there (a connect may take a long time).
        commander = self._commander if action in _URGENT_MANUAL_ACTIONS else self._robot_ready()
        if commander is None:
            done(False, self.robot_error or "the ESP32 is not reachable")
            return
        try:
            self._do_manual(commander, request)
        except CommanderError as exc:
            done(False, str(exc))
            self._publish_manual_position(commander)  # whatever happened, the operator should see where things are
            return
        self._publish_manual_position(commander)
        done(True)

    def _manual_request_problem(self, request: ManualRequest) -> str:
        """Why a manual request is not acceptable whatever the robot says, or ``""``."""
        action, value = request.action, request.value
        if action in (MANUAL_JOINT_STEP, MANUAL_JOINT_GOTO) and request.axis not in JOG_JOINT_AXES:
            return f"unknown joint {request.axis!r}"
        if action in (MANUAL_JOINT_STEP, MANUAL_JOINT_GOTO, MANUAL_SERVO) and not math.isfinite(value):
            return f"{value!r} is not a number of degrees"
        if action == MANUAL_JOINT_STEP:
            largest = max(self._settings.gui.maintenance.jog_steps_deg)
            if value == 0:
                return "a step of zero"
            if abs(value) > largest:
                return f"a step of {value:g} is larger than the largest the GUI offers ({largest:g})"
        return ""

    def _do_manual(self, commander: RobotCommander, request: ManualRequest) -> None:
        action = request.action
        if action == MANUAL_JOINT_STEP:
            commander.jog_joint(request.axis, request.value)
        elif action == MANUAL_JOINT_GOTO:
            if request.axis == "alpha":
                commander.move_joints_to(alpha_deg=request.value)
            else:
                commander.move_joints_to(beta_deg=request.value)
        elif action == MANUAL_Z_UP:
            commander.jog_z(True)
        elif action == MANUAL_Z_DOWN:
            commander.jog_z(False)
        elif action == MANUAL_Z_STOP:
            commander.stop_z()
        elif action == MANUAL_SERVO:
            commander.grip(request.value)
        elif action == MANUAL_ENABLE:
            commander.enable_drivers()
        elif action == MANUAL_DISABLE:
            commander.disable_drivers()
        # MANUAL_READ_POSITION has nothing to do but the position that follows every action

    def _publish_manual_position(self, commander: RobotCommander) -> None:
        try:
            data = commander.position()
        except CommanderError as exc:
            logger.warning("manual: the position could not be read: %s", exc)
            return
        fields = data.fields
        self._bus.publish(
            ManualPosition(
                a=float(fields["A"]),
                b=float(fields["B"]),
                sa=float(fields["SA"]),
                sb=float(fields["SB"]),
                z=str(fields["Z"]),
                homed=commander.homed,
            )
        )

    def _on_hover(self, request: HoverRequest) -> None:
        self._work.put(lambda: self._hover(request))

    def _hover(self, request: HoverRequest) -> None:
        """Take the gripper over a square (or the park point) on the worker: the Maintenance and Calibration tabs measure offsets.

        Only while the FSM is idle. The leg is planned from where the arm stands now (its ``POS``) and checked like a chain leg;
        the Commander then runs it with the checks of a chain (homed, Z at TOP, the arm where the plan assumes).
        """

        def done(ok: bool, detail: str = "") -> None:
            (logger.info if ok else logger.warning)(
                "hover to %s (%+g, %+g): %s", request.target, request.dx, request.dy, detail or ("done" if ok else "refused")
            )
            self._bus.publish(MaintenanceDone(MAINTENANCE_HOVER, ok, detail))

        if self._fsm.state not in MAINTENANCE_STATES:
            done(False, f"not allowed in {self._fsm.state.value}: only while the FSM is idle")
            return
        commander = self._robot_ready()
        if commander is None:
            done(False, self.robot_error or "the ESP32 is not reachable")
            return
        try:
            data = commander.position()
            start = (float(data.fields["A"]), float(data.fields["B"]))
            leg = self._planner.plan_hover(start, request.target, request.dx, request.dy)
            data = commander.hover(leg, f"hover to {request.target}")
        except (MovePlanError, CommanderError) as exc:
            done(False, str(exc))
            return
        done(True, f"A={data.fields['A']} B={data.fields['B']} Z={data.fields['Z']}")

    def _on_measure_offset(self, request: MeasureOffsetRequest) -> None:
        self._work.put(lambda: self._measure_offset(request))

    def _measure_offset(self, request: MeasureOffsetRequest) -> None:
        """Read where the gripper is and say which offset makes the square aim there. Nothing is saved and nothing moves.

        The point is the forward kinematics of the commanded angles. A joint that disagrees with its AS5600 (a lost step) refuses
        the measure: the commanded angles are then not where the gripper is, and an offset taken from them would be wrong.
        """
        square = request.square.strip().lower() if isinstance(request.square, str) else str(request.square)

        def refuse(detail: str) -> None:
            logger.warning("measure %s: %s", square, detail)
            self._bus.publish(MaintenanceDone(MAINTENANCE_MEASURE_OFFSET, False, detail))

        if self._fsm.state not in MAINTENANCE_STATES:
            refuse(f"not allowed in {self._fsm.state.value}: only while the FSM is idle")
            return
        correction_map = self._planner.correction_map
        if correction_map is None:
            refuse("the Move Planner has no CorrectionMap")
            return
        commander = self._robot_ready()
        if commander is None:
            refuse(self.robot_error or "the ESP32 is not reachable")
            return
        if not commander.homed:  # before homing the angles are not where the gripper is
            refuse("homing is required before measuring")
            return
        try:
            data = commander.position()
            tolerance = commander.settings.start_tolerance_deg
            for name in ("A", "B"):
                commanded, measured = float(data.fields[name]), float(data.fields["S" + name])
                if abs(commanded - measured) > tolerance:
                    refuse(
                        f"joint {name} is not where it was sent: commanded {commanded:.3f} but the AS5600 reads {measured:.3f} "
                        f"(tolerance {tolerance:g} deg); home again before measuring"
                    )
                    return
            x, y, dx, dy = self._planner.measure_offset((float(data.fields["A"]), float(data.fields["B"])), square)
        except (MovePlanError, CommanderError, KeyError, ValueError) as exc:
            refuse(str(exc))
            return
        limit = correction_map.max_offset_mm
        within = abs(dx) <= limit and abs(dy) <= limit
        logger.info("measure %s: gripper at (%.3f, %.3f), offset (%+.3f, %+.3f)%s", square, x, y, dx, dy, "" if within else " (over the limit)")
        self._bus.publish(OffsetMeasured(square, x, y, dx, dy, within))

    def _on_set_offsets(self, request: SetOffsetsRequest) -> None:
        self._work.put(lambda: self._set_offsets(request))

    def _set_offsets(self, request: SetOffsetsRequest) -> None:
        """Record offsets in the CorrectionMap and save the file, on the worker, only while the FSM is idle.

        All or nothing: a bad value changes nothing, and a map that cannot be saved is put back as it was (the planner never works
        from offsets that the file does not hold).
        """

        def done(ok: bool, detail: str = "") -> None:
            (logger.info if ok else logger.warning)(
                "set %d offset(s)%s: %s", len(request.offsets), " (replace)" if request.replace else "", detail or ("done" if ok else "refused")
            )
            self._bus.publish(MaintenanceDone(MAINTENANCE_SET_OFFSETS, ok, detail))

        if self._fsm.state not in MAINTENANCE_STATES:
            done(False, f"not allowed in {self._fsm.state.value}: only while the FSM is idle")
            return
        correction_map = self._planner.correction_map
        if correction_map is None:
            done(False, "the Move Planner has no CorrectionMap")
            return
        previous = correction_map.to_dict()
        try:
            correction_map.set_offsets({square: (dx, dy) for square, dx, dy in request.offsets}, replace=request.replace)
        except (CorrectionMapError, TypeError, ValueError) as exc:
            done(False, str(exc))
            return
        try:
            correction_map.save(self._correction_map_path)
        except OSError as exc:
            correction_map.load_dict(previous)
            done(False, f"the CorrectionMap could not be saved to {self._correction_map_path}, so it was not changed: {exc}")
            return
        self._publish_correction_map()
        done(True)

    def _publish_correction_map(self) -> None:
        correction_map = self._planner.correction_map
        if correction_map is None:
            return
        self._bus.publish(
            CorrectionMapChanged(tuple((square, dx, dy) for square, (dx, dy) in correction_map.offsets().items()))
        )

    def _on_load_model(self, request: LoadModelRequest) -> None:
        def job() -> None:
            if self._fsm.state not in MODEL_SWITCH_STATES:
                reason = f"a model can only be switched in IDLE, PAUSED or SETUP_CHECK, not in {self._fsm.state.value}"
                logger.warning("model %s refused: %s", request.path, reason)
                self._bus.publish(ModelLoadFailed(request.path, reason))
                return
            self._vision.load_model(request.path)

        self._work.put(job)

    def _on_use_fallback(self, request: UseFallbackRequest) -> None:
        with self._cv:
            self._fallback_answer = request.accepted
            self._cv.notify_all()
        if self._fsm.state is State.INIT:
            return  # INIT is waiting for this answer and acts on it
        if request.accepted:
            self._work.put(lambda: self._vision.use_fallback())

    def _on_resume_or_new(self, request: ResumeOrNewRequest) -> None:
        with self._cv:
            self._resume_answer = request.resume
            self._cv.notify_all()

    def _on_promotion_choice(self, request: PromotionChoiceRequest) -> None:
        try:
            move = self._vision.resolve_promotion(request.piece)
        except (RuntimeError, ValueError) as exc:
            logger.warning("promotion choice refused: %s", exc)
            return
        self._bus.publish(FsmRequest(Trigger.HUMAN_MOVE, {"move": move}))

    def _on_maintenance(self, request: MaintenanceRequest) -> None:
        self._work.put(lambda: self._maintenance(request.action))

    def _on_settings_changed(self, request: SettingsChanged) -> None:
        self._work.put(lambda: self._apply_settings(request.settings))

    def _apply_settings(self, new: Settings) -> None:
        """Take the settings the Settings tab saved into use. Only while the FSM is idle: nothing is half way then.

        * the Move Planner is built again (geometry, drive, joint limits, grasp angles, layout, CorrectionMap file); the next game's
          zone ledger is made from it;
        * the Commander and the link are dropped and built again from the new ``commander`` / ``link`` / ``serial`` values on the
          next use. The new Commander is not homed, and every game starts with homing (SPEC 7.2).

        Camera, engine and the GUI's own sizes keep what they were started with until the program restarts.
        """

        def answer(ok: bool, detail: str = "") -> None:
            self._bus.publish(SettingsApplied(ok, detail))

        if self._fsm.state not in MAINTENANCE_STATES:
            answer(False, f"not allowed in {self._fsm.state.value}: only while the FSM is idle")
            return
        planner = self._planner
        if not self._planner_injected:
            try:
                planner = build_planner(new, self._correction_map_path)
            except ConfigError as exc:
                answer(False, str(exc))
                return
        self._settings = new
        self._planner = planner
        self._capture_slots = len(new.layout.capture_slots.slots())
        if not self._commander_settings_injected:
            self._commander_settings = None
        self._drop_robot()
        self.robot_error = ""
        self.firmware_check = None
        logger.info("new settings in use; the ESP32 connects again on the next use")
        answer(True)

    def _on_detected_move(self, move: chess.Move) -> None:
        self._bus.publish(FsmRequest(Trigger.HUMAN_MOVE, {"move": move}))

    def _on_camera_lost(self) -> None:
        """A camera that stopped giving frames is an FSM alarm, but only while a game is being set up or played."""
        if self._fsm.state in RUNNING_STATES:
            publish_alarm(self._bus, CAMERA_LOST)
        else:
            logger.warning("camera lost in %s: reported to the GUI only", self._fsm.state.value)

    # ------------------------------------------------------------------ #
    # The worker
    # ------------------------------------------------------------------ #

    def _run(self) -> None:
        while not self._stop.is_set():
            item = self._work.get()
            if item is None or self._stop.is_set():
                return
            if isinstance(item, State):
                if self._fsm.state is not item:  # superseded (an alarm, a pause): the newer state has its own entry
                    continue
                try:
                    self._do(item)
                except Exception as exc:  # noqa: BLE001 - a state must end in a trigger, never in silence
                    logger.exception("the work of %s failed", item.value)
                    self._work_failed(item, exc)
            else:
                try:
                    item()
                except Exception:  # noqa: BLE001
                    logger.exception("a background job failed")

    def _do(self, state: State) -> None:
        handlers: dict[State, _Job] = {
            State.INIT: self._do_init,
            State.CALIBRATE: self._do_calibrate,
            State.HOMING: self._do_homing,
            State.SETUP_CHECK: self._do_setup_check,
            State.WAIT_HUMAN: self._do_wait_human,
            State.COMMIT_HUMAN: self._do_commit_human,
            State.ENGINE_THINK: self._do_engine_think,
            State.PLAN: self._do_plan,
            State.ROBOT_EXEC: self._do_robot_exec,
            State.VERIFY: self._do_verify,
            State.ERROR_RECOVER: self._do_error_recover,
        }
        handler = handlers.get(state)
        if handler is not None:
            handler()

    def _work_failed(self, state: State, exc: Exception) -> None:
        """An unexpected failure: report it with the trigger the state has for failures, or stop the arm."""
        reason = f"{type(exc).__name__}: {exc}"
        if state is State.ENGINE_THINK:
            self._fsm.handle(Trigger.ENGINE_FAILED, reason=reason)
        elif state is State.PLAN:
            self._fsm.handle(Trigger.PLAN_FAILED, reason=reason)
        elif state is State.ROBOT_EXEC:
            self._fsm.handle(Trigger.EXEC_FAILED)
        elif state is State.VERIFY:
            self._fsm.handle(Trigger.VERIFY_FAILED)
        elif state in (State.INIT, State.CALIBRATE, State.HOMING, State.SETUP_CHECK, State.COMMIT_HUMAN):
            self._stop_the_robot(reason)

    def _wait_for(self, predicate: Callable[[], bool]) -> bool:
        """Block until ``predicate`` holds (True) or the owner stops (False). Whoever changes its inputs notifies ``_cv``."""
        with self._cv:
            while not predicate():
                if self._stop.is_set():
                    return False
                self._cv.wait()
        return True

    # ------------------------------------------------------------------ #
    # Alarms and faults raised by this module
    # ------------------------------------------------------------------ #

    def _alarm(self, code: str, reason: str) -> None:
        logger.error("raising alarm %s: %s", code, reason)
        publish_alarm(self._bus, code)

    def _stop_the_robot(self, reason: str) -> None:
        """Something went wrong where the FSM has no failure trigger: stop the arm (the alarm follows) or, with no robot, say so."""
        logger.error("stopping: %s", reason)
        commander = self._commander
        if commander is not None:
            try:
                commander.emergency_stop()  # also raises ALARM ESTOP, even when the command cannot be delivered
                return
            except Exception:  # noqa: BLE001
                logger.exception("the emergency stop failed")
        self._alarm(HB_TIMEOUT, reason)

    def _stop_program(self, reason: str) -> None:
        """Cannot go on (no calibration, no detector): YOLO off. In CALIBRATE and HOMING the shutdown is deferred, so the work is ended too."""
        logger.error("cannot go on: %s; switching YOLO off", reason)
        self._fsm.handle(Trigger.YOLO_OFF)
        if self._fsm.shutdown_pending:
            done = {State.CALIBRATE: Trigger.CALIBRATE_DONE, State.HOMING: Trigger.HOMING_DONE}.get(self._fsm.state)
            if done is not None:
                self._fsm.handle(done)

    # ------------------------------------------------------------------ #
    # The robot
    # ------------------------------------------------------------------ #

    def _connect_robot(self) -> bool:
        """The link and the Commander are up (building them or reconnecting). False, with ``robot_error`` set, when they cannot be."""
        try:
            if self._commander is None:
                settings = self._commander_settings or CommanderSettings.from_settings(self._settings)
                link = self._link_factory()
                link.start()
                commander = RobotCommander(link, self._planner, settings, self._bus)
                commander.start()
                self._link, self._commander = link, commander
                logger.info("ESP32 connected")
                if not self._check_firmware(commander):  # never talk further to a board that runs other firmware than configured
                    self._drop_robot()
                    return False
            elif self._link is not None and self._link.state in (LinkState.STOPPED, LinkState.DISCONNECTED):
                self._link.stop()
                self._link.start()  # the Commander keeps listening; it still demands homing after the alarm of the loss
                logger.info("ESP32 connected again")
            self.robot_error = ""
            return True
        except (ConfigError, TransportError, LinkError, OSError) as exc:
            self.robot_error = str(exc)
            logger.error("the ESP32 is not reachable: %s", exc)
            if self._commander is None and self._link is not None:  # built, but the Commander could not start
                self._link.stop()
                self._link = None
            return False

    def _check_firmware(self, commander: RobotCommander) -> bool:
        """``INFO`` must report ``firmware.version`` and the PC's protocol version. Sets ``robot_error`` and tells the GUI when not."""
        expected = self._expected_firmware if self._expected_firmware is not None else self._settings.firmware.version
        try:
            check = commander.check_firmware(expected)
        except CommanderError as exc:
            self.robot_error = f"INFO failed: {exc}"
            logger.error("the firmware could not be checked: %s", exc)
            return False
        self.firmware_check = check
        self._bus.publish(
            FirmwareChecked(check.ok, check.firmware, check.protocol, check.expected_firmware, check.expected_protocol, "" if check.ok else check.describe())
        )
        if not check.ok:
            self.robot_error = f"{FIRMWARE_MISMATCH}: {check.describe()}"
        return check.ok

    def _drop_robot(self) -> None:
        """Stop and forget the Commander and the link; the next ``_robot_ready`` builds them again."""
        commander, link = self._commander, self._link
        self._commander = self._link = None
        if commander is not None:
            commander.stop()
        if link is not None:
            link.stop()

    def _robot_ready(self) -> Optional[RobotCommander]:
        return self._commander if self._connect_robot() else None

    # ------------------------------------------------------------------ #
    # INIT, CALIBRATE, HOMING, SETUP_CHECK
    # ------------------------------------------------------------------ #

    def _do_init(self) -> None:
        if not self._resume_or_new():
            return
        if not self._init_detector():
            return
        if self._robot_ready() is None:
            self._alarm(HB_TIMEOUT, self.robot_error or "the ESP32 is not reachable")
            return
        if not self._vision.has_camera:
            self._alarm(CAMERA_LOST, "no camera is chosen")
            return
        self._fsm.handle(Trigger.INIT_DONE)

    def _resume_or_new(self) -> bool:
        """The saved game, or a new one (SPEC 7.3: ask when an unfinished game exists). False: the program was stopped."""
        if self._data_dir is None:
            self._adopt(self.game, fresh=False)
            return True
        try:
            saved = GameState.load(self._data_dir, self._bus)
        except PersistenceError as exc:
            self._stop_program(f"the saved game is unreadable: {exc}")
            return False
        unfinished = saved is not None and not saved.is_game_over and (bool(saved.history) or saved.pending_move is not None)
        resume = saved is not None and not saved.is_game_over  # nothing played yet: the saved game is as good as a new one
        if unfinished:
            with self._cv:
                self._resume_answer = None
            self._bus.publish(ResumeOrNewAsked())
            if not self._wait_for(lambda: self._resume_answer is not None or self._fsm.state is not State.INIT):
                return False
            if self._fsm.state is not State.INIT:
                return False
            resume = bool(self._resume_answer)
        try:
            if resume and saved is not None:
                self._adopt(saved, fresh=False)
            else:
                self._adopt(GameState.new_game(self._data_dir, self._bus), fresh=True)
        except PersistenceError as exc:
            self._stop_program(f"the zone ledger is unreadable: {exc}")
            return False
        return True

    def _adopt(self, game: GameState, *, fresh: bool) -> None:
        """Play ``game`` from now on; its zone ledger is reset (a new game) or reconciled with its history (a reloaded one)."""
        self.game = game
        self._fsm.attach_game_state(game)
        self._chain = None
        if self._data_dir is None:
            self._inventory = ZoneInventory.from_history(game.history, self._planner.reserve_pieces)
            return
        self._ledger = ZoneLedger(self._data_dir, self._planner.reserve_pieces, self._capture_slots)
        self._inventory = self._ledger.reset(game.fen()) if fresh else self._ledger.load(game)

    def _fresh_game(self) -> None:
        """NEW_GAME: a fresh position, zones empty (the operator cleared them), shown on the GUI at once."""
        try:
            game = GameState.new_game(self._data_dir, self._bus)
            self._adopt(game, fresh=True)
        except (GameStateError, RuntimeError, OSError) as exc:
            logger.error("cannot start a new game: %s", exc)
            return
        self._bus.publish(GameUpdated(game.fen(), None, None, None, False, None, None))

    def _init_detector(self) -> bool:
        """A detector is chosen: the model of settings.yaml, or the OpenCV fallback when the operator accepts it (SPEC 7.3)."""
        vision = self._vision
        try:
            vision.load_calibration()
        except VisionError as exc:
            logger.warning("%s", exc)  # CALIBRATE refuses to go on without it; the fallback below needs it too
        if vision.detector_chosen:
            return True
        with self._cv:
            self._fallback_answer = None
        model = self._settings.vision.yolo.model_file
        if model is None:
            logger.warning("no YOLO model is configured: the OpenCV fallback is offered")
            self._bus.publish(ModelLoadFailed("", "no model file is configured"))
        elif vision.load_model(str(self._settings.resolve_path(model))):
            return True
        if not self._wait_for(lambda: self._fallback_answer is not None or self._fsm.state is not State.INIT):
            return False
        if self._fsm.state is not State.INIT:
            return False
        if self._fallback_answer and vision.use_fallback():
            return True
        self._stop_program("no detector: the OpenCV fallback was refused or cannot be built")
        return False

    def _do_calibrate(self) -> None:
        try:
            self._vision.load_calibration()
        except VisionError as exc:
            self._stop_program(str(exc))
            return
        self._fsm.handle(Trigger.CALIBRATE_DONE)

    def _do_homing(self) -> None:
        commander = self._robot_ready()
        if commander is None:
            self._alarm(HB_TIMEOUT, self.robot_error or "the ESP32 is not reachable")
            return
        try:
            commander.home()
        except RobotAlarmError:
            return  # the FSM has been told
        except CommanderError as exc:
            self._stop_the_robot(f"homing failed: {exc}")
            return
        self._fsm.handle(Trigger.HOMING_DONE)

    def _do_setup_check(self) -> None:
        """The camera shows the required position (SPEC 7.2); a pending move that the camera shows as made is committed (SPEC 7.1)."""
        grid = self._look_at_board()
        if grid is None:
            self._publish_suspects(())
            return
        game = self.game
        move = game.pending_move
        if move is not None:
            vision_cfg = self._settings.vision
            outcome = classify_pending(
                grid, game.board, game.preview_move(move), vision_cfg.yolo.trusted_confidence, vision_cfg.move_detector.min_trusted_squares
            )
            logger.info("pending move %s: the board shows %s", move.uci(), outcome)
            if outcome == OUTCOME_AFTER:
                self._commit_engine_move(move, self._chain_for(move))  # the camera is compared with the new position below
        wrong, _ = trusted_mismatches(grid, game.board, self._settings.vision.yolo.trusted_confidence)
        self._publish_suspects(square_names(wrong))

    def _chain_for(self, move: chess.Move) -> Optional[MoveChain]:
        """The chain of ``move`` when this run planned it, else ``None`` (the ledger's stored intent, or a new plan, says which slots)."""
        chain = self._chain
        return chain if chain is not None and chain.move_uci == move.uci() else None

    def _look_at_board(self) -> Optional[ObservedGrid]:
        frame = self._vision.latest()
        if frame is None:
            logger.warning("no camera frame to look at the board")
            return None
        try:
            return self._vision.observe(frame)
        except VisionError as exc:
            logger.warning("%s", exc)
            return None

    def _publish_suspects(self, squares: tuple[str, ...]) -> None:
        self._bus.publish(SuspectSquares(squares))

    # ------------------------------------------------------------------ #
    # WAIT_HUMAN, COMMIT_HUMAN
    # ------------------------------------------------------------------ #

    def _do_wait_human(self) -> None:
        """Unlock the Move Detector on the position before the human's move. Without a camera or a detector Confirm is the only way."""
        game = self.game
        if not self._vision.enable(game.board, game.preview_move):
            logger.warning("no automatic move detection: the operator has to confirm the move")

    def _do_commit_human(self) -> None:
        move = self._take_human_move()
        if move is None:
            return
        self.game.commit_move(move, MoveSource.HUMAN)
        self._fsm.handle(Trigger.COMMIT_DONE)

    def _take_human_move(self) -> Optional[chess.Move]:
        """The first legal move offered while COMMIT_HUMAN waits; ``None`` when the state ended first (an alarm) or the owner stopped."""
        game = self.game
        found: list[chess.Move] = []

        def offered() -> bool:
            while self._offers:
                move = self._offers.popleft()
                if move in game.legal_moves:
                    found.append(move)
                    return True
                logger.warning("ignoring %s: not a legal move here", move.uci())
            return self._fsm.state is not State.COMMIT_HUMAN

        if not self._wait_for(offered) or not found:
            return None
        with self._cv:
            self._offers.clear()  # a second request of the same moment (the detector and Confirm) must not outlive this move
        return found[0]

    # ------------------------------------------------------------------ #
    # ENGINE_THINK, PLAN
    # ------------------------------------------------------------------ #

    def _ensure_engine(self) -> EngineLike:
        if self._engine is None:
            self._engine = self._engine_factory()
            if self._mode is not None:
                self._engine.set_mode(self._mode)
        return self._engine

    def _do_engine_think(self) -> None:
        game = self.game
        try:
            move = self._ensure_engine().best_move(game.fen())  # always the FEN of GameState
        except (EngineError, OSError) as exc:
            logger.error("the engine failed: %s", exc)
            self._fsm.handle(Trigger.ENGINE_FAILED, reason=f"engine error: {exc}")
            return
        game.set_pending_move(move)
        self._fsm.handle(Trigger.ENGINE_MOVE_READY)

    def _do_plan(self) -> None:
        game = self.game
        move = game.pending_move
        if move is None:
            self._fsm.handle(Trigger.PLAN_FAILED, reason="there is no pending move")
            return
        try:
            chain = self._planner.plan(game.board, move, self._inventory)
        except MovePlanError as exc:
            logger.error("cannot plan %s: %s", move.uci(), exc)
            self._fsm.handle(Trigger.PLAN_FAILED, reason=f"cannot plan {move.uci()}: {exc}")
            return
        self._chain = chain
        for line in chain.describe():
            logger.info("%s", line)
        self._fsm.handle(Trigger.PLAN_READY)

    # ------------------------------------------------------------------ #
    # ROBOT_EXEC, VERIFY
    # ------------------------------------------------------------------ #

    def _do_robot_exec(self) -> None:
        chain, commander = self._chain, self._commander
        if chain is None or commander is None:
            logger.error("ROBOT_EXEC without %s", "a chain" if chain is None else "a robot connection")
            self._fsm.handle(Trigger.EXEC_FAILED)
            return
        if self._ledger is not None:
            self._ledger.begin_chain(chain, self.game.fen())  # the slots it will fill, on disk BEFORE the first command
        try:
            commander.execute_chain(chain)
        except RobotAlarmError:
            return  # the FSM has been told, before this thread was released
        except _NOTHING_SENT as exc:
            logger.error("the chain was refused before anything was sent: %s", exc)
            if self._ledger is not None:
                self._ledger.cancel_chain()
            self._fsm.handle(Trigger.EXEC_FAILED, arm_safe=True)
            return
        except NotReadyError as exc:  # link down, not homed, arm not at the start point: nothing moved, but the arm needs homing
            logger.error("the chain could not start: %s", exc)
            if self._ledger is not None:
                self._ledger.cancel_chain()
            self._fsm.handle(Trigger.EXEC_FAILED)
            return
        except CommanderError as exc:
            logger.error("the chain failed: %s", exc)
            self._fsm.handle(Trigger.EXEC_FAILED)
            return
        self._fsm.handle(Trigger.EXEC_DONE)

    def _do_verify(self) -> None:
        game, chain, commander = self.game, self._chain, self._commander
        move = game.pending_move
        if chain is None or commander is None or move is None:
            logger.error("VERIFY without a chain, a robot connection or a pending move")
            self._fsm.handle(Trigger.VERIFY_FAILED)
            return
        try:
            commander.park(chain)
        except RobotAlarmError:
            return
        except _NOTHING_SENT as exc:
            logger.error("the park leg was refused before anything was sent: %s", exc)
            self._fsm.handle(Trigger.VERIFY_FAILED, arm_safe=True)
            return
        except CommanderError as exc:
            logger.error("the park leg failed: %s", exc)
            self._fsm.handle(Trigger.VERIFY_FAILED)
            return
        check = self._check_board(game.preview_move(move))
        if not check.ok:
            logger.error("VERIFY failed: %s", check.reason)
            # The chain and the park leg finished: only the board check failed, the arm is safe (no homing needed). ERROR_RECOVER
            # highlights the squares found here (its own entry work runs after this one).
            self._last_suspects = check.suspects
            self._fsm.handle(Trigger.VERIFY_FAILED, arm_safe=True)
            return
        if self._commit_engine_move(move, chain):
            self._fsm.handle(Trigger.VERIFY_OK)

    def _commit_engine_move(self, move: chess.Move, chain: Optional[MoveChain]) -> bool:
        """Commit the pending engine move and its slots: the game first (a crash before the ledger is caught up from the history)."""
        game = self.game
        intent = self._ledger.intent if self._ledger is not None else None
        if chain is None and (intent is None or intent.move_uci != move.uci()):
            # After a restart nothing in memory says which slots this chain filled: plan it again from the position BEFORE the move
            # (the same plan, the same slots), so that the next capture is not dropped on a piece that is already in a slot.
            try:
                chain = self._planner.plan(game.board, move, self._inventory)
            except MovePlanError as exc:
                logger.error("the move was made but which slots it filled cannot be worked out (%s): empty the capture zone", exc)
                return False
        try:
            record = game.commit_move(move, MoveSource.ENGINE)
            if self._ledger is not None:
                self._inventory = self._ledger.commit(chain, game.fen())
            elif chain is not None:
                self._inventory = self._inventory.consume(chain)
        except (GameStateError, PersistenceError) as exc:
            logger.error("cannot commit %s: %s", move.uci(), exc)
            return False
        self._chain = None
        logger.info("engine plays %s", record.san)
        return True

    def _check_board(self, expected: chess.Board) -> BoardCheck:
        """Look at the board with the arm parked: it must show ``expected`` on every trusted square, in ``stable_frames`` fresh frames in a row."""
        vision, cfg = self._vision, self._settings.vision
        first = vision.latest()
        if first is None or not vision.observer_ready:
            return BoardCheck(False, "there is no camera frame or no detector to check the board with")
        need = cfg.move_detector.stable_frames
        seen = first.sequence + 1  # a frame exposed while the arm was still moving does not count
        good = frames = 0
        deadline = time.monotonic() + self._camera_timeout_s
        while good < need:
            if self._stop.is_set():
                return BoardCheck(False, "stopped")
            frame = vision.latest()
            if frame is None or frame.sequence <= seen:
                if time.monotonic() > deadline:
                    return BoardCheck(False, "the camera gave no new frame")
                self._stop.wait(self._poll_s)
                continue
            seen, deadline = frame.sequence, time.monotonic() + self._camera_timeout_s
            frames += 1
            if frames > 2 * need:
                return BoardCheck(False, "the board did not hold still")
            try:
                grid = vision.observe(frame)
            except VisionError as exc:
                return BoardCheck(False, str(exc))
            if grid.gripper_on_board:
                return BoardCheck(False, "the gripper is still in view")
            if grid.hand_on_board:
                good = 0  # a hand over the board: wait for it to go
                continue
            wrong, trusted = trusted_mismatches(grid, expected, cfg.yolo.trusted_confidence)
            if trusted < cfg.move_detector.min_trusted_squares:
                return BoardCheck(False, f"only {trusted} squares could be checked")
            if wrong:
                names = square_names(wrong)
                return BoardCheck(False, f"suspect squares: {', '.join(names)}", names)
            good += 1
        return BoardCheck(True)

    # ------------------------------------------------------------------ #
    # ERROR_RECOVER
    # ------------------------------------------------------------------ #

    def _do_error_recover(self) -> None:
        """Highlight the suspect squares (SPEC 7.2): what VERIFY found, else where the camera and the game disagree."""
        suspects, self._last_suspects = self._last_suspects, None
        if suspects is not None:
            self._bus.publish(SuspectSquares(suspects))
            return
        grid = self._look_at_board()
        if grid is None:
            return
        board = self.game.board
        wrong, _ = trusted_mismatches(grid, board, self._settings.vision.yolo.trusted_confidence)
        self._bus.publish(SuspectSquares(square_names(wrong)))

    # ------------------------------------------------------------------ #
    # Maintenance
    # ------------------------------------------------------------------ #

    def _maintenance(self, action: str) -> None:
        def done(ok: bool, detail: str = "") -> None:
            self._bus.publish(MaintenanceDone(action, ok, detail))

        if action == MAINTENANCE_SHOW_CORRECTION_MAP:  # only reads: any state
            self._publish_correction_map()
            done(True)
        elif self._fsm.state not in MAINTENANCE_STATES:
            done(False, f"not allowed in {self._fsm.state.value}: only while the FSM is idle")
        elif action == MAINTENANCE_CHECK_CONNECTIONS:
            esp32, esp32_detail = self._probe_robot()
            self._bus.publish(
                ConnectionReport(esp32=esp32, camera=self._probe_camera(), engine=self._probe_engine(), esp32_detail=esp32_detail)
            )
            done(True)
        elif action == MAINTENANCE_REHOME:
            commander = self._robot_ready()
            if commander is None:
                done(False, self.robot_error or "the ESP32 is not reachable")
                return
            try:
                commander.home()
            except CommanderError as exc:
                done(False, str(exc))
                return
            done(True)
        elif action == MAINTENANCE_RESET_CORRECTION_MAP:
            correction_map = self._planner.correction_map
            if correction_map is None:
                done(False, "the Move Planner has no CorrectionMap")
                return
            try:
                correction_map.reset()
                correction_map.save(self._correction_map_path)
            except OSError as exc:
                done(False, f"the CorrectionMap was reset but could not be saved to {self._correction_map_path}: {exc}")
                return
            self._publish_correction_map()
            done(True)
        else:
            done(False, f"unknown action {action!r}")

    def _probe_robot(self) -> tuple[bool, str]:
        """(answers, why not): a real round trip (POS) and the firmware check (INFO); ``why`` is "" unless the board must not be used."""
        commander = self._robot_ready()
        if commander is None:
            return False, self.robot_error if self.robot_error.startswith(FIRMWARE_MISMATCH) else ""
        try:
            commander.position()  # a real round trip, not just an open port
        except CommanderError:
            return False, ""
        if not self._check_firmware(commander):
            return False, self.robot_error
        return True, ""

    def _probe_camera(self) -> bool:
        return self._vision.has_camera and not self._vision.camera_lost and self._vision.latest() is not None

    def _probe_engine(self) -> bool:
        try:
            self._ensure_engine().best_move(chess.STARTING_FEN)
        except (EngineError, OSError) as exc:
            logger.warning("the engine does not answer: %s", exc)
            return False
        return True

