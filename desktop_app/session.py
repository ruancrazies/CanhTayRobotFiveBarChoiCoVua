"""Demo session: a stand-in for the robot, the camera and the engine, so the GUI can be played end to end without hardware.

It does what the console runner does, but event driven: it listens to the FSM state on the Event Bus, does the work of that
state with stubs (homing, the engine's reply, the robot's chain, the board check) and reports the outcome with a trigger. The
GUI talks to it only through the bus, exactly as it will talk to the real owner of the hardware in the integration phase.

Nothing here moves a real arm. The engine is Stockfish when it can be started, else a random legal move. The work runs in
its own thread (the GUI thread is never blocked); ``gui.demo.step_ms`` is the pause between steps.
"""

from __future__ import annotations

import logging
import queue
import random
import threading
from typing import Optional

import chess

from desktop_app.core.engine import Engine, EngineError, engine_config_from_settings
from desktop_app.core.event_bus import EventBus
from desktop_app.core.fsm import Fsm, FsmRequest, State, StateChanged, Trigger
from desktop_app.core.game_state import GameState, GameStateError, MoveSource, take_back_plies
from desktop_app.core.ui_requests import (
    MAINTENANCE_CHECK_CONNECTIONS,
    MAINTENANCE_HOVER,
    MAINTENANCE_MEASURE_OFFSET,
    MAINTENANCE_RESET_CORRECTION_MAP,
    MAINTENANCE_SET_OFFSETS,
    MAINTENANCE_SHOW_CORRECTION_MAP,
    ConnectionReport,
    CorrectionMapChanged,
    DemoStartRequest,
    EmergencyStopRequest,
    HoverRequest,
    MeasureOffsetRequest,
    OffsetMeasured,
    JogRequest,
    LoadModelRequest,
    MaintenanceDone,
    MaintenanceRequest,
    ModelLoadFailed,
    SelectCameraRequest,
    SetModeRequest,
    SetOffsetsRequest,
    TakeBackRequest,
)
from desktop_app.kinematics.correction_map import CorrectionMap, CorrectionMapError
from desktop_app.kinematics.dimension import BoardGeometry
from desktop_app.utils.settings import Settings, to_seconds

logger = logging.getLogger(__name__)


class DemoSession:
    """Does the work of every FSM state with stubs. Create it after the FSM; call ``start`` and, at the end, ``stop``."""

    def __init__(self, bus: EventBus, fsm: Fsm, game: GameState, settings: Settings, *, use_stockfish: bool = True) -> None:
        self._bus = bus
        self._fsm = fsm
        self.game = game
        self._settings = settings
        self._step_s = to_seconds(settings.gui.demo.step_ms)
        self._engine: Optional[Engine] = None
        self._mode: Optional[str] = None
        if use_stockfish:
            try:
                self._engine = Engine(engine_config_from_settings(settings), bus=bus)
            except (EngineError, OSError) as exc:
                logger.info("demo: no Stockfish (%s), the engine plays random legal moves", exc)
        # The demo keeps its offsets in memory only: it must never write the operator's real correction map file.
        self._centres = BoardGeometry.from_config(settings).all_square_centers()
        self._correction_map = CorrectionMap.from_settings(self._centres, settings)
        self._probe: tuple[str, float, float] = ("", 0.0, 0.0)  # where the demo's imaginary gripper last hovered: (square, dx, dy)
        self._work: "queue.Queue[Optional[State]]" = queue.Queue()
        self._human_move: Optional[chess.Move] = None
        self._human_move_lock = threading.Lock()
        self._human_move_set = threading.Event()  # the FSM sees HUMAN_MOVE a moment before this class records its move
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._start_color: Optional[chess.Color] = None  # a one-click start (DemoStartRequest) waiting for SETUP_CHECK
        self._start_lock = threading.Lock()
        self._subscriptions = [
            bus.subscribe(StateChanged, self._on_state_changed),
            bus.subscribe(FsmRequest, self._on_fsm_request),
            bus.subscribe(EmergencyStopRequest, lambda _r: logger.warning("demo: ESTOP (no robot to stop)")),
            bus.subscribe(SetModeRequest, self._on_mode),
            bus.subscribe(SelectCameraRequest, lambda r: logger.info("demo: camera %s (index %d) chosen", r.name, r.index)),
            bus.subscribe(JogRequest, lambda r: logger.info("demo: jog %s by %g", r.axis, r.delta)),
            bus.subscribe(LoadModelRequest, lambda r: bus.publish(ModelLoadFailed(r.path, "the demo has no detector"))),
            bus.subscribe(HoverRequest, self._on_hover),
            bus.subscribe(MeasureOffsetRequest, self._on_measure_offset),
            bus.subscribe(SetOffsetsRequest, self._on_set_offsets),
            bus.subscribe(MaintenanceRequest, self._on_maintenance),
            bus.subscribe(TakeBackRequest, self._on_take_back),
            bus.subscribe(DemoStartRequest, self._on_demo_start),
        ]

    # ------------------------------------------------------------------ #

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name="demo-session", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._human_move_set.set()  # frees a worker waiting for a move
        self._work.put(None)
        if self._thread is not None:
            self._thread.join()
            self._thread = None
        for subscription in self._subscriptions:
            subscription.cancel()
        if self._engine is not None:
            self._engine.close()

    # ------------------------------------------------------------------ #
    # Bus
    # ------------------------------------------------------------------ #

    def _on_state_changed(self, event: StateChanged) -> None:
        if event.trigger is Trigger.NEW_GAME:  # a new game: a fresh position for the next SETUP_CHECK
            self.game = GameState(bus=self._bus)
            self._fsm.attach_game_state(self.game)
        self._work.put(event.current)

    def _on_fsm_request(self, request: FsmRequest) -> None:
        if request.trigger is Trigger.HUMAN_MOVE:
            with self._human_move_lock:
                self._human_move = request.payload.get("move")
            self._human_move_set.set()

    def _on_demo_start(self, request: DemoStartRequest) -> None:
        """One click starts a game: switch the system on when it is off (the demo has no camera or model to choose)."""
        state = self._fsm.state
        if state is State.SETUP_CHECK:
            self._fsm.handle(Trigger.START, human_color=request.human_color)
        elif state is State.IDLE:
            with self._start_lock:
                self._start_color = request.human_color
            self._fsm.handle(Trigger.YOLO_ON)
        else:
            logger.info("demo: start ignored in %s", state.value)

    def _on_take_back(self, _request: TakeBackRequest) -> None:
        """Undo the human's last move and the engine's answer; only while the human is to move."""
        if self._fsm.state is not State.WAIT_HUMAN:
            logger.info("demo: take back ignored in %s", self._fsm.state.value)
            return
        plies = take_back_plies(self.game.history, self._fsm.human_color)
        if plies == 0:
            logger.info("demo: nothing to take back")
            return
        try:
            self.game.take_back(plies)
        except GameStateError as exc:
            logger.warning("demo: take back refused: %s", exc)

    def _on_mode(self, request: SetModeRequest) -> None:
        self._mode = request.mode
        if self._engine is not None:
            try:
                self._engine.set_mode(request.mode)
            except EngineError as exc:
                logger.warning("demo: mode %s refused: %s", request.mode, exc)

    def _on_maintenance(self, request: MaintenanceRequest) -> None:
        if request.action == MAINTENANCE_CHECK_CONNECTIONS:
            self._bus.publish(ConnectionReport(esp32=False, camera=False, engine=self._engine is not None))
        elif request.action == MAINTENANCE_RESET_CORRECTION_MAP:
            self._correction_map.reset()
            self._publish_correction_map()
        elif request.action == MAINTENANCE_SHOW_CORRECTION_MAP:
            self._publish_correction_map()
        self._bus.publish(MaintenanceDone(request.action, ok=True, detail="demo"))

    def _on_hover(self, request: HoverRequest) -> None:
        logger.info("demo: hover to %s (%+g, %+g)", request.target, request.dx, request.dy)
        self._probe = (request.target, request.dx, request.dy)
        self._bus.publish(MaintenanceDone(MAINTENANCE_HOVER, ok=True, detail="demo"))

    def _on_measure_offset(self, request: MeasureOffsetRequest) -> None:
        square = request.square.strip().lower() if isinstance(request.square, str) else str(request.square)
        if square not in self._centres:
            self._bus.publish(MaintenanceDone(MAINTENANCE_MEASURE_OFFSET, ok=False, detail=f"unknown square {square!r}"))
            return
        target, dx, dy = self._probe
        if target != square:  # the imaginary gripper is elsewhere: it stands over the geometric centre of the square
            dx = dy = 0.0
        cx, cy = self._centres[square]
        limit = self._correction_map.max_offset_mm
        self._bus.publish(OffsetMeasured(square, cx + dx, cy + dy, dx, dy, abs(dx) <= limit and abs(dy) <= limit))

    def _on_set_offsets(self, request: SetOffsetsRequest) -> None:
        try:
            self._correction_map.set_offsets({s: (dx, dy) for s, dx, dy in request.offsets}, replace=request.replace)
        except (CorrectionMapError, TypeError, ValueError) as exc:
            self._bus.publish(MaintenanceDone(MAINTENANCE_SET_OFFSETS, ok=False, detail=str(exc)))
            return
        self._publish_correction_map()
        self._bus.publish(MaintenanceDone(MAINTENANCE_SET_OFFSETS, ok=True, detail="demo"))

    def _publish_correction_map(self) -> None:
        offsets = self._correction_map.offsets()
        self._bus.publish(CorrectionMapChanged(tuple((square, dx, dy) for square, (dx, dy) in offsets.items())))

    # ------------------------------------------------------------------ #
    # Work of the states
    # ------------------------------------------------------------------ #

    def _run(self) -> None:
        while not self._stop.is_set():
            state = self._work.get()
            if state is None or self._stop.is_set():
                return
            if self._fsm.state is not state:  # superseded (an alarm, a pause): the newer state has its own entry
                continue
            self._pause()
            if self._fsm.state is not state:
                continue
            try:
                self._do(state)
            except Exception:  # noqa: BLE001 - a demo worker must report, not die silently
                logger.exception("demo: the work of %s failed", state.value)

    def _pause(self) -> None:
        self._stop.wait(self._step_s)

    def _do(self, state: State) -> None:
        fsm, game = self._fsm, self.game
        if state is State.INIT:
            fsm.handle(Trigger.INIT_DONE)
        elif state is State.CALIBRATE:
            fsm.handle(Trigger.CALIBRATE_DONE)
        elif state is State.HOMING:
            fsm.handle(Trigger.HOMING_DONE)
        elif state is State.SETUP_CHECK:
            with self._start_lock:
                color, self._start_color = self._start_color, None
            if color is not None:  # the one-click start that switched the system on
                fsm.handle(Trigger.START, human_color=color)
        elif state is State.COMMIT_HUMAN:
            self._commit_human()
        elif state is State.ENGINE_THINK:
            game.set_pending_move(self._engine_move())
            fsm.handle(Trigger.ENGINE_MOVE_READY)
        elif state is State.PLAN:
            fsm.handle(Trigger.PLAN_READY)
        elif state is State.ROBOT_EXEC:
            fsm.handle(Trigger.EXEC_DONE)
        elif state is State.VERIFY:
            move = game.pending_move
            if move is not None:
                game.commit_move(move, MoveSource.ENGINE)
            fsm.handle(Trigger.VERIFY_OK)

    def _commit_human(self) -> None:
        self._human_move_set.wait()
        self._human_move_set.clear()
        with self._human_move_lock:
            move, self._human_move = self._human_move, None
        if move is None:
            logger.warning("demo: COMMIT_HUMAN without a move")
            return
        self.game.commit_move(move, MoveSource.HUMAN)
        self._fsm.handle(Trigger.COMMIT_DONE)

    def _engine_move(self) -> chess.Move:
        if self._engine is not None:
            try:
                return self._engine.best_move(self.game.fen())
            except EngineError as exc:
                logger.warning("demo: the engine failed (%s), playing a random move", exc)
        return random.choice(self.game.legal_moves)
