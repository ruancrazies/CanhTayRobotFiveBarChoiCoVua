"""Which control is enabled in which FSM state (SPEC 11.1). Pure logic: no Qt, so it is tested without a display.

The FSM decides what it accepts; the GUI only mirrors that. To keep the two from drifting apart, every rule below reads the
FSM's own tables (``TRANSITIONS``, the deferrable-state sets) instead of repeating them, and tests/test_gui_button_policy.py
checks the result against ``Fsm.can_accept`` for every state.

Some controls have no FSM trigger behind them and follow SPEC rules instead. The FSM holds those rules too, as the
selection sets ``MODEL_SWITCH_STATES``, ``CAMERA_SELECT_STATES``, ``SIDE_SELECT_STATES``, ``MODE_SELECT_STATES`` and
``MAINTENANCE_STATES``, so there is one place that says so and this module only reads them:

* camera selection and model loading (SPEC 8.1 and 8.2): never while the arm moves or while a move is being detected;
  a model only in IDLE, PAUSED or SETUP_CHECK;
* the engine mode (SPEC 9): a new mode takes effect from the next engine move, so it may change whenever the engine is
  not in the middle of one.

The Emergency Stop is not in ``ControlStates`` on purpose: it has no state in which it is off.
"""

from __future__ import annotations

from dataclasses import dataclass

from desktop_app.core.fsm import (
    CAMERA_SELECT_STATES,
    DEFERRABLE_PAUSE_STATES,
    MAINTENANCE_STATES,
    MODE_SELECT_STATES,
    MODEL_SWITCH_STATES,
    SIDE_SELECT_STATES,
    TRANSITIONS,
    State,
    Trigger,
)


@dataclass(frozen=True)
class ControlFlags:
    """Facts besides the FSM state that decide a control. All come from the Event Bus or from GameState."""

    pause_pending: bool = False  # a pause was accepted and waits for the step to finish
    homing_required: bool = False  # ERROR_RECOVER: Resync leads to HOMING
    pending_move: bool = False  # GameState holds an engine move that is not committed
    human_move_ready: bool = False  # a legal move is selected on the board or offered by the detector
    has_moves: bool = False  # the game has at least one committed move
    demo: bool = False  # the GUI runs behind the demo session (--demo): one-click start, take back instead of Confirm
    can_take_back: bool = False  # the human has a move to play again (``game_state.take_back_plies`` > 0)


@dataclass(frozen=True)
class ControlStates:
    """One flag per control. ``*_label`` fields say which of two captions a toggle shows."""

    yolo_switch: bool
    yolo_on: bool  # the switch shows "on" (every state but IDLE)
    camera: bool
    refresh_cameras: bool
    model: bool
    browse_model: bool
    mode: bool
    side: bool
    start: bool
    start_is_retry: bool  # Start redoes a pending move (shown as "Retry")
    pause_resume: bool
    pause_resume_is_resume: bool
    new_game: bool
    confirm: bool
    take_back: bool  # demo only: undo the human's last move and the engine's answer
    resync: bool
    resync_is_rehome: bool  # Resync will home first (shown as "Homing again")
    save_pgn: bool


def controls_for(state: State, flags: ControlFlags = ControlFlags()) -> ControlStates:
    """The enabled controls for ``state``."""
    can_pause = state is State.WAIT_HUMAN or state in DEFERRABLE_PAUSE_STATES
    can_resume = state is State.PAUSED or flags.pause_pending
    can_confirm = (state, Trigger.HUMAN_MOVE) in TRANSITIONS and flags.human_move_ready
    in_error = (state, Trigger.RESYNC) in TRANSITIONS
    can_start = (state, Trigger.START) in TRANSITIONS
    if flags.demo and state is State.IDLE:
        can_start = True  # the demo session switches the system on by itself (DemoStartRequest): no YOLO switch needed
    return ControlStates(
        yolo_switch=True,  # YOLO_ON in IDLE, YOLO_OFF everywhere else (deferred while a chain runs)
        yolo_on=state is not State.IDLE,
        camera=state in CAMERA_SELECT_STATES,
        refresh_cameras=state in CAMERA_SELECT_STATES,
        model=state in MODEL_SWITCH_STATES,
        browse_model=state in MODEL_SWITCH_STATES,
        mode=state in MODE_SELECT_STATES,
        side=state in SIDE_SELECT_STATES,
        start=can_start,
        start_is_retry=can_start and flags.pending_move,
        pause_resume=can_pause or can_resume,
        pause_resume_is_resume=can_resume,
        new_game=(state, Trigger.NEW_GAME) in TRANSITIONS,
        confirm=can_confirm,
        take_back=flags.demo and state is State.WAIT_HUMAN and flags.can_take_back,
        resync=in_error,
        resync_is_rehome=in_error and flags.homing_required,
        save_pgn=flags.has_moves,
    )


def jog_enabled(state: State) -> bool:
    """Jog, reset the CorrectionMap and re-home by hand: only while the program is off (IDLE, SPEC 11.1)."""
    return state in MAINTENANCE_STATES


def calibration_editable(state: State) -> bool:
    """Picking and saving the board corners, restoring a backup, checking the links: where the arm is at rest and no move is
    being detected (the same states as the camera choice)."""
    return state in CAMERA_SELECT_STATES


def settings_editable(state: State) -> bool:
    """Saving the Settings tab: only while the program is off (IDLE); the owner of the robot applies a change only then."""
    return state in MAINTENANCE_STATES
