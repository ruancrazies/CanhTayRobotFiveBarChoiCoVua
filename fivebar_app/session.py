"""The simulated robot: ``DemoSession`` (engine, homing and board check as stubs) whose ROBOT_EXEC plays the arm motion on the bus.

The session remembers the last ``ArmPose`` seen on the bus, so an arm left elsewhere by the manual control is first brought back to
the rest point: during HOMING (like the real homing) and, if needed, at the start of a move. ``set_planner`` swaps the arm
dimensions (the "Kích thước cánh tay" tab does it while the program is off).

The real arm: with a ``RealArm`` (bench-test firmware connected) and ``use_real_arm`` switched on (the "Dùng cánh tay thật" box
of the Play tab), HOMING and ROBOT_EXEC run on the hardware instead of the drawing: homing opens the gripper, raises Z to the top
switch and brings the joints to the rest point; a move plays the same planned frames on the motors (``fivebar_app.real_arm``).
A hardware failure raises the matching alarm (the FSM goes to ERROR_RECOVER and asks for homing).
"""

from __future__ import annotations

import logging
import threading
from typing import Optional

from desktop_app.core.event_bus import EventBus
from desktop_app.core.fsm import Fsm, State, Trigger
from desktop_app.core.game_state import GameState
from desktop_app.session import DemoSession
from desktop_app.utils.settings import Settings
from fivebar_app.arm_events import ArmPose
from fivebar_app.arm_motion import ArmMotionPlanner, MotionPlanError
from fivebar_app.real_arm import ALARM_NO_POSITION, STOPPED, RealArm, grip_angles

logger = logging.getLogger(__name__)


class FiveBarSession(DemoSession):
    def __init__(
        self,
        bus: EventBus,
        fsm: Fsm,
        game: GameState,
        settings: Settings,
        planner: ArmMotionPlanner,
        *,
        use_stockfish: bool = True,
        real_arm: Optional[RealArm] = None,
    ) -> None:
        super().__init__(bus, fsm, game, settings, use_stockfish=use_stockfish)
        self._settings = settings
        self._planner = planner
        self.real_arm = real_arm
        self.use_real_arm = False  # set by the Play tab, only while the program is off
        self._pose_lock = threading.Lock()
        self._last_pose: Optional[ArmPose] = None
        self._subscriptions.append(bus.subscribe(ArmPose, self._on_pose))

    @property
    def planner(self) -> ArmMotionPlanner:
        return self._planner

    @property
    def real_arm_active(self) -> bool:
        return self.use_real_arm and self.real_arm is not None

    def set_planner(self, planner: ArmMotionPlanner) -> None:
        """Use other arm dimensions from the next motion on (call it only while no motion plays: the program is off)."""
        self._planner = planner
        if self.real_arm is not None:
            self.real_arm.kinematics = planner.kinematics
        with self._pose_lock:
            self._last_pose = None  # the window publishes the rest pose of the new dimensions

    def _on_pose(self, pose: ArmPose) -> None:
        with self._pose_lock:
            self._last_pose = pose

    @property
    def last_pose(self) -> Optional[ArmPose]:
        with self._pose_lock:
            return self._last_pose

    def _do(self, state: State) -> None:
        if self.real_arm_active and state in (State.ROBOT_EXEC, State.HOMING):
            try:
                self._do_real(state)
            except Exception as exc:  # noqa: BLE001 - otherwise the FSM would stay in HOMING / ROBOT_EXEC with every button off
                logger.exception("real arm: %s crashed: %s", state.value, exc)
                if self.real_arm is not None:
                    self.real_arm.drive.halt()
                if self._fsm.state is state:
                    self._fsm.handle(Trigger.ALARM, alarm=ALARM_NO_POSITION)
        elif state is State.ROBOT_EXEC:
            self._play_arm_motion()
        elif state is State.HOMING:
            if self._play(self._planner.poses_to_rest(self.last_pose), State.HOMING):
                super()._do(state)
        else:
            super()._do(state)

    def _do_real(self, state: State) -> None:
        """HOMING or ROBOT_EXEC on the real arm; a failure is an alarm, leaving the state (Emergency Stop) stays silent."""
        arm = self.real_arm
        assert arm is not None
        stopped = lambda: self._stop.is_set() or self._fsm.state is not state  # noqa: E731
        if state is State.HOMING:
            result = arm.home(self._planner.rest_pose(), stopped)
            if result is None and self._fsm.state is State.HOMING:
                self._bus.publish(self._planner.rest_pose())
                super()._do(state)  # HOMING_DONE
        else:
            move = self.game.pending_move
            result = None
            if move is None:
                logger.warning("real arm: ROBOT_EXEC without a pending move")
            else:
                board = self.game.board
                try:
                    poses = self._planner.poses_for_move(board, move, start=arm.pose() or self.last_pose)
                except MotionPlanError as exc:
                    logger.error("real arm: cannot plan %s: %s", move.uci(), exc)
                    poses = []
                logger.info("real arm: playing %s (%d frames)", move.uci(), len(poses))
                result = arm.run(poses, grip_angles(board, move, self._settings), stopped, move.uci())
            if result is None and self._fsm.state is State.ROBOT_EXEC:
                self._fsm.handle(Trigger.EXEC_DONE)
        if result is not None and result != STOPPED and self._fsm.state is state:
            logger.error("real arm: %s failed: %s", state.value, result)
            self._fsm.handle(Trigger.ALARM, alarm=result)

    def _play(self, poses: list[ArmPose], state: State) -> bool:
        """Publish the frames; False when the state was left on the way (Emergency Stop, pause, program off)."""
        for pose in poses:
            if self._stop.is_set() or self._fsm.state is not state:
                return False
            self._bus.publish(pose)
            self._stop.wait(self._planner.frame_s)
        return self._fsm.state is state

    def _play_arm_motion(self) -> None:
        """Publish one ``ArmPose`` per frame, then report EXEC_DONE. Stops silently when the state is left (Emergency Stop, pause)."""
        move = self.game.pending_move
        if move is None:
            logger.warning("arm motion: ROBOT_EXEC without a pending move")
        else:
            try:
                poses = self._planner.poses_for_move(self.game.board, move, start=self.last_pose)
            except MotionPlanError as exc:
                logger.error("arm motion: cannot plan %s: %s", move.uci(), exc)
                poses = []
            if not self._play(poses, State.ROBOT_EXEC):
                return
        if self._fsm.state is State.ROBOT_EXEC:
            self._fsm.handle(Trigger.EXEC_DONE)
