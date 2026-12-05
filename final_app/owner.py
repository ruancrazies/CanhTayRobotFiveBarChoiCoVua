"""The owner of the real hardware in the final application: ``desktop_app.hardware_owner.HardwareOwner`` with the robot replaced.

Everything about the game is the one of chessrobot (``desktop_app``): the engine, the Move Planner (capture slots, reserve slots,
CorrectionMap, zone ledger), the camera, YOLO / the OpenCV fallback, the Move Detector, SETUP_CHECK and VERIFY with the camera,
ERROR_RECOVER, resume of an unfinished game. Only the robot differs: instead of the Robot Commander on the chessrobot firmware, the
abstract steps of each chain run on ``BenchRobot`` (the firmware of ``firmware/``, the bench-test firmware):

* HOMING: open the gripper, raise Z to the TOP switch, go to the park position (``BenchRobot.home``);
* ROBOT_EXEC: every step of the chain (``BenchRobot.run_steps``); VERIFY: the park leg, then the camera check of chessrobot;
* the hover and the offset measure of the Calibration tab, its re-home button and "check connections".

A hardware failure is an FSM alarm (``Z_TIMEOUT``, ``LIMIT_Z``, ``STEP_LOSS``, ``HB_TIMEOUT``, ``SENSOR_FAULT``): ERROR_RECOVER, homing
required. The Manual / Maintenance requests of chessrobot are refused: the manual control tab of this application drives the arm.
"""

from __future__ import annotations

import logging
from typing import Callable, Optional

from desktop_app.core.fsm import MAINTENANCE_STATES, State, Trigger
from desktop_app.core.move_planner import MovePlanError
from desktop_app.core.ui_requests import (
    MAINTENANCE_CHECK_CONNECTIONS,
    MAINTENANCE_HOVER,
    MAINTENANCE_JOG,
    MAINTENANCE_MEASURE_OFFSET,
    MAINTENANCE_REHOME,
    ConnectionReport,
    HoverRequest,
    JogRequest,
    MaintenanceDone,
    ManualDone,
    ManualRequest,
    MeasureOffsetRequest,
    OffsetMeasured,
)
from desktop_app.hardware_owner import HB_TIMEOUT, HardwareOwner
from desktop_app.utils.settings import Settings
from fivebar_app.real_arm import ALARM_NO_POSITION, STOPPED
from final_app.robot import BenchRobot

logger = logging.getLogger(__name__)

ESTOP = "ESTOP"


class FinalOwner(HardwareOwner):
    def __init__(self, bus, fsm, game, settings: Settings, *, robot: BenchRobot, **kwargs) -> None:  # type: ignore[no-untyped-def]
        self.robot = robot
        super().__init__(bus, fsm, game, settings, **kwargs)
        self._warned_placeholders = False

    # ------------------------------------------------------------------ #
    # The robot connection
    # ------------------------------------------------------------------ #

    def _connect_robot(self) -> bool:
        problem = self.robot.why_not_ready()
        self.robot_error = problem
        return not problem

    def _drop_robot(self) -> None:
        return None  # the monitor keeps the port; nothing to rebuild

    def _robot_ready(self):  # type: ignore[override]
        return self.robot if self._connect_robot() else None

    def _on_emergency_stop(self, _request) -> None:  # type: ignore[no-untyped-def]
        self.robot.halt()  # StepperDrive and ManualArm stop on the same request; this is the safety net

    def _stop_the_robot(self, reason: str) -> None:
        logger.error("stopping: %s", reason)
        self.robot.halt()
        self._alarm(ESTOP if self.robot.connected else HB_TIMEOUT, reason)

    def _stopped_unless(self, state: State) -> Callable[[], bool]:
        return lambda: self._stop.is_set() or self._fsm.state is not state

    def _report(self, result: Optional[str], state: State) -> bool:
        """True when the motion finished; an alarm otherwise (nothing when the state was left: Emergency Stop, pause, program off)."""
        if result is None:
            return True
        if result != STOPPED and self._fsm.state is state:
            self._alarm(result, f"{state.value}: the hardware reported {result}")
        return False

    def _warn_placeholders(self) -> None:
        if self._warned_placeholders:
            return
        self._warned_placeholders = True
        placeholders = self._planner.placeholders()
        if placeholders:
            logger.warning(
                "the chain uses values still marked as assumed in settings.yaml (%s): check them in the hardware configuration tab",
                ", ".join(placeholders),
            )

    # ------------------------------------------------------------------ #
    # HOMING, ROBOT_EXEC, VERIFY
    # ------------------------------------------------------------------ #

    def _do_homing(self) -> None:
        if self._robot_ready() is None:
            self._alarm(HB_TIMEOUT, self.robot_error or "the ESP32 is not reachable")
            return
        result = self.robot.home(self._stopped_unless(State.HOMING))
        if self._report(result, State.HOMING) and self._fsm.state is State.HOMING:
            self._fsm.handle(Trigger.HOMING_DONE)

    def _do_robot_exec(self) -> None:
        chain = self._chain
        if chain is None:
            logger.error("ROBOT_EXEC without a chain")
            self._fsm.handle(Trigger.EXEC_FAILED, arm_safe=True)
            return
        if self._robot_ready() is None or not self.robot.synced:
            reason = self.robot_error or "the joints are not synced"
            logger.error("the chain could not start: %s", reason)
            self._alarm(HB_TIMEOUT if self.robot_error else ALARM_NO_POSITION, reason)
            return
        self._warn_placeholders()
        if self._ledger is not None:
            self._ledger.begin_chain(chain, self.game.fen())  # the slots it will fill, on disk BEFORE the first command
        for line in chain.describe():
            logger.info("%s", line)
        result = self.robot.run_steps(chain.steps, self._stopped_unless(State.ROBOT_EXEC), chain.move_uci)
        if self._report(result, State.ROBOT_EXEC) and self._fsm.state is State.ROBOT_EXEC:
            self._fsm.handle(Trigger.EXEC_DONE)

    def _do_verify(self) -> None:
        game, chain = self.game, self._chain
        move = game.pending_move
        if chain is None or move is None:
            logger.error("VERIFY without a chain or a pending move")
            self._fsm.handle(Trigger.VERIFY_FAILED)
            return
        result = self.robot.run_steps((chain.park_leg,), self._stopped_unless(State.VERIFY), f"park after {chain.move_uci}")
        if not self._report(result, State.VERIFY):
            return
        check = self._check_board(game.preview_move(move))
        if not check.ok:
            logger.error("VERIFY failed: %s", check.reason)
            self._last_suspects = check.suspects
            self._fsm.handle(Trigger.VERIFY_FAILED, arm_safe=True)
            return
        if self._commit_engine_move(move, chain):
            self._fsm.handle(Trigger.VERIFY_OK)

    # ------------------------------------------------------------------ #
    # Requests of the Calibration tab (hover, measure, re-home, connections)
    # ------------------------------------------------------------------ #

    def _jog(self, request: JogRequest) -> None:
        self._bus.publish(MaintenanceDone(MAINTENANCE_JOG, False, "use the manual control tab (Điều khiển thủ công)"))

    def _manual(self, request: ManualRequest) -> None:
        self._bus.publish(ManualDone(request.action, False, "use the manual control tab (Điều khiển thủ công)"))

    def _idle_motion_problem(self) -> str:
        if self._fsm.state not in MAINTENANCE_STATES:
            return f"not allowed in {self._fsm.state.value}: only while the program is off"
        if self._robot_ready() is None:
            return self.robot_error or "the ESP32 is not reachable"
        return ""

    def _idle_stopped(self) -> bool:
        return self._stop.is_set() or self._fsm.state not in MAINTENANCE_STATES

    def _hover(self, request: HoverRequest) -> None:
        def done(ok: bool, detail: str = "") -> None:
            (logger.info if ok else logger.warning)("hover to %s (%+g, %+g): %s", request.target, request.dx, request.dy, detail or ("done" if ok else "refused"))
            self._bus.publish(MaintenanceDone(MAINTENANCE_HOVER, ok, detail))

        problem = self._idle_motion_problem()
        if problem:
            done(False, problem)
            return
        if not self.robot.ensure_synced():
            done(False, "no STAT from the ESP32: the joints cannot be synced")
            return
        angles = self.robot.angles()
        if angles is None:
            done(False, "the joint angles are not known (sync in the manual control tab)")
            return
        try:
            leg = self._planner.plan_hover(angles, request.target, request.dx, request.dy)
        except MovePlanError as exc:
            done(False, str(exc))
            return
        result = self.robot.run_steps((leg,), self._idle_stopped, f"hover {request.target}")
        if result is None:
            angles = self.robot.angles() or angles
            done(True, f"A={angles[0]:.3f} B={angles[1]:.3f} Z=TOP")
        else:
            done(False, f"the arm stopped: {result}")

    def _measure_offset(self, request: MeasureOffsetRequest) -> None:
        square = request.square.strip().lower() if isinstance(request.square, str) else str(request.square)

        def refuse(detail: str) -> None:
            logger.warning("measure %s: %s", square, detail)
            self._bus.publish(MaintenanceDone(MAINTENANCE_MEASURE_OFFSET, False, detail))

        problem = self._idle_motion_problem()
        if problem:
            refuse(problem)
            return
        correction_map = self._planner.correction_map
        if correction_map is None:
            refuse("the Move Planner has no CorrectionMap")
            return
        angles = self.robot.angles()
        if angles is None:
            refuse("the joints are not synced: home or sync first")
            return
        try:
            x, y, dx, dy = self._planner.measure_offset(angles, square)
        except (MovePlanError, ValueError) as exc:
            refuse(str(exc))
            return
        limit = correction_map.max_offset_mm
        within = abs(dx) <= limit and abs(dy) <= limit
        logger.info("measure %s: gripper at (%.3f, %.3f), offset (%+.3f, %+.3f)%s", square, x, y, dx, dy, "" if within else " (over the limit)")
        self._bus.publish(OffsetMeasured(square, x, y, dx, dy, within))

    def _maintenance(self, action: str) -> None:
        if action == MAINTENANCE_REHOME:
            problem = self._idle_motion_problem()
            if problem:
                self._bus.publish(MaintenanceDone(action, False, problem))
                return
            result = self.robot.home(self._idle_stopped)
            self._bus.publish(MaintenanceDone(action, result is None, "" if result is None else f"homing failed: {result}"))
            return
        if action == MAINTENANCE_CHECK_CONNECTIONS:
            if self._fsm.state not in MAINTENANCE_STATES:
                self._bus.publish(MaintenanceDone(action, False, f"not allowed in {self._fsm.state.value}"))
                return
            esp32, detail = self._probe_robot()
            self._bus.publish(ConnectionReport(esp32=esp32, camera=self._probe_camera(), engine=self._probe_engine(), esp32_detail=detail))
            self._bus.publish(MaintenanceDone(action, True))
            return
        super()._maintenance(action)

    def _probe_robot(self) -> tuple[bool, str]:
        problem = self.robot.why_not_ready()
        if problem:
            return False, problem if "firmware" in problem else ""
        drive = self.robot.drive
        return (drive is not None and drive.wait_stat(1.0) is not None), ""

    # ------------------------------------------------------------------ #
    # Settings
    # ------------------------------------------------------------------ #

    def _apply_settings(self, new: Settings) -> None:
        super()._apply_settings(new)
        if self._settings is new:  # accepted: the arm follows the new dimensions, speeds, Z and servo values
            self.robot.reconfigure(new)
