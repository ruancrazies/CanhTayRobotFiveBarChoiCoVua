"""Every point of a trajectory is checked against the joint soft limits BEFORE the first command of a chain (stage 4b-1b).

The firmware answers a MOVE outside ``motion.joint_limits`` with ``error:2``. If the PC finds that out only when the MOVE is
sent, the arm has already carried out every command before it: the chain stops half way, with a piece in the gripper. So the
planner refuses a chain with a point outside the limits (no chain exists), and the Robot Commander checks again, on every
point of every leg and before it sends anything, so that a chain from anywhere else cannot move the arm either.
"""

from __future__ import annotations

import dataclasses
from pathlib import Path
from typing import Optional

import chess
import numpy as np
import pytest

from config.protocol_commands import CommandName
from desktop_app.core.move_planner import MoveChain, MovePlanError, MoveStep, ZoneInventory
from desktop_app.hardware.robot_commander import CommanderError, JointLimitError
from desktop_app.kinematics.trajectory import first_joint_limit_violation
from desktop_app.utils.settings import JointLimitsConfig, get_settings
from phase2_support import make_planner
from phase3_support import SCENARIOS, build_stack

SETTINGS_LIMITS = get_settings().motion.joint_limits
NO_LIMITS = JointLimitsConfig(None, None, None, None)
# alpha_max below the capture slots (they need 183.7 to 206.7) but above every board square and the park position.
NARROW = dataclasses.replace(SETTINGS_LIMITS, alpha_max_deg=190.0)
NARROW_FOR_SIM = ((NARROW.alpha_min_deg, NARROW.alpha_max_deg), (NARROW.beta_min_deg, NARROW.beta_max_deg))
MOVE = CommandName.MOVE.value


def _capture_board_and_move() -> tuple[chess.Board, chess.Move]:
    fen, human, engine = SCENARIOS["capture"]
    board = chess.Board(fen)
    board.push(chess.Move.from_uci(human))
    return board, chess.Move.from_uci(engine)


def capture_chain_without_limits() -> MoveChain:
    """A chain with a capture, planned by a planner that knows no limit: it drops the piece in capture slot 0 (alpha 205.7)."""
    board, move = _capture_board_and_move()
    return make_planner(joint_limits=NO_LIMITS).plan(board, move, ZoneInventory())


def normal_chain() -> MoveChain:
    fen, human, engine = SCENARIOS["normal"]
    board = chess.Board(fen)
    board.push(chess.Move.from_uci(human))
    return make_planner().plan(board, chess.Move.from_uci(engine), ZoneInventory())


def with_point(chain: MoveChain, leg: int, point: int, *, alpha: Optional[float] = None, beta: Optional[float] = None) -> MoveChain:
    """The same chain with one joint angle of one point of one straight leg replaced (leg counts the MoveSteps of the transfers)."""
    seen = -1
    transfers = []
    for transfer in chain.transfers:
        steps = []
        for step in transfer.steps:
            if isinstance(step, MoveStep):
                seen += 1
                if seen == leg:
                    joints = step.trajectory.joints_deg.copy()
                    joints[point, 0] = joints[point, 0] if alpha is None else alpha
                    joints[point, 1] = joints[point, 1] if beta is None else beta
                    step = MoveStep(step.target, dataclasses.replace(step.trajectory, joints_deg=joints))
            steps.append(step)
        transfers.append(dataclasses.replace(transfer, steps=tuple(steps)))
    return dataclasses.replace(chain, transfers=tuple(transfers))


def commands_sent_since(stack, before: int) -> list[str]:
    """What the simulated ESP32 received after ``before`` lines, without the background PING heartbeat."""
    return [line for line in stack.sim.received[before:] if line.split()[0] != CommandName.PING.value]


# --------------------------------------------------------------------------- #
# The shared check
# --------------------------------------------------------------------------- #


def test_the_check_names_the_first_point_outside_and_the_joint() -> None:
    joints = np.array([[100.0, 10.0], [150.0, 20.0], [212.0, 30.0], [100.0, 130.0]])
    violation = first_joint_limit_violation(joints, SETTINGS_LIMITS)
    assert violation is not None
    assert (violation.index, violation.joint, violation.angle_deg) == (2, "alpha", 212.0)
    assert (violation.low_deg, violation.high_deg) == (SETTINGS_LIMITS.alpha_min_deg, SETTINGS_LIMITS.alpha_max_deg)
    beta_only = first_joint_limit_violation(np.array([[100.0, 10.0], [100.0, SETTINGS_LIMITS.beta_min_deg - 0.001]]), SETTINGS_LIMITS)
    assert beta_only is not None and (beta_only.index, beta_only.joint) == (1, "beta")


def test_the_limits_themselves_are_inside() -> None:
    corners = np.array(
        [
            [SETTINGS_LIMITS.alpha_min_deg, SETTINGS_LIMITS.beta_min_deg],
            [SETTINGS_LIMITS.alpha_max_deg, SETTINGS_LIMITS.beta_max_deg],
        ]
    )
    assert first_joint_limit_violation(corners, SETTINGS_LIMITS) is None


def test_a_point_that_is_not_a_number_is_outside() -> None:
    assert first_joint_limit_violation(np.array([[100.0, 10.0], [float("nan"), 10.0]]), SETTINGS_LIMITS) is not None


def test_no_limits_means_no_check() -> None:
    assert first_joint_limit_violation(np.array([[1e6, -1e6]]), NO_LIMITS) is None
    assert first_joint_limit_violation(np.array([[1e6, -1e6]]), None) is None


# --------------------------------------------------------------------------- #
# The planner: no chain exists
# --------------------------------------------------------------------------- #


def test_the_planner_refuses_a_chain_with_a_place_outside_the_limits() -> None:
    board, move = _capture_board_and_move()
    with pytest.raises(MovePlanError) as raised:
        make_planner(joint_limits=NARROW).plan(board, move, ZoneInventory())
    assert "alpha" in str(raised.value)
    assert "capture_slot[0]" in str(raised.value)  # which place needs the angle


def test_the_same_planner_plans_a_move_that_stays_inside() -> None:
    fen, human, engine = SCENARIOS["normal"]
    board = chess.Board(fen)
    board.push(chess.Move.from_uci(human))
    chain = make_planner(joint_limits=NARROW).plan(board, chess.Move.from_uci(engine), ZoneInventory())
    assert len(chain.transfers) == 1


def test_the_planner_takes_its_default_limits_from_settings() -> None:
    chain = make_planner().plan(*_capture_board_and_move(), ZoneInventory())  # no argument: the limits of settings.yaml
    for step in (*chain.steps, chain.park_leg):
        if isinstance(step, MoveStep):
            assert first_joint_limit_violation(step.trajectory.joints_deg, SETTINGS_LIMITS) is None


def test_a_straight_line_can_leave_the_limits_between_two_points_that_are_inside() -> None:
    """park -> a2 starts at alpha 163.56 and ends at 175.42, but passes 176.58 on the way (a line in the plane is a curve in joints)."""
    board = chess.Board()
    move = chess.Move.from_uci("a2a3")
    tight = dataclasses.replace(SETTINGS_LIMITS, alpha_max_deg=176.0)
    with pytest.raises(MovePlanError) as raised:
        make_planner(joint_limits=tight).plan(board, move, ZoneInventory())
    assert "park -> a2" in str(raised.value)
    assert "alpha" in str(raised.value)
    roomy = dataclasses.replace(SETTINGS_LIMITS, alpha_max_deg=177.0)
    make_planner(joint_limits=roomy).plan(board, move, ZoneInventory())


def test_the_return_leg_to_the_park_position_is_checked_too() -> None:
    board = chess.Board("4k3/8/8/8/8/R7/8/4K3 w - - 0 1")
    move = chess.Move.from_uci("a3a2")  # the last leg is a2 -> park, which peaks at alpha 176.58
    tight = dataclasses.replace(SETTINGS_LIMITS, alpha_max_deg=176.0)
    with pytest.raises(MovePlanError) as raised:
        make_planner(joint_limits=tight).plan(board, move, ZoneInventory())
    assert "a2 -> park" in str(raised.value)


# --------------------------------------------------------------------------- #
# The Robot Commander: before the first command
# --------------------------------------------------------------------------- #


def test_a_chain_with_a_late_point_outside_the_limits_sends_nothing(tmp_path: Path) -> None:
    """The capture slot is the end of the second leg: without the pre-flight check about 100 MOVEs run first and the next is error:2."""
    stack = build_stack(
        tmp_path, "capture", sim_overrides=dict(joint_limits_deg=NARROW_FOR_SIM), commander_kwargs=dict(joint_limits=NARROW)
    )
    try:
        stack.commander.home()
        before = len(stack.sim.received)
        with pytest.raises(JointLimitError) as raised:
            stack.commander.execute_chain(capture_chain_without_limits())
        assert "alpha" in str(raised.value) and "nothing was sent" in str(raised.value)
        assert commands_sent_since(stack, before) == []  # not a WAIT, not a POS, not a MOVE, not a ZDOWN
        assert stack.alarm_requests == []  # nothing moved and nothing broke: this is no alarm
    finally:
        stack.close()


def test_the_return_leg_is_refused_before_anything_is_sent(tmp_path: Path) -> None:
    stack = build_stack(tmp_path)
    try:
        stack.commander.home()
        chain = normal_chain()
        joints = chain.park_leg.trajectory.joints_deg.copy()
        joints[5, 0] = SETTINGS_LIMITS.alpha_max_deg + 0.001
        bad_leg = MoveStep(chain.park_leg.target, dataclasses.replace(chain.park_leg.trajectory, joints_deg=joints))
        before = len(stack.sim.received)
        with pytest.raises(JointLimitError) as raised:
            stack.commander.park(dataclasses.replace(chain, park_leg=bad_leg))
        assert "park after" in str(raised.value) and "point 5" in str(raised.value)
        assert commands_sent_since(stack, before) == []
    finally:
        stack.close()


def test_a_point_in_the_middle_of_a_leg_is_checked(tmp_path: Path) -> None:
    stack = build_stack(tmp_path)  # the Commander reads the limits of settings.yaml
    try:
        stack.commander.home()
        chain = with_point(normal_chain(), leg=1, point=3, alpha=SETTINGS_LIMITS.alpha_max_deg + 0.001)
        before = len(stack.sim.received)
        with pytest.raises(JointLimitError) as raised:
            stack.commander.execute_chain(chain)
        assert "point 3" in str(raised.value)
        assert commands_sent_since(stack, before) == []
    finally:
        stack.close()


def test_the_first_point_of_a_leg_is_checked_although_it_is_never_sent(tmp_path: Path) -> None:
    stack = build_stack(tmp_path)
    try:
        stack.commander.home()
        chain = with_point(normal_chain(), leg=0, point=0, beta=SETTINGS_LIMITS.beta_min_deg - 0.001)
        before = len(stack.sim.received)
        with pytest.raises(JointLimitError) as raised:
            stack.commander.execute_chain(chain)
        assert "point 0" in str(raised.value) and "beta" in str(raised.value)
        assert commands_sent_since(stack, before) == []
    finally:
        stack.close()


def test_a_point_exactly_on_a_limit_is_allowed(tmp_path: Path) -> None:
    stack = build_stack(tmp_path)
    try:
        stack.commander.home()
        chain = with_point(normal_chain(), leg=1, point=3, alpha=SETTINGS_LIMITS.alpha_max_deg)
        stack.commander.execute_chain(chain)  # no error:2 either: the firmware's limits are inclusive too
    finally:
        stack.close()


def test_the_refusal_leaves_the_commander_ready(tmp_path: Path) -> None:
    stack = build_stack(tmp_path)
    try:
        stack.commander.home()
        bad = with_point(normal_chain(), leg=1, point=3, alpha=SETTINGS_LIMITS.alpha_max_deg + 1.0)
        with pytest.raises(JointLimitError):
            stack.commander.execute_chain(bad)
        assert stack.commander.homed and stack.commander.last_alarm is None
        stack.commander.execute_chain(normal_chain())  # a good chain still runs, with no new homing
        assert stack.alarm_requests == []
    finally:
        stack.close()


def test_the_refusal_comes_before_the_readiness_checks(tmp_path: Path) -> None:
    """Not homed and out of limits: the chain is wrong whatever the arm does, so that is what the caller is told."""
    stack = build_stack(tmp_path)
    try:
        bad = with_point(normal_chain(), leg=1, point=3, alpha=SETTINGS_LIMITS.alpha_max_deg + 1.0)
        with pytest.raises(JointLimitError):
            stack.commander.execute_chain(bad)
    finally:
        stack.close()


def test_the_error_is_a_commander_error() -> None:
    assert issubclass(JointLimitError, CommanderError)


def test_without_configured_limits_the_commander_checks_nothing_just_like_the_firmware(tmp_path: Path) -> None:
    stack = build_stack(tmp_path, "capture", sim_overrides=dict(joint_limits_deg=None), commander_kwargs=dict(joint_limits=NO_LIMITS))
    try:
        stack.commander.home()
        stack.commander.execute_chain(capture_chain_without_limits())  # alpha 205.7 at the capture slot: nobody objects
    finally:
        stack.close()


def test_the_commander_takes_its_default_limits_from_settings(tmp_path: Path) -> None:
    stack = build_stack(tmp_path)
    try:
        stack.commander.home()
        chain = with_point(normal_chain(), leg=1, point=3, alpha=SETTINGS_LIMITS.alpha_max_deg + 0.5)
        with pytest.raises(JointLimitError) as raised:
            stack.commander.execute_chain(chain)
        assert f"{SETTINGS_LIMITS.alpha_min_deg:g}..{SETTINGS_LIMITS.alpha_max_deg:g}" in str(raised.value)
    finally:
        stack.close()
