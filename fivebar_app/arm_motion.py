"""Plans how the five-bar arm would play a chess move, as a list of poses to show (pure logic: no Qt, no serial).

The path is the one a real robot takes: from the rest point to the piece, Z down, grip, Z up, to the target square, Z down,
release, Z up, back to rest. A capture first carries the captured piece to the bin; castling moves the rook too. Gripper points
are straight lines in the board plane, eased in and out, and every sample is checked with the real inverse kinematics, so the
arm view can never show a pose the arm cannot reach.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterator, Optional

import chess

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
    ArmPose,
)
from fivebar_app.arm_setup import (  # noqa: F401 - BIN_MARGIN_MM and REST_BEFORE_BOARD_MM stay importable from here
    BIN_MARGIN_MM,
    DEFAULT_FRAME_S,
    DEFAULT_GRIP_S,
    DEFAULT_Z_S,
    MIN_TRAVEL_S,
    REST_BEFORE_BOARD_MM,
    bin_point_for,
    rest_point_for,
    special_points,
)

DEFAULT_SPEED_MM_S = 350.0  # gripper speed over the board


class MotionPlanError(ValueError):
    """The planned path leaves the reach of the arm."""


def _smoothstep(t: float) -> float:
    return t * t * (3.0 - 2.0 * t)


@dataclass(frozen=True)
class _Pending:
    x: float
    y: float
    z: float
    gripping: bool
    action: str


class ArmMotionPlanner:
    """Turns a legal chess move into the poses of the arm."""

    def __init__(
        self,
        kinematics: FiveBarKinematics,
        geometry: BoardGeometry,
        *,
        speed_mm_s: float = DEFAULT_SPEED_MM_S,
        frame_s: float = DEFAULT_FRAME_S,
        z_s: float = DEFAULT_Z_S,
        grip_s: float = DEFAULT_GRIP_S,
        rest_point: Optional[Point] = None,
        bin_point: Optional[Point] = None,
    ) -> None:
        if min(speed_mm_s, frame_s, z_s, grip_s) <= 0:
            raise MotionPlanError("speed and durations must be positive")
        self._kin = kinematics
        self._geometry = geometry
        self.speed_mm_s = speed_mm_s
        self.frame_s = frame_s
        self.z_s = z_s
        self.grip_s = grip_s
        self.rest_point: Point = rest_point if rest_point is not None else rest_point_for(geometry)
        self.bin_point: Point = bin_point if bin_point is not None else bin_point_for(kinematics, geometry)
        self._check_reach([self.rest_point, self.bin_point, *geometry.all_square_centers().values()])

    @classmethod
    def from_settings(cls, settings: Settings, **kwargs: float) -> "ArmMotionPlanner":
        kinematics, geometry = FiveBarKinematics.from_config(settings), BoardGeometry.from_config(settings)
        rest, bin_point = special_points(settings, kinematics, geometry)
        return cls(kinematics, geometry, rest_point=rest, bin_point=bin_point, **kwargs)  # type: ignore[arg-type]

    # ------------------------------------------------------------------ #

    @property
    def kinematics(self) -> FiveBarKinematics:
        return self._kin

    @property
    def geometry(self) -> BoardGeometry:
        return self._geometry

    def _check_reach(self, points: list[Point]) -> None:
        for x, y in points:
            if not self._kin.is_reachable(x, y):
                raise MotionPlanError(f"point ({x:.1f}, {y:.1f}) mm is out of reach of the arm")

    def pose_at(self, x: float, y: float, z_frac: float, gripping: bool, action: str, move_uci: str = "") -> ArmPose:
        """The pose with the gripper at (x, y): the joint angles come from the inverse kinematics."""
        try:
            alpha, beta = self._kin.ik(x, y)
        except KinematicsError as exc:
            raise MotionPlanError(str(exc)) from exc
        return ArmPose(alpha, beta, x, y, z_frac, gripping, action, move_uci)

    def rest_pose(self) -> ArmPose:
        return self.pose_at(*self.rest_point, 0.0, False, ACTION_REST)

    # ------------------------------------------------------------------ #
    # Segments
    # ------------------------------------------------------------------ #

    def _travel(self, start: Point, end: Point, gripping: bool, uci: str) -> Iterator[ArmPose]:
        distance = math.dist(start, end)
        frames = max(1, round(max(distance / self.speed_mm_s, MIN_TRAVEL_S) / self.frame_s))
        for index in range(1, frames + 1):
            t = _smoothstep(index / frames)
            yield self.pose_at(
                start[0] + (end[0] - start[0]) * t, start[1] + (end[1] - start[1]) * t, 0.0, gripping, ACTION_TRAVEL, uci
            )

    def _z_move(self, at: Point, down: bool, gripping: bool, uci: str, start_frac: Optional[float] = None) -> Iterator[ArmPose]:
        """Z from TOP to BOTTOM (or back); ``start_frac`` starts part-way (the manual control may leave Z anywhere)."""
        begin = start_frac if start_frac is not None else (0.0 if down else 1.0)
        end = 1.0 if down else 0.0
        frames = max(1, round(self.z_s * abs(end - begin) / self.frame_s))
        for index in range(1, frames + 1):
            t = _smoothstep(index / frames)
            yield self.pose_at(*at, begin + (end - begin) * t, gripping, ACTION_DESCEND if down else ACTION_ASCEND, uci)

    def _hold(self, at: Point, gripping: bool, action: str, uci: str, z_frac: float = 1.0) -> Iterator[ArmPose]:
        for _ in range(max(1, round(self.grip_s / self.frame_s))):
            yield self.pose_at(*at, z_frac, gripping, action, uci)

    def _carry(self, start: Point, end: Point, uci: str) -> Iterator[ArmPose]:
        """Pick a piece at ``start`` and put it down at ``end`` (the arm is above ``start`` and ends above ``end``)."""
        yield from self._z_move(start, True, False, uci)
        yield from self._hold(start, True, ACTION_GRIP, uci)
        yield from self._z_move(start, False, True, uci)
        yield from self._travel(start, end, True, uci)
        yield from self._z_move(end, True, True, uci)
        yield from self._hold(end, False, ACTION_RELEASE, uci)
        yield from self._z_move(end, False, False, uci)

    # ------------------------------------------------------------------ #

    def _centre(self, square: chess.Square) -> Point:
        return self._geometry.square_center_by_name(chess.square_name(square))

    def transfers(self, board: chess.Board, move: chess.Move) -> list[tuple[Point, Point]]:
        """The piece transfers of a move, in order: ``[(pick point, put point), ...]`` (a capture first, castling ends with the rook)."""
        result: list[tuple[Point, Point]] = []
        if board.is_en_passant(move):
            captured_square = chess.square(chess.square_file(move.to_square), chess.square_rank(move.from_square))
            result.append((self._centre(captured_square), self.bin_point))
        elif board.is_capture(move):
            result.append((self._centre(move.to_square), self.bin_point))
        result.append((self._centre(move.from_square), self._centre(move.to_square)))
        if board.is_castling(move):
            rank = chess.square_rank(move.from_square)
            kingside = board.is_kingside_castling(move)
            rook_from = chess.square(7 if kingside else 0, rank)
            rook_to = chess.square(5 if kingside else 3, rank)
            result.append((self._centre(rook_from), self._centre(rook_to)))
        return result

    def poses_to_rest(self, start: Optional[ArmPose]) -> list[ArmPose]:
        """From wherever the arm was left (by the manual control, for example) back to the rest point: release, Z up, travel.

        Empty when the arm already rests there with Z up and the gripper open.
        """
        if start is None:
            return []
        here = (start.x_mm, start.y_mm)
        at_rest = math.dist(here, self.rest_point) < 1e-6 and start.z_frac <= 0.0 and not start.gripping
        if at_rest:
            return []
        poses: list[ArmPose] = []
        if start.gripping:
            poses.extend(self._hold(here, False, ACTION_RELEASE, "", z_frac=start.z_frac))
        if start.z_frac > 0.0:
            poses.extend(self._z_move(here, False, False, "", start_frac=start.z_frac))
        poses.extend(self._travel(here, self.rest_point, False, ""))
        poses.append(self.rest_pose())
        return poses

    def poses_for_move(self, board: chess.Board, move: chess.Move, start: Optional[ArmPose] = None) -> list[ArmPose]:
        """Every frame of the arm for ``move`` played on ``board`` (the position before the move), from rest back to rest.

        ``start`` is where the arm is now; when it is not the rest point the path first brings it back there.
        """
        if move not in board.legal_moves:
            raise MotionPlanError(f"{move.uci()} is not legal on this board")
        uci = move.uci()
        poses: list[ArmPose] = self.poses_to_rest(start)
        here = self.rest_point
        for pick, put in self.transfers(board, move):
            poses.extend(self._travel(here, pick, False, uci))
            poses.extend(self._carry(pick, put, uci))
            here = put
        poses.extend(self._travel(here, self.rest_point, False, uci))
        poses.append(self.rest_pose())
        return poses
