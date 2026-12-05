"""Move Detector (SPEC 8.3): which legal move did the human just make?

The position is the signal; motion is only used to throw bad frames away. The detector is pure logic: it takes an
``ObservedGrid`` per frame (from YOLO, the OpenCV fallback or a test) and the frame time, and answers with a
``DetectionResult``. It never touches the camera, the robot or GameState (rule 1): the position it compares against is the
``chess.Board`` it was armed with, and the move it reports is only a proposal that the FSM and GameState still validate.

How a frame is judged
---------------------
1. A hypothesis is a position: the unmoved one (``H0``) and the position after every legal move (about 20 to 40).
2. Only trusted squares count (confidence at or above ``trusted_confidence``): an occluded square or a piece in the air is
   left out of the score instead of being counted as wrong. A frame with fewer than ``min_trusted_squares`` trusted squares
   proves nothing and is skipped.
3. A move is a candidate when it disagrees with the trusted squares in at most ``max_mismatch_squares`` squares, beats the
   second best hypothesis (``H0`` included) by ``score_margin_squares``, and every square that it changes (2 to 4 squares)
   is trusted and matches exactly.
4. The same candidate must win ``stable_frames`` frames in a row. A different candidate, a frame with no candidate, a frame
   with a hand in the board area (class ``hand``) or a frame that shows the robot gripper resets the counter to 0.
5. The unmoved position winning is not a move: lifting a piece and putting it back never produces one.

Promotion: all four promotions of a pawn move are one family. The family is scored with the target square matched by colour
only (the target must be trusted like any square a move changes); the piece type comes from the observation of that square
when it is a queen, rook, bishop or knight of the mover's colour. A piece of the mover's colour that is not one of those (a
pawn, say, or a colour-only observation from the OpenCV fallback) leaves the type uncertain: the proposal defaults to a queen
and the result asks for a choice (``PROMOTION_CHOICE``); ``resolve_promotion`` finishes it. A target square seen only with
low confidence is not a trusted observation: the move is not accepted at all.

The detector is locked unless ``enable`` has been called (with the position and ``GameState.preview_move``, so that it never changes a position itself), and it locks itself again after it has reported a move, so a move is
reported once. The FSM enables it in WAIT_HUMAN only (``Fsm.move_detector_enabled``, SPEC rule 4).
"""

from __future__ import annotations

import dataclasses
import enum
import logging
from dataclasses import dataclass
from typing import Callable, Optional

import chess

from desktop_app.utils.settings import MoveDetectorConfig, to_seconds
from desktop_app.vision.observation import ObservedGrid

logger = logging.getLogger(__name__)

PROMOTION_PIECES = (chess.QUEEN, chess.ROOK, chess.BISHOP, chess.KNIGHT)


class DetectionStatus(str, enum.Enum):
    """What one frame told the detector."""

    LOCKED = "locked"  # not enabled: the frame was ignored (SPEC rule 4)
    ROBOT_IN_VIEW = "robot_in_view"  # the gripper class is on the board: frame refused
    HAND_VETO = "hand_veto"  # a hand is over the board: counter reset (SPEC 8.3, rule 4)
    INSUFFICIENT = "insufficient"  # too few trusted squares to judge
    UNCHANGED = "unchanged"  # the position is the one before the move (also: lifted and put back)
    AMBIGUOUS = "ambiguous"  # two hypotheses are too close to tell apart
    NO_MATCH = "no_match"  # the board differs but no legal move explains it
    TRACKING = "tracking"  # one move is the candidate; the counter is running
    PROMOTION_CHOICE = "promotion_choice"  # a stable promotion whose piece type is uncertain: ask the operator
    MOVE_READY = "move_ready"  # stable: ``move`` is the human's move; the detector has locked itself


@dataclass(frozen=True)
class DetectionResult:
    status: DetectionStatus
    move: Optional[chess.Move] = None
    stable_frames: int = 0
    required_frames: int = 0
    mismatches: Optional[int] = None  # trusted squares the best hypothesis disagrees with
    trusted_squares: int = 0
    needs_promotion_choice: bool = False
    no_match_warning: bool = False  # true on the one frame where "nothing matches" crosses the warning time
    reason: str = ""

    @property
    def ready(self) -> bool:
        return self.status is DetectionStatus.MOVE_READY


@dataclass(frozen=True)
class _Hypothesis:
    """A position that the board may be in: unmoved (``move is None``) or after ``move``."""

    move: Optional[chess.Move]
    expected: tuple[Optional[chess.Piece], ...]  # by square index
    changed: frozenset[int]  # squares whose content differs from the unmoved position
    lenient_square: Optional[int] = None  # promotion target: compared by colour only


class MoveDetector:
    """See the module docstring. Not thread safe: call it from one thread (the vision worker)."""

    def __init__(self, config: MoveDetectorConfig, trusted_confidence: float) -> None:
        self._cfg = config
        self._trusted = trusted_confidence
        self._board: Optional[chess.Board] = None
        self._hypotheses: tuple[_Hypothesis, ...] = ()
        self._enabled = False
        self._candidate: Optional[chess.Move] = None
        self._count = 0
        self._no_match_since: Optional[float] = None
        self._no_match_warned = False
        self._promotion_family: tuple[chess.Move, ...] = ()
        self._awaiting_choice = False  # the last frame was a stable promotion with an uncertain piece

    # ------------------------------------------------------------------ control

    @property
    def enabled(self) -> bool:
        return self._enabled

    @property
    def candidate(self) -> Optional[chess.Move]:
        """The move that is currently the best candidate, if any (what a manual Confirm would accept)."""
        return self._candidate

    def enable(self, board: chess.Board, preview_move: Callable[[chess.Move], chess.Board]) -> None:
        """Start watching for a move on ``board`` (the position before the human moves). Resets every counter.

        ``preview_move`` returns the position after a move without changing the real one: ``GameState.preview_move``. The
        detector never changes a position itself (SPEC rule 1), so it has no ``push`` of its own.
        """
        self._board = board.copy(stack=False)
        self._hypotheses = self._build_hypotheses(self._board, preview_move)
        self._enabled = True
        self._reset_tracking()
        self._no_match_since = None
        self._no_match_warned = False
        logger.info("Move Detector enabled: %d legal moves", len(self._hypotheses) - 1)

    def disable(self) -> None:
        """Lock the detector (every state but WAIT_HUMAN)."""
        if self._enabled:
            logger.info("Move Detector locked")
        self._enabled = False
        self._reset_tracking()

    def manual_move(self, move: chess.Move) -> chess.Move:
        """The operator's Confirm: accept ``move`` without the camera. It must be legal; the detector locks itself."""
        if self._board is None or not self._enabled:
            raise RuntimeError("the Move Detector is locked")
        if move not in self._board.legal_moves:
            raise ValueError(f"{move.uci()} is not a legal move here")
        self.disable()
        return move

    def resolve_promotion(self, piece_type: int) -> chess.Move:
        """The operator chose the promotion piece after ``PROMOTION_CHOICE``; the detector locks itself."""
        if not self._enabled or not self._awaiting_choice:
            raise RuntimeError("no promotion is waiting for a choice")
        if piece_type not in PROMOTION_PIECES:
            raise ValueError(f"cannot promote to {chess.piece_name(piece_type)}")
        for move in self._promotion_family:
            if move.promotion == piece_type:
                self.disable()
                return move
        raise ValueError("that promotion is not a legal move here")  # pragma: no cover - the family holds all four

    # ------------------------------------------------------------------ frames

    def update(self, grid: ObservedGrid, timestamp_s: float) -> DetectionResult:
        """Judge one frame taken at ``timestamp_s`` (seconds, any monotonic clock)."""
        need = self._cfg.stable_frames
        if not self._enabled or self._board is None:
            return DetectionResult(DetectionStatus.LOCKED, required_frames=need, reason="detector is locked")
        if grid.gripper_on_board:
            self._reset_tracking()
            return DetectionResult(DetectionStatus.ROBOT_IN_VIEW, required_frames=need, reason="robot gripper on the board")
        if grid.hand_on_board:
            self._reset_tracking()
            return DetectionResult(DetectionStatus.HAND_VETO, required_frames=need, reason="hand over the board")

        trusted = [sq for sq in chess.SQUARES if self._is_trusted(grid, sq)]
        if len(trusted) < self._cfg.min_trusted_squares:
            self._reset_tracking()
            return DetectionResult(DetectionStatus.INSUFFICIENT, required_frames=need, trusted_squares=len(trusted),
                                   reason=f"only {len(trusted)} trusted squares")

        scored = sorted(((self._mismatches(h, grid, trusted), index) for index, h in enumerate(self._hypotheses)))
        best_mismatch, best_index = scored[0]
        best = self._hypotheses[best_index]
        second_mismatch = scored[1][0] if len(scored) > 1 else best_mismatch + self._cfg.score_margin_squares
        margin_ok = second_mismatch - best_mismatch >= self._cfg.score_margin_squares
        frame = DetectionResult(DetectionStatus.NO_MATCH, required_frames=need, mismatches=best_mismatch,
                                trusted_squares=len(trusted))

        if best_mismatch > self._cfg.max_mismatch_squares:
            return self._no_match(timestamp_s, "no hypothesis fits the board", frame)
        if not margin_ok:
            self._reset_tracking()
            return dataclasses.replace(frame, status=DetectionStatus.AMBIGUOUS, reason="two hypotheses are too close")
        if best.move is None:
            self._reset_tracking()
            self._no_match_since = None
            self._no_match_warned = False
            return dataclasses.replace(frame, status=DetectionStatus.UNCHANGED, reason="position unchanged")

        trusted_set = set(trusted)
        if any(sq not in trusted_set or not self._square_ok(best, grid, sq) for sq in best.changed):
            return self._no_match(timestamp_s, "the squares that change are not confirmed", frame)

        self._no_match_since = None
        self._no_match_warned = False
        return self._track(best, grid, frame)

    # ------------------------------------------------------------------ internals

    def _track(self, best: _Hypothesis, grid: ObservedGrid, frame: DetectionResult) -> DetectionResult:
        assert best.move is not None and self._board is not None
        move, uncertain, family = self._decide_promotion(best.move, grid)
        if move == self._candidate:
            self._count += 1
        else:
            self._candidate, self._count = move, 1
        self._promotion_family = family
        self._awaiting_choice = False
        need = self._cfg.stable_frames
        seen = dataclasses.replace(frame, move=move, stable_frames=self._count, needs_promotion_choice=uncertain)
        if self._count < need:
            return dataclasses.replace(seen, status=DetectionStatus.TRACKING, reason="move seen, waiting for it to hold")
        if uncertain:
            self._awaiting_choice = True
            return dataclasses.replace(seen, status=DetectionStatus.PROMOTION_CHOICE,
                                       reason="promotion piece uncertain, defaulting to a queen")
        self.disable()
        logger.info("move detected: %s", move.uci())
        return dataclasses.replace(seen, status=DetectionStatus.MOVE_READY, stable_frames=need, reason="move is stable")

    def _decide_promotion(self, move: chess.Move, grid: ObservedGrid) -> tuple[chess.Move, bool, tuple[chess.Move, ...]]:
        """The move to report, whether its promotion piece is uncertain, and the whole promotion family (empty if none)."""
        assert self._board is not None
        if move.promotion is None:
            return move, False, ()
        family = tuple(m for m in self._board.legal_moves if m.from_square == move.from_square and m.to_square == move.to_square)
        seen = grid.at(move.to_square)
        color = self._board.turn
        if (seen is not None and seen.piece is not None and not seen.color_only and seen.confidence >= self._trusted
                and seen.piece.color == color and seen.piece.piece_type in PROMOTION_PIECES):
            return chess.Move(move.from_square, move.to_square, seen.piece.piece_type), False, family
        return chess.Move(move.from_square, move.to_square, chess.QUEEN), True, family

    def _no_match(self, now: float, reason: str, frame: DetectionResult) -> DetectionResult:
        self._reset_tracking()
        if self._no_match_since is None:
            self._no_match_since = now
        waited = now - self._no_match_since
        warn = waited >= to_seconds(self._cfg.no_match_warn_ms) and not self._no_match_warned
        if warn:
            self._no_match_warned = True
            logger.warning("nothing matches the board for %.1f s", waited)
        return dataclasses.replace(frame, status=DetectionStatus.NO_MATCH, no_match_warning=warn, reason=reason)

    def _reset_tracking(self) -> None:
        self._candidate = None
        self._count = 0
        self._promotion_family = ()
        self._awaiting_choice = False

    def _is_trusted(self, grid: ObservedGrid, square: int) -> bool:
        seen = grid.at(square)
        return seen is not None and seen.confidence >= self._trusted

    @staticmethod
    def _square_ok(hypothesis: _Hypothesis, grid: ObservedGrid, square: int) -> bool:
        seen = grid.at(square)
        assert seen is not None
        expected = hypothesis.expected[square]
        if square == hypothesis.lenient_square:
            return seen.piece is not None and expected is not None and seen.piece.color == expected.color
        return seen.matches(expected)

    def _mismatches(self, hypothesis: _Hypothesis, grid: ObservedGrid, trusted: list[int]) -> int:
        return sum(1 for sq in trusted if not self._square_ok(hypothesis, grid, sq))

    @staticmethod
    def _build_hypotheses(board: chess.Board, preview_move: Callable[[chess.Move], chess.Board]) -> tuple[_Hypothesis, ...]:
        before = tuple(board.piece_at(sq) for sq in chess.SQUARES)
        built = [_Hypothesis(None, before, frozenset())]
        promoted: set[tuple[int, int]] = set()
        for move in board.legal_moves:
            lenient: Optional[int] = None
            if move.promotion is not None:
                if (move.from_square, move.to_square) in promoted:
                    continue  # the four promotions are one family, scored through the queen move
                promoted.add((move.from_square, move.to_square))
                lenient = move.to_square
                move = chess.Move(move.from_square, move.to_square, chess.QUEEN)
            after = preview_move(move)
            expected = tuple(after.piece_at(sq) for sq in chess.SQUARES)
            changed = frozenset(sq for sq in chess.SQUARES if expected[sq] != before[sq])
            built.append(_Hypothesis(move, expected, changed, lenient))
        return tuple(built)
