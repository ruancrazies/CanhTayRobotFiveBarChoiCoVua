"""What the camera saw, as data (SPEC 8.2 and 8.3).

Every detector (YOLO, the OpenCV fallback, a test) produces an ``ObservedGrid``; the Move Detector only reads that. A square
holds a ``SquareObservation``: the piece seen there (or ``None`` for an empty square), how sure the detector is, and, for the
OpenCV fallback, which things it can actually tell (colour only, no piece type).

No Qt, no serial, no OpenCV: plain data.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Mapping, Optional

import chess


@dataclass(frozen=True)
class SquareObservation:
    """One square of the board as the detector saw it.

    ``piece`` is ``None`` for an empty square. ``color_only`` is set by the OpenCV fallback, which sees only empty / white /
    black: then ``piece`` carries the colour (with a placeholder type) and the type must not be compared.
    ``confidence`` is 0 to 1; a square below the trusted confidence is left out of the score (occluded, lifted, blurred).
    """

    piece: Optional[chess.Piece] = None
    confidence: float = 0.0
    color_only: bool = False

    def __post_init__(self) -> None:
        if not 0.0 <= self.confidence <= 1.0:
            raise ValueError(f"confidence must be within 0..1, got {self.confidence}")
        if self.color_only and self.piece is None:
            raise ValueError("an empty square has no colour to compare: color_only needs a piece")

    def matches(self, expected: Optional[chess.Piece]) -> bool:
        """True when this observation agrees with the ``expected`` content of the square."""
        if expected is None or self.piece is None:
            return expected is None and self.piece is None
        if self.color_only:
            return self.piece.color == expected.color
        return self.piece == expected


EMPTY = SquareObservation(piece=None, confidence=1.0)


@dataclass(frozen=True)
class ObservedGrid:
    """The 64 squares of one frame, plus the vetoes.

    ``squares`` maps a square index (0 = a1 ... 63 = h8, python-chess numbering) to its observation. A square that is absent
    was not seen at all and counts as untrusted. ``hand_on_board`` is the ``hand`` class of SPEC 8.2 inside the board area
    (the veto of SPEC 8.3, rule 4). ``gripper_on_board`` is the ``robot_gripper`` class: it should never be true while the
    Move Detector runs (SPEC rule 4), and the detector refuses such a frame instead of guessing.
    """

    squares: Mapping[int, SquareObservation] = field(default_factory=dict)
    hand_on_board: bool = False
    gripper_on_board: bool = False

    def at(self, square: int) -> Optional[SquareObservation]:
        return self.squares.get(square)

    @classmethod
    def from_board(
        cls,
        board: chess.Board,
        *,
        confidence: float = 1.0,
        hand_on_board: bool = False,
        gripper_on_board: bool = False,
    ) -> "ObservedGrid":
        """A perfect observation of ``board`` (tests and simulations)."""
        return cls(
            {sq: SquareObservation(board.piece_at(sq), confidence) for sq in chess.SQUARES},
            hand_on_board=hand_on_board,
            gripper_on_board=gripper_on_board,
        )

    def with_square(self, square: int, observation: SquareObservation) -> "ObservedGrid":
        """A copy with one square replaced."""
        squares = dict(self.squares)
        squares[square] = observation
        return ObservedGrid(squares, self.hand_on_board, self.gripper_on_board)

    def with_hand(self, hand_on_board: bool) -> "ObservedGrid":
        return ObservedGrid(self.squares, hand_on_board, self.gripper_on_board)
