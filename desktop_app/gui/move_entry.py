"""Entering the human's move by clicking the virtual board (the manual confirm of SPEC 8.3 step 5). Pure logic: no Qt.

Click your own piece, then a highlighted target square; for a promotion the piece type is chosen next. The result is a
legal ``chess.Move`` that the Confirm button sends to the FSM (``HUMAN_MOVE``); the FSM and GameState still check it, so
this class only has to be convenient, never trusted.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import chess


@dataclass(frozen=True)
class EntryState:
    """What the board shows after a click."""

    selected: Optional[int] = None
    targets: frozenset[int] = frozenset()
    move: Optional[chess.Move] = None  # a complete legal move, ready to confirm
    needs_promotion: bool = False  # from and to are chosen, the promotion piece is not


class MoveEntry:
    """Turns clicks into a legal move for ``human_color``."""

    def __init__(self) -> None:
        self._state = EntryState()
        self._promotion_options: tuple[chess.Move, ...] = ()

    @property
    def state(self) -> EntryState:
        return self._state

    def reset(self) -> EntryState:
        self._state = EntryState()
        self._promotion_options = ()
        return self._state

    def click(self, board: chess.Board, square: int, human_color: chess.Color) -> EntryState:
        """Apply one click on ``square``; returns the new state (also ``self.state``)."""
        if board.turn != human_color:
            return self.reset()
        if self._state.move is not None or self._state.needs_promotion:
            self.reset()  # a finished or half-finished entry: this click starts a new one
        selected = self._state.selected
        if selected is not None:
            if square == selected:
                return self.reset()
            if square in self._state.targets:
                return self._choose_target(board, selected, square)
        return self._select(board, square, human_color)

    def choose_promotion(self, piece_type: chess.PieceType) -> EntryState:
        """The promotion piece after ``needs_promotion``; an unknown piece leaves the state as it is."""
        if not self._state.needs_promotion:
            return self._state
        for move in self._promotion_options:
            if move.promotion == piece_type:
                self._state = EntryState(selected=self._state.selected, targets=self._state.targets, move=move)
                self._promotion_options = ()
                break
        return self._state

    def _select(self, board: chess.Board, square: int, human_color: chess.Color) -> EntryState:
        piece = board.piece_at(square)
        if piece is None or piece.color != human_color:
            return self.reset() if self._state.selected is None else self._state
        targets = frozenset(move.to_square for move in board.legal_moves if move.from_square == square)
        if not targets:
            return self.reset() if self._state.selected is None else self._state
        self._state = EntryState(selected=square, targets=targets)
        return self._state

    def _choose_target(self, board: chess.Board, source: int, target: int) -> EntryState:
        moves = tuple(m for m in board.legal_moves if m.from_square == source and m.to_square == target)
        if len(moves) > 1:  # four promotions of the same pawn move
            self._promotion_options = moves
            self._state = EntryState(selected=source, targets=self._state.targets, needs_promotion=True)
        else:
            self._state = EntryState(selected=source, targets=self._state.targets, move=moves[0])
        return self._state
