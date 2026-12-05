"""Chess symbols by piece type and colour. Written as escapes so the source stays ASCII (rule 11)."""

from __future__ import annotations

import chess

# U+2654 to U+2659: the outlined symbols (white pieces); U+265A to U+265F: the solid symbols (black pieces).
OUTLINE = {
    chess.KING: "\u2654",
    chess.QUEEN: "\u2655",
    chess.ROOK: "\u2656",
    chess.BISHOP: "\u2657",
    chess.KNIGHT: "\u2658",
    chess.PAWN: "\u2659",
}
SOLID = {
    chess.KING: "\u265a",
    chess.QUEEN: "\u265b",
    chess.ROOK: "\u265c",
    chess.BISHOP: "\u265d",
    chess.KNIGHT: "\u265e",
    chess.PAWN: "\u265f",
}

# The order captured pieces are listed in: the most valuable first.
DISPLAY_ORDER = (chess.QUEEN, chess.ROOK, chess.BISHOP, chess.KNIGHT, chess.PAWN, chess.KING)


def glyph(piece_type: chess.PieceType, color: chess.Color) -> str:
    """The symbol of a piece as plain text."""
    return (OUTLINE if color == chess.WHITE else SOLID)[piece_type]


def captured_text(captured: list[chess.PieceType], color: chess.Color) -> str:
    """The symbols of the pieces of ``color`` that were captured, most valuable first."""
    return "".join(glyph(t, color) * captured.count(t) for t in DISPLAY_ORDER)
