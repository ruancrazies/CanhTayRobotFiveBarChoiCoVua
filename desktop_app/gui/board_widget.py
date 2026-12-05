"""The virtual chessboard (SPEC 11.1): drawn from GameState, never from the camera.

The widget knows nothing about the game: it is given a FEN, an orientation and some highlights, and it reports clicks as
square numbers (python-chess numbering, a1 = 0). What a click means (selecting a piece, choosing a target) is decided by
``move_entry``. Pieces are drawn from the solid chess symbols of the font as outlined shapes, so one glyph set serves both
colours. Sizes come from ``gui.board`` of settings.yaml, colours from ``utils/theme.py``.
"""

from __future__ import annotations

from typing import Iterable, Optional

import chess
from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import QColor, QFont, QMouseEvent, QPainter, QPainterPath, QPaintEvent, QPen, QRadialGradient
from PySide6.QtWidgets import QSizePolicy, QWidget

from desktop_app.gui.piece_glyphs import SOLID
from desktop_app.utils import theme
from desktop_app.utils.settings import GuiConfig


class BoardWidget(QWidget):
    """An 8 x 8 board with pieces, coordinates and highlights."""

    squareClicked = Signal(int)  # a click on this square (python-chess number)

    def __init__(self, gui: GuiConfig, squares_per_side: int, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._cfg = gui
        self._n = squares_per_side
        self._pieces: dict[int, chess.Piece] = {}
        self._white_at_bottom = True
        self._last_move: tuple[int, int] | None = None
        self._selected: Optional[int] = None
        self._targets: frozenset[int] = frozenset()
        self._suspects: frozenset[int] = frozenset()
        self._check: Optional[int] = None  # square of a king in check
        self.setMinimumSize(self._side_for(gui.board.min_square_px), self._side_for(gui.board.min_square_px))
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)

    # ------------------------------------------------------------------ #
    # What is drawn
    # ------------------------------------------------------------------ #

    def show_fen(self, fen: str) -> None:
        self._pieces = dict(chess.Board(fen).piece_map())
        self.update()

    @property
    def pieces(self) -> dict[int, chess.Piece]:
        return dict(self._pieces)

    def set_white_at_bottom(self, white_at_bottom: bool) -> None:
        """The human's side is drawn at the bottom."""
        self._white_at_bottom = white_at_bottom
        self.update()

    @property
    def white_at_bottom(self) -> bool:
        return self._white_at_bottom

    def set_last_move(self, uci: Optional[str]) -> None:
        if uci is None:
            self._last_move = None
        else:
            move = chess.Move.from_uci(uci)
            self._last_move = (move.from_square, move.to_square)
        self.update()

    @property
    def last_move(self) -> tuple[int, int] | None:
        return self._last_move

    def set_selection(self, square: Optional[int], targets: Iterable[int] = ()) -> None:
        self._selected = square
        self._targets = frozenset(targets)
        self.update()

    def set_suspect_squares(self, squares: Iterable[int]) -> None:
        self._suspects = frozenset(squares)
        self.update()

    @property
    def suspect_squares(self) -> frozenset[int]:
        return self._suspects

    def set_check_square(self, square: Optional[int]) -> None:
        """The square of a king in check (a red glow under it), or ``None``."""
        self._check = square
        self.update()

    @property
    def check_square(self) -> Optional[int]:
        return self._check

    # ------------------------------------------------------------------ #
    # Geometry
    # ------------------------------------------------------------------ #

    def _side_for(self, square_px: float) -> int:
        return int(square_px * self._n + 2 * self._cfg.board.margin_px)

    def _square_px(self) -> float:
        margin = self._cfg.board.margin_px
        return max(1.0, (min(self.width(), self.height()) - 2 * margin) / self._n)

    def _origin(self) -> QPointF:
        """Top-left corner of the square grid; the grid is centred in the widget."""
        grid = self._square_px() * self._n
        return QPointF((self.width() - grid) / 2, (self.height() - grid) / 2)

    def square_rect(self, square: int) -> QRectF:
        """Where ``square`` is drawn, with the current orientation."""
        file, rank = chess.square_file(square), chess.square_rank(square)
        column = file if self._white_at_bottom else self._n - 1 - file
        row = self._n - 1 - rank if self._white_at_bottom else rank
        size, origin = self._square_px(), self._origin()
        return QRectF(origin.x() + column * size, origin.y() + row * size, size, size)

    def square_at(self, point: QPointF) -> Optional[int]:
        """The square under ``point`` (widget coordinates), or ``None`` outside the grid."""
        size, origin = self._square_px(), self._origin()
        column = int((point.x() - origin.x()) // size)
        row = int((point.y() - origin.y()) // size)
        if not (0 <= column < self._n and 0 <= row < self._n):
            return None
        file = column if self._white_at_bottom else self._n - 1 - column
        rank = self._n - 1 - row if self._white_at_bottom else row
        return chess.square(file, rank)

    # ------------------------------------------------------------------ #
    # Events
    # ------------------------------------------------------------------ #

    def mousePressEvent(self, event: QMouseEvent) -> None:  # noqa: N802 (Qt name)
        if event.button() == Qt.MouseButton.LeftButton:
            square = self.square_at(event.position())
            if square is not None:
                self.squareClicked.emit(square)
        super().mousePressEvent(event)

    def paintEvent(self, event: QPaintEvent) -> None:  # noqa: N802 (Qt name)
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.setRenderHint(QPainter.RenderHint.TextAntialiasing)
        painter.fillRect(self.rect(), QColor(theme.BOARD_FRAME))
        for square in chess.SQUARES:
            self._paint_square(painter, square)
        self._paint_coordinates(painter)
        painter.end()

    def _paint_square(self, painter: QPainter, square: int) -> None:
        rect = self.square_rect(square)
        light = (chess.square_file(square) + chess.square_rank(square)) % 2 == 1
        painter.fillRect(rect, QColor(theme.BOARD_LIGHT if light else theme.BOARD_DARK))
        if self._last_move is not None and square in self._last_move:
            painter.fillRect(rect, QColor(theme.with_alpha(theme.HIGHLIGHT_LAST_MOVE, theme.ALPHA_LAST_MOVE)))
        if square in self._targets:
            painter.fillRect(rect, QColor(theme.with_alpha(theme.HIGHLIGHT_TARGET, theme.ALPHA_TARGET)))
        if square == self._check:
            glow = QRadialGradient(rect.center(), rect.width() / 2)
            glow.setColorAt(0, QColor(theme.with_alpha(theme.HIGHLIGHT_CHECK, theme.ALPHA_CHECK)))
            glow.setColorAt(1, QColor(theme.with_alpha(theme.HIGHLIGHT_CHECK, "00")))
            painter.fillRect(rect, glow)
        if square == self._selected:
            self._frame(painter, rect, theme.HIGHLIGHT_SELECTED)
        if square in self._suspects:
            self._frame(painter, rect, theme.HIGHLIGHT_SUSPECT)
        piece = self._pieces.get(square)
        if piece is not None:
            self._paint_piece(painter, rect, piece)

    def _frame(self, painter: QPainter, rect: QRectF, color: str) -> None:
        pen = QPen(QColor(color))
        pen.setWidth(self._cfg.board.highlight_pen_px)
        painter.setPen(pen)
        painter.setBrush(Qt.BrushStyle.NoBrush)
        inset = self._cfg.board.highlight_pen_px / 2
        painter.drawRect(rect.adjusted(inset, inset, -inset, -inset))

    def _paint_piece(self, painter: QPainter, rect: QRectF, piece: chess.Piece) -> None:
        font = QFont()
        font.setFamilies(list(theme.FONT_FAMILIES))
        font.setPixelSize(max(1, int(rect.height() * self._cfg.board.piece_scale)))
        path = QPainterPath()
        text = SOLID[piece.piece_type]  # one glyph set for both colours: the fill tells them apart
        path.addText(0, 0, font, text)
        bounds = path.boundingRect()
        path.translate(rect.center().x() - bounds.center().x(), rect.center().y() - bounds.center().y())
        white = piece.color == chess.WHITE
        outline = QPen(QColor(theme.WHITE_PIECE_OUTLINE if white else theme.BLACK_PIECE_OUTLINE))
        outline.setWidthF(1)
        painter.setPen(outline)
        painter.setBrush(QColor(theme.WHITE_PIECE if white else theme.BLACK_PIECE))
        painter.drawPath(path)

    def _paint_coordinates(self, painter: QPainter) -> None:
        font = QFont()
        font.setFamilies(list(theme.FONT_FAMILIES))
        font.setPixelSize(self._cfg.font.coordinate_px)
        painter.setFont(font)
        painter.setPen(QColor(theme.BOARD_COORDINATE))
        margin = self._cfg.board.margin_px
        for index in range(self._n):
            file = index if self._white_at_bottom else self._n - 1 - index
            rank = index if not self._white_at_bottom else self._n - 1 - index
            column_rect = self.square_rect(chess.square(file, 0 if self._white_at_bottom else self._n - 1))
            row_rect = self.square_rect(chess.square(0 if self._white_at_bottom else self._n - 1, rank))
            letter = QRectF(column_rect.left(), column_rect.bottom(), column_rect.width(), margin)
            digit = QRectF(row_rect.left() - margin, row_rect.top(), margin, row_rect.height())
            painter.drawText(letter, Qt.AlignmentFlag.AlignCenter, chess.FILE_NAMES[file])
            painter.drawText(digit, Qt.AlignmentFlag.AlignCenter, chess.RANK_NAMES[rank])
