"""Small building blocks shared by the tool tabs (Maintenance, Manual, the square probe): cards, muted help text, button rows,
two-column pages and the button roles (primary, danger, compact). Only layout and object names: the look itself is the style
sheet of ``utils/theme.py``.
"""

from __future__ import annotations

from typing import Iterable, Optional, Union

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLayout,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)

from desktop_app.utils import theme


def card(title: str, help_text: str = "") -> tuple[QFrame, QVBoxLayout]:
    """A rounded panel with a bold title and, below it, an optional line of muted help text. Returns the frame and the layout
    to add the content to."""
    frame = QFrame()
    frame.setObjectName(theme.CARD_OBJECT_NAME)
    layout = QVBoxLayout(frame)
    heading = QLabel(title)
    heading.setObjectName(theme.CARD_TITLE_OBJECT_NAME)
    layout.addWidget(heading)
    if help_text:
        layout.addWidget(muted(help_text))
    return frame, layout


def muted(text: str = "") -> QLabel:
    """A wrapped label in the muted text colour (help, notes, counts)."""
    label = QLabel(text)
    label.setObjectName(theme.MUTED_OBJECT_NAME)
    label.setWordWrap(True)
    return label


def field_label(text: str) -> QLabel:
    """The caption in front of a field, in the muted colour, kept on one line."""
    label = QLabel(text)
    label.setObjectName(theme.MUTED_OBJECT_NAME)
    return label


def row(*widgets: QWidget, stretch: bool = True) -> QHBoxLayout:
    """Widgets side by side, left aligned (the room that is left goes to the right)."""
    layout = QHBoxLayout()
    for widget in widgets:
        layout.addWidget(widget)
    if stretch:
        layout.addStretch(1)
    return layout


def primary(button: QPushButton) -> QPushButton:
    """The main action of a card (accent colour)."""
    button.setObjectName(theme.PRIMARY_OBJECT_NAME)
    return button


def danger(button: QPushButton) -> QPushButton:
    """An action that stops or undoes something (red outline)."""
    button.setObjectName(theme.DANGER_OBJECT_NAME)
    return button


def compact(button: QPushButton, tooltip: str = "") -> QPushButton:
    """A small square-ish button for a sign or an arrow (- / +, X+, Y-): as wide as two line heights."""
    button.setObjectName(theme.STEP_OBJECT_NAME)
    side = button.sizeHint().height()
    button.setMinimumWidth(2 * side)
    button.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Fixed)
    if tooltip:
        button.setToolTip(tooltip)
    return button


def no_stretch(widget: QWidget, min_width_px: int = 0) -> QWidget:
    """Keep a field (combo box, spin box) at its natural width, at least ``min_width_px``, instead of filling the row."""
    widget.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Fixed)
    widget.setFixedWidth(max(widget.sizeHint().width(), min_width_px))
    return widget


Cell = Union[QWidget, QLayout, tuple[Union[QWidget, QLayout], int], None]


def grid_line(grid: QGridLayout, line: int, *cells: Cell) -> None:
    """Put ``cells`` on ``line`` of ``grid``, one after the other from column 0: a widget or a layout takes one column,
    ``(item, span)`` takes ``span`` columns, ``None`` leaves a column empty. No column number is ever written by hand."""
    column = 0
    for cell in cells:
        item, span = cell if isinstance(cell, tuple) else (cell, 1)
        if isinstance(item, QLayout):
            grid.addLayout(item, line, column, 1, span)
        elif item is not None:
            grid.addWidget(item, line, column, 1, span)
        column += span


def end_grid(grid: QGridLayout) -> QGridLayout:
    """The room to the right of the last column goes to an empty column, so the cells keep their natural width."""
    grid.setColumnStretch(grid.columnCount(), 1)
    return grid


def two_columns(left: Iterable[QWidget], right: Iterable[QWidget], footer: Optional[QWidget] = None) -> QScrollArea:
    """A scrollable page with two columns of cards (each column keeps its cards at the top) and an optional footer below."""
    content = QWidget()
    content.setObjectName(theme.PAGE_OBJECT_NAME)
    outer = QVBoxLayout(content)
    columns = QHBoxLayout()
    for widgets in (left, right):
        column = QVBoxLayout()
        for widget in widgets:
            column.addWidget(widget)
        column.addStretch(1)
        columns.addLayout(column, 1)
    outer.addLayout(columns, 1)
    if footer is not None:
        outer.addWidget(footer)
    scroll = QScrollArea()
    scroll.setWidgetResizable(True)
    scroll.setFrameShape(QFrame.Shape.NoFrame)
    scroll.setWidget(content)
    return scroll


def fill(layout: QLayout) -> QVBoxLayout:
    """``layout`` with no margins, as the whole of a tab."""
    layout.setContentsMargins(0, 0, 0, 0)
    assert isinstance(layout, QVBoxLayout)
    return layout


ALIGN_CENTER = Qt.AlignmentFlag.AlignCenter
