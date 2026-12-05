"""Look of the desktop GUI, in one place (SPEC 11.1): colours, fonts and the Qt style sheet (QSS).

Sizes come from the ``gui`` section of config/settings.yaml (rule 7); only colours and font names, which are not
behaviour, live here. The font list starts with families that draw Vietnamese diacritics correctly on Windows, macOS and
Linux; Qt takes the first one that is installed.
"""

from __future__ import annotations

import tempfile
from pathlib import Path

from desktop_app.utils.settings import GuiConfig

FONT_FAMILIES = ("Segoe UI", "Noto Sans", "DejaVu Sans", "Arial", "sans-serif")

# Window and text.
BACKGROUND = "#1f2329"
SURFACE = "#2a2f37"
SURFACE_RAISED = "#343a44"
BORDER = "#444b57"
TEXT = "#e8eaed"
TEXT_MUTED = "#9aa3b0"
ACCENT = "#4c8dff"
ACCENT_HOVER = "#6aa0ff"
DISABLED_TEXT = "#6b7381"

# Emergency Stop: red, and it keeps its look when other buttons are disabled.
DANGER = "#d93025"
DANGER_HOVER = "#f0463b"
DANGER_TEXT = "#ffffff"

# Virtual board.
BOARD_LIGHT = "#f0d9b5"
BOARD_DARK = "#b58863"
BOARD_FRAME = "#2a2f37"
BOARD_COORDINATE = "#c9ced6"
WHITE_PIECE = "#ffffff"
WHITE_PIECE_OUTLINE = "#202020"
BLACK_PIECE = "#111111"
BLACK_PIECE_OUTLINE = "#d8d8d8"
HIGHLIGHT_LAST_MOVE = "#e6c84a"
HIGHLIGHT_SELECTED = "#4c8dff"
HIGHLIGHT_TARGET = "#46b36b"
HIGHLIGHT_SUSPECT = "#d93025"
HIGHLIGHT_CHECK = "#e53935"  # the glow under a king in check
# Translucent fills: Qt reads an 8 digit colour as #AARRGGBB, so the alpha goes first (see with_alpha).
ALPHA_LAST_MOVE = "66"
ALPHA_TARGET = "88"
ALPHA_CHECK = "cc"

# Banners over the board (gui/announce_overlay.py).
ANNOUNCE_CHECK = "#ef8a17"
ANNOUNCE_WIN = "#2e9e5b"
ANNOUNCE_LOSS = "#c62828"
ANNOUNCE_DRAW = "#5c6bc0"
ANNOUNCE_TEXT = "#ffffff"
ANNOUNCE_SHADOW = "#66000000"  # #AARRGGBB
ANNOUNCE_DIM = "#8c11151a"  # the board is dimmed under an end-of-game banner, #AARRGGBB
CONFETTI_COLORS = ("#ffd54f", "#4fc3f7", "#81c784", "#e57373", "#ba68c8", "#ffb74d", "#f06292", "#ffffff")

# Settings tab.
CFG_ASSUMED = "#e6c84a"  # marker of a value not yet confirmed on the hardware
CFG_CONFIRMED = "#46b36b"
CFG_DIRTY = "#4c8dff"  # outline of a value that differs from the saved one

# Camera overlay.
OVERLAY_GRID = "#46b36b"
OVERLAY_CORNER = "#e6c84a"
OVERLAY_SUSPECT = "#d93025"
OVERLAY_CANDIDATE = "#4c8dff"

# Status line.
STATUS_OK = "#46b36b"
STATUS_WARN = "#e6c84a"
STATUS_ERROR = "#d93025"

ESTOP_OBJECT_NAME = "estopButton"
STATUS_OBJECT_NAME = "statusLabel"
HEADING_OBJECT_NAME = "heading"
MUTED_OBJECT_NAME = "muted"
CHIP_OBJECT_NAME = "chip"
PRIMARY_OBJECT_NAME = "primaryButton"
BANNER_OBJECT_NAME = "warningBanner"
CELL_EDITOR_OBJECT_NAME = "cellEditor"
CARD_OBJECT_NAME = "card"
CARD_TITLE_OBJECT_NAME = "cardTitle"
DANGER_OBJECT_NAME = "dangerButton"
STEP_OBJECT_NAME = "stepButton"
PAGE_OBJECT_NAME = "page"
READOUT_OBJECT_NAME = "readout"


def with_alpha(color: str, alpha_hex: str) -> str:
    """``#rrggbb`` made translucent: ``#aarrggbb`` (the form Qt's QColor reads)."""
    return "#" + alpha_hex + color.lstrip("#")


def font_family_css() -> str:
    """The font list as a CSS ``font-family`` value (names with a space are quoted)."""
    return ", ".join(f'"{name}"' if " " in name else name for name in FONT_FAMILIES)


# Arrows of the spin and combo boxes. A styled sub-control loses Qt's own arrow, so the arrows are drawn as tiny SVG files written
# once into the temporary folder (QSS can only point at a file). Shape: a triangle in a 10 x 6 box.
_ARROW_SVG = (
    '<svg xmlns="http://www.w3.org/2000/svg" width="10" height="6" viewBox="0 0 10 6">'
    '<path d="{shape}" fill="{color}"/></svg>'
)
_ARROW_SHAPES = {"up": "M0 6 L5 0 L10 6 Z", "down": "M0 0 L5 6 L10 0 Z"}
ARROW_FOLDER_NAME = "chessrobot_theme"


def arrow_icons() -> dict[str, str]:
    """``{"up": path, "down": path, "up_disabled": path, "down_disabled": path}``: the arrow files, written when missing or
    different. Paths use forward slashes, the form a style sheet ``url()`` takes on every system."""
    folder = Path(tempfile.gettempdir()) / ARROW_FOLDER_NAME
    folder.mkdir(parents=True, exist_ok=True)
    found: dict[str, str] = {}
    for name, shape in _ARROW_SHAPES.items():
        for suffix, color in (("", TEXT), ("_disabled", DISABLED_TEXT)):
            path = folder / f"{name}{suffix}.svg"
            svg = _ARROW_SVG.format(shape=shape, color=color)
            if not path.is_file() or path.read_text(encoding="utf-8") != svg:
                path.write_text(svg, encoding="utf-8")
            found[f"{name}{suffix}"] = path.as_posix()
    return found


def build_stylesheet(gui: GuiConfig) -> str:
    """The application style sheet. Sizes from ``gui`` of settings.yaml."""
    base, title = gui.font.base_px, gui.font.title_px
    arrows = arrow_icons()
    return f"""
* {{
    font-family: {font_family_css()};
    font-size: {base}px;
    color: {TEXT};
}}
QMainWindow, QDialog, QWidget#root {{
    background: {BACKGROUND};
}}
QTabWidget::pane {{
    border: 1px solid {BORDER};
    background: {BACKGROUND};
}}
QTabBar::tab {{
    background: {SURFACE};
    padding: 8px 18px;
    border: 1px solid {BORDER};
    border-bottom: none;
    font-size: {title}px;
}}
QTabBar::tab:selected {{
    background: {SURFACE_RAISED};
    color: {ACCENT_HOVER};
}}
QLabel#{HEADING_OBJECT_NAME} {{
    font-size: {title}px;
    font-weight: bold;
}}
QLabel#{STATUS_OBJECT_NAME} {{
    font-size: {title}px;
    padding: 6px 10px;
    background: {SURFACE};
    border: 1px solid {BORDER};
}}
QPushButton {{
    background: {SURFACE_RAISED};
    border: 1px solid {BORDER};
    padding: 6px 12px;
}}
QPushButton:hover {{
    background: {ACCENT};
}}
QPushButton:checked {{
    background: {ACCENT};
}}
QPushButton:disabled {{
    color: {DISABLED_TEXT};
    background: {SURFACE};
}}
QPushButton#{ESTOP_OBJECT_NAME} {{
    background: {DANGER};
    color: {DANGER_TEXT};
    font-size: {title}px;
    font-weight: bold;
    border: 2px solid {DANGER_HOVER};
}}
QPushButton#{ESTOP_OBJECT_NAME}:hover {{
    background: {DANGER_HOVER};
}}
QPushButton#{ESTOP_OBJECT_NAME}:disabled {{
    background: {DANGER};
    color: {DANGER_TEXT};
}}
QComboBox, QLineEdit, QPlainTextEdit, QListWidget, QTextEdit {{
    background: {SURFACE};
    border: 1px solid {BORDER};
    padding: 4px;
    selection-background-color: {ACCENT};
}}
QComboBox:disabled, QListWidget:disabled {{
    color: {DISABLED_TEXT};
}}
QGroupBox {{
    border: 1px solid {BORDER};
    margin-top: 14px;
    padding-top: 8px;
}}
QGroupBox::title {{
    subcontrol-origin: margin;
    left: 10px;
    padding: 0 4px;
    color: {TEXT_MUTED};
}}
QLabel#{MUTED_OBJECT_NAME} {{
    color: {TEXT_MUTED};
}}
QLabel#{CHIP_OBJECT_NAME} {{
    background: {SURFACE};
    border: 1px solid {BORDER};
    border-radius: 12px;
    padding: 4px 12px;
    color: {TEXT_MUTED};
}}
QPushButton#{PRIMARY_OBJECT_NAME} {{
    background: {ACCENT};
    border: 1px solid {ACCENT_HOVER};
    font-weight: bold;
}}
QPushButton#{PRIMARY_OBJECT_NAME}:hover {{
    background: {ACCENT_HOVER};
}}
QPushButton#{PRIMARY_OBJECT_NAME}:disabled {{
    background: {SURFACE};
    border: 1px solid {BORDER};
    color: {DISABLED_TEXT};
}}
QFrame#{BANNER_OBJECT_NAME} {{
    background: {SURFACE};
    border: 1px solid {BORDER};
    border-left: 4px solid {CFG_ASSUMED};
    border-radius: 4px;
}}
QTreeWidget {{
    background: {SURFACE};
    border: 1px solid {BORDER};
    padding: 4px;
    outline: none;
}}
QTreeWidget::item {{
    padding: 6px 4px;
}}
QTreeWidget::item:selected {{
    background: {ACCENT};
    color: {TEXT};
}}
QTableWidget {{
    background: {BACKGROUND};
    alternate-background-color: {SURFACE};
    border: 1px solid {BORDER};
    gridline-color: {BORDER};
}}
QTableWidget::item {{
    padding: 4px 8px;
}}
QHeaderView::section {{
    background: {SURFACE_RAISED};
    color: {TEXT_MUTED};
    border: none;
    border-bottom: 1px solid {BORDER};
    padding: 6px 8px;
    font-weight: bold;
}}
QLineEdit#{CELL_EDITOR_OBJECT_NAME} {{
    background: transparent;
    border: 1px solid transparent;
    border-radius: 3px;
    padding: 3px 6px;
}}
QLineEdit#{CELL_EDITOR_OBJECT_NAME}:hover {{
    border: 1px solid {BORDER};
}}
QLineEdit#{CELL_EDITOR_OBJECT_NAME}:focus {{
    background: {SURFACE};
    border: 1px solid {ACCENT};
}}
QLineEdit#{CELL_EDITOR_OBJECT_NAME}[readOnly="true"] {{
    color: {TEXT_MUTED};
}}
QWidget#{PAGE_OBJECT_NAME} {{
    background: {BACKGROUND};
}}
QFrame#{CARD_OBJECT_NAME} {{
    background: {SURFACE};
    border: 1px solid {BORDER};
    border-radius: 8px;
}}
QFrame#{CARD_OBJECT_NAME} QLabel {{
    background: transparent;
}}
QLabel#{CARD_TITLE_OBJECT_NAME} {{
    font-size: {title}px;
    font-weight: bold;
    padding-bottom: 2px;
}}
QPushButton {{
    border-radius: 4px;
}}
QPushButton#{STEP_OBJECT_NAME} {{
    font-weight: bold;
    padding: 6px 8px;
}}
QPushButton#{DANGER_OBJECT_NAME} {{
    background: {SURFACE_RAISED};
    border: 1px solid {DANGER};
    color: {DANGER_TEXT};
}}
QPushButton#{DANGER_OBJECT_NAME}:hover {{
    background: {DANGER};
}}
QPushButton#{DANGER_OBJECT_NAME}:disabled {{
    border: 1px solid {BORDER};
    color: {DISABLED_TEXT};
    background: {SURFACE};
}}
QAbstractSpinBox {{
    background: {BACKGROUND};
    border: 1px solid {BORDER};
    border-radius: 4px;
    padding: 4px 24px 4px 6px;
    selection-background-color: {ACCENT};
}}
QAbstractSpinBox:focus {{
    border: 1px solid {ACCENT};
}}
QAbstractSpinBox:disabled {{
    color: {DISABLED_TEXT};
    background: {SURFACE};
}}
QAbstractSpinBox::up-button, QAbstractSpinBox::down-button {{
    subcontrol-origin: border;
    width: 18px;
    background: {SURFACE_RAISED};
    border-left: 1px solid {BORDER};
}}
QAbstractSpinBox::up-button {{
    subcontrol-position: top right;
    border-top-right-radius: 4px;
}}
QAbstractSpinBox::down-button {{
    subcontrol-position: bottom right;
    border-bottom-right-radius: 4px;
}}
QAbstractSpinBox::up-button:hover, QAbstractSpinBox::down-button:hover {{
    background: {ACCENT};
}}
QAbstractSpinBox::up-arrow {{
    image: url("{arrows['up']}");
    width: 10px;
    height: 6px;
}}
QAbstractSpinBox::down-arrow {{
    image: url("{arrows['down']}");
    width: 10px;
    height: 6px;
}}
QAbstractSpinBox::up-arrow:disabled {{
    image: url("{arrows['up_disabled']}");
}}
QAbstractSpinBox::down-arrow:disabled {{
    image: url("{arrows['down_disabled']}");
}}
QComboBox::drop-down {{
    subcontrol-origin: padding;
    subcontrol-position: top right;
    width: 20px;
    border: none;
}}
QComboBox::down-arrow {{
    image: url("{arrows['down']}");
    width: 10px;
    height: 6px;
}}
QComboBox::down-arrow:disabled {{
    image: url("{arrows['down_disabled']}");
}}
QAbstractSpinBox QLineEdit, QFrame#{CARD_OBJECT_NAME} QAbstractSpinBox QLineEdit {{
    background: transparent;
    border: none;
    padding: 0px;
}}
QComboBox QAbstractItemView {{
    background: {SURFACE};
    border: 1px solid {BORDER};
    selection-background-color: {ACCENT};
}}
QFrame#{CARD_OBJECT_NAME} QComboBox, QFrame#{CARD_OBJECT_NAME} QLineEdit {{
    background: {BACKGROUND};
    border-radius: 4px;
}}
QFrame#{READOUT_OBJECT_NAME} {{
    background: {BACKGROUND};
    border: 1px solid {BORDER};
    border-radius: 6px;
}}
"""
