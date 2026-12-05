"""Banners drawn over the virtual board: "check", and the end of the game (win, loss, draw), with confetti for a win.

The overlay is a transparent child of the board that always covers it and lets every mouse click through. It knows nothing
about chess: the Play tab decides what to announce (``announce``) and when to take a lasting banner away (``clear``).

* A check banner fades in, stays ``gui.announce.check_ms`` and fades out by itself.
* An end-of-game banner fades in over a dimmed board and stays until ``clear`` (a new game, a take back).
* A win also throws ``gui.announce.confetti_count`` pieces of confetti for ``gui.announce.confetti_ms``.

Times and sizes come from ``gui.announce`` of settings.yaml, colours from ``utils/theme.py``.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass
from enum import Enum
from typing import Optional

from PySide6.QtCore import QElapsedTimer, QEasingCurve, QEvent, QObject, QRectF, Qt, QTimer, QVariantAnimation
from PySide6.QtGui import QColor, QFont, QFontMetricsF, QPainter, QPaintEvent
from PySide6.QtWidgets import QWidget

from desktop_app.utils import theme
from desktop_app.utils.settings import GuiConfig, to_seconds


class AnnounceKind(str, Enum):
    CHECK = "check"
    WIN = "win"
    LOSS = "loss"
    DRAW = "draw"


_BANNER_COLOR = {
    AnnounceKind.CHECK: theme.ANNOUNCE_CHECK,
    AnnounceKind.WIN: theme.ANNOUNCE_WIN,
    AnnounceKind.LOSS: theme.ANNOUNCE_LOSS,
    AnnounceKind.DRAW: theme.ANNOUNCE_DRAW,
}


@dataclass
class _Confetti:
    x: float  # share of the width (0 .. 1)
    start: float  # share of the height above the top where it starts (0 .. 1)
    speed: float  # heights per second
    sway_phase: float  # radians
    spin: float  # turns per second
    color: str


class AnnounceOverlay(QWidget):
    """A see-through layer on top of ``parent`` (the board) that draws the banners and the confetti."""

    def __init__(self, gui: GuiConfig, parent: QWidget) -> None:
        super().__init__(parent)
        self._gui = gui
        self._cfg = gui.announce
        self.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents)
        self.setAttribute(Qt.WidgetAttribute.WA_NoSystemBackground)
        self._kind: Optional[AnnounceKind] = None
        self._title = ""
        self._subtitle = ""
        self._lasting = False
        self._progress = 0.0  # 0 = invisible, 1 = fully shown

        self._fade = QVariantAnimation(self)
        self._fade.setDuration(int(self._cfg.fade_ms))
        self._fade.valueChanged.connect(self._on_progress)
        self._fade.finished.connect(self._on_fade_finished)
        self._hold = QTimer(self)
        self._hold.setSingleShot(True)
        self._hold.timeout.connect(self._fade_out)

        self._confetti: list[_Confetti] = []
        self._clock = QElapsedTimer()
        self._frames = QTimer(self)
        self._frames.setInterval(int(self._cfg.frame_ms))
        self._frames.timeout.connect(self._on_frame)

        parent.installEventFilter(self)
        self.setGeometry(parent.rect())
        self.hide()

    # ------------------------------------------------------------------ #
    # What the Play tab calls
    # ------------------------------------------------------------------ #

    def announce(self, kind: AnnounceKind, title: str, subtitle: str = "") -> None:
        """Show a banner. A check fades out by itself; the end of a game stays until ``clear``."""
        self._hold.stop()
        self._kind, self._title, self._subtitle = kind, title, subtitle
        self._lasting = kind is not AnnounceKind.CHECK
        self._confetti = self._throw_confetti() if kind is AnnounceKind.WIN else []
        if self._confetti:
            self._clock.start()
            self._frames.start()
        self.setGeometry(self.parentWidget().rect())
        self.raise_()
        self.show()
        self._run_fade(self._progress, 1.0, QEasingCurve.Type.OutCubic)

    def clear(self) -> None:
        """Take every banner and the confetti away at once."""
        self._hold.stop()
        self._fade.stop()
        self._frames.stop()
        self._confetti = []
        self._kind = None
        self._progress = 0.0
        self.hide()

    @property
    def kind(self) -> Optional[AnnounceKind]:
        """What is shown (or fading), ``None`` when nothing is."""
        return self._kind

    @property
    def title(self) -> str:
        return self._title

    @property
    def subtitle(self) -> str:
        return self._subtitle

    # ------------------------------------------------------------------ #
    # Animation
    # ------------------------------------------------------------------ #

    def _run_fade(self, start: float, end: float, curve: QEasingCurve.Type) -> None:
        self._fade.stop()
        self._fade.setStartValue(start)
        self._fade.setEndValue(end)
        self._fade.setEasingCurve(curve)
        self._fade.start()

    def _on_progress(self, value: object) -> None:
        self._progress = float(value)  # type: ignore[arg-type]
        self.update()

    def _on_fade_finished(self) -> None:
        if self._progress >= 1.0:
            if not self._lasting:
                self._hold.start(int(self._cfg.check_ms))
        elif self._progress <= 0.0 and not self._confetti:
            self.clear()

    def _fade_out(self) -> None:
        self._run_fade(self._progress, 0.0, QEasingCurve.Type.InCubic)

    def _throw_confetti(self) -> list[_Confetti]:
        colors = theme.CONFETTI_COLORS
        return [
            _Confetti(
                x=random.random(),
                start=random.random(),
                speed=(1.0 + random.random()) / to_seconds(self._cfg.confetti_ms),
                sway_phase=random.random() * math.tau,
                spin=random.random() + random.random(),
                color=colors[index % len(colors)],
            )
            for index in range(self._cfg.confetti_count)
        ]

    def _on_frame(self) -> None:
        if to_seconds(self._clock.elapsed()) >= to_seconds(self._cfg.confetti_ms):
            self._frames.stop()
            self._confetti = []
        self.update()

    # ------------------------------------------------------------------ #
    # Qt
    # ------------------------------------------------------------------ #

    def eventFilter(self, watched: QObject, event: QEvent) -> bool:  # noqa: N802 (Qt name)
        if watched is self.parentWidget() and event.type() == QEvent.Type.Resize:
            self.setGeometry(self.parentWidget().rect())
        return super().eventFilter(watched, event)

    def paintEvent(self, event: QPaintEvent) -> None:  # noqa: N802 (Qt name)
        if self._kind is None:
            return
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.setRenderHint(QPainter.RenderHint.TextAntialiasing)
        if self._lasting:
            dim = QColor(theme.ANNOUNCE_DIM)
            dim.setAlphaF(dim.alphaF() * self._progress)
            painter.fillRect(self.rect(), dim)
        self._paint_confetti(painter)
        self._paint_banner(painter)
        painter.end()

    def _fonts(self) -> tuple[QFont, QFont]:
        title = QFont()
        title.setFamilies(list(theme.FONT_FAMILIES))
        title.setPixelSize(self._cfg.title_px)
        title.setBold(True)
        subtitle = QFont(title)
        subtitle.setPixelSize(self._gui.font.title_px)
        subtitle.setBold(False)
        return title, subtitle

    def _paint_banner(self, painter: QPainter) -> None:
        assert self._kind is not None
        title_font, subtitle_font = self._fonts()
        title_metrics, subtitle_metrics = QFontMetricsF(title_font), QFontMetricsF(subtitle_font)
        pad = self._gui.board.margin_px
        text_width = max(title_metrics.horizontalAdvance(self._title), subtitle_metrics.horizontalAdvance(self._subtitle))
        text_height = title_metrics.height() + (subtitle_metrics.height() if self._subtitle else 0.0)
        width = min(self.width() - 2 * pad, text_width + 2 * (2 * pad))
        height = text_height + 2 * pad
        slide = (1.0 - self._progress) * pad  # the banner rises into place while it fades in
        rect = QRectF((self.width() - width) / 2, (self.height() - height) / 2 + slide, width, height)

        painter.setOpacity(self._progress)
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QColor(theme.ANNOUNCE_SHADOW))
        painter.drawRoundedRect(rect.translated(0, pad / 2), pad, pad)
        painter.setBrush(QColor(_BANNER_COLOR[self._kind]))
        painter.drawRoundedRect(rect, pad, pad)

        painter.setPen(QColor(theme.ANNOUNCE_TEXT))
        painter.setFont(title_font)
        title_rect = QRectF(rect.left(), rect.top() + pad, rect.width(), title_metrics.height())
        painter.drawText(title_rect, Qt.AlignmentFlag.AlignCenter, self._title)
        if self._subtitle:
            painter.setFont(subtitle_font)
            subtitle_rect = QRectF(rect.left(), title_rect.bottom(), rect.width(), subtitle_metrics.height())
            painter.drawText(subtitle_rect, Qt.AlignmentFlag.AlignCenter, self._subtitle)
        painter.setOpacity(1.0)

    def _paint_confetti(self, painter: QPainter) -> None:
        if not self._confetti:
            return
        elapsed = to_seconds(self._clock.elapsed())
        size = self._gui.board.highlight_pen_px * 2
        painter.setPen(Qt.PenStyle.NoPen)
        for piece in self._confetti:
            y = (piece.speed * elapsed - piece.start) * self.height()
            if y < -size or y > self.height() + size:
                continue
            x = piece.x * self.width() + math.sin(piece.sway_phase + elapsed * math.tau) * size
            painter.save()
            painter.translate(x, y)
            painter.rotate(math.degrees(piece.spin * elapsed * math.tau))
            painter.setBrush(QColor(piece.color))
            painter.drawRect(QRectF(-size, -size / 2, 2 * size, size))
            painter.restore()
