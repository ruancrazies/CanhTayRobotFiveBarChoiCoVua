"""The Log tab (SPEC 11.1): the application log, live.

A logging handler turns each record into a Qt signal, so a record logged from the camera, engine or robot thread is shown
by the GUI thread. The text keeps the English of the log (rule 11: log messages are internal); only the tab, the level
filter and the buttons are Vietnamese. The handler is removed when the tab is destroyed.
"""

from __future__ import annotations

import logging
from typing import Optional

from PySide6.QtCore import QObject, Signal
from PySide6.QtWidgets import QComboBox, QHBoxLayout, QPlainTextEdit, QPushButton, QVBoxLayout, QWidget

from desktop_app.gui.strings_vi import tr
from desktop_app.utils.settings import GuiConfig

LEVELS = (logging.DEBUG, logging.INFO, logging.WARNING, logging.ERROR)


class _Emitter(QObject):
    """Signals can only be emitted by a QObject; the logging handler is not one."""

    record = Signal(int, str)  # level, formatted line


class QtLogHandler(logging.Handler):
    """Hands every record to a Qt signal (queued across threads by Qt itself)."""

    def __init__(self) -> None:
        super().__init__()
        self.emitter = _Emitter()
        self.setFormatter(logging.Formatter("%(asctime)s %(levelname)-7s %(name)s: %(message)s"))

    def emit(self, record: logging.LogRecord) -> None:
        try:
            self.emitter.record.emit(record.levelno, self.format(record))
        except RuntimeError:  # the emitter was deleted with the tab while a thread was still logging
            pass


class LogTab(QWidget):
    """A bounded text view of the log with a minimum-level filter."""

    def __init__(self, gui: GuiConfig, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._lines: list[tuple[int, str]] = []
        self._max_lines = gui.log.max_lines
        self.view = QPlainTextEdit()
        self.view.setReadOnly(True)
        self.view.setMaximumBlockCount(self._max_lines)
        self.level_combo = QComboBox()
        for level in LEVELS:
            self.level_combo.addItem(tr(f"log.level.{logging.getLevelName(level)}"), level)
        self.level_combo.setCurrentIndex(self.level_combo.findData(logging.INFO))
        self.clear_button = QPushButton(tr("button.clear"))

        top = QHBoxLayout()
        top.addWidget(self.level_combo)
        top.addStretch(1)
        top.addWidget(self.clear_button)
        layout = QVBoxLayout(self)
        layout.addLayout(top)
        layout.addWidget(self.view, 1)

        self.level_combo.currentIndexChanged.connect(self._redraw)
        self.clear_button.clicked.connect(self.clear)

        self._handler = QtLogHandler()
        self._handler.emitter.setParent(self)
        self._handler.emitter.record.connect(self.add_line)
        logging.getLogger().addHandler(self._handler)
        self.destroyed.connect(self._detach)

    def _detach(self, *_args: object) -> None:
        logging.getLogger().removeHandler(self._handler)

    @property
    def minimum_level(self) -> int:
        return int(self.level_combo.currentData())

    def add_line(self, level: int, text: str) -> None:
        self._lines.append((level, text))
        del self._lines[: max(0, len(self._lines) - self._max_lines)]
        if level >= self.minimum_level:
            self.view.appendPlainText(text)

    def _redraw(self) -> None:
        self.view.clear()
        shown = [text for level, text in self._lines if level >= self.minimum_level]
        if shown:
            self.view.setPlainText("\n".join(shown))

    def clear(self) -> None:
        self._lines.clear()
        self.view.clear()

    def text(self) -> str:
        return self.view.toPlainText()

    def close_log(self) -> None:
        """Stop listening now (a test or the main window closing)."""
        self._detach()
