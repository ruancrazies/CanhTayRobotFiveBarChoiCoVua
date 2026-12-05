"""The "Bù góc" strip of the main window, visible on every tab: could each motor be brought to its angle, with the arm on?

It only shows (``AngleWatch``) and asks the board ``CL ?`` until it answers: no motor is ever moved from here.
"""

from __future__ import annotations

import html
import logging
import time
from typing import Callable, Optional

from PySide6.QtWidgets import QGroupBox, QHBoxLayout, QLabel, QWidget

from desktop_app.utils import theme
from desktop_app.utils.settings import Settings
from fivebar_app.arm_events import BoardLine, Esp32Status, StepperStat
from fivebar_app.esp32_monitor import Esp32State
from final_app.angle_watch import BAD, AngleWatch, View
from final_app.gui.bridge import FinalBridge

logger = logging.getLogger(__name__)

COLORS = {"ok": "#3ccf6e", "warn": "#f0a53a", "err": "#ff5b5b", "run": "#6aa0ff", "info": theme.TEXT}
ASK_EVERY_S = 2.0


class AnglePanel(QGroupBox):
    def __init__(
        self, bridge: FinalBridge, settings: Settings, send: Optional[Callable[[str], bool]], parent: Optional[QWidget] = None
    ) -> None:
        super().__init__("Bù góc – kết quả lần chạy gần nhất", parent)
        self._send = send
        self._asked = -1e9
        self.watch = AngleWatch(360.0 / settings.drive.pulses_per_rev)
        layout = QHBoxLayout(self)
        self.labels = [QLabel(), QLabel()]
        for label in self.labels:
            label.setWordWrap(True)
            layout.addWidget(label, 1)
        bridge.stepperStat.connect(self.on_stat)
        bridge.boardLine.connect(self.on_line)
        bridge.esp32Status.connect(self.on_status)
        self._show()

    def on_status(self, status: Esp32Status) -> None:
        if status.state != Esp32State.TESTER.value:
            self.watch.reset()
        self._asked = -1e9
        self._show()

    def on_line(self, line: BoardLine) -> None:
        if line.text.startswith("READY,"):
            self.watch.reset()
        self.watch.on_line(line.text)
        self._show()

    def on_stat(self, stat: StepperStat) -> None:
        for motor, view in self.watch.on_stat(stat):
            text = "Động cơ %d: %s" + (" | %s" if view.detail else "%s")
            (logger.warning if view.level == BAD else logger.info)(text, motor, view.headline, view.detail)
        now = time.monotonic()
        if not self.watch.known and self._send is not None and now - self._asked > ASK_EVERY_S:
            self._asked = now
            self._send("CL ?")  # an unknown word changes nothing: the board only answers its state
        self._show()

    def _show(self) -> None:
        for k, label in enumerate(self.labels):
            text = self._text(k, self.watch.view(k))
            if text != label.text():
                label.setText(text)

    @staticmethod
    def _text(k: int, view: View) -> str:
        detail = f'<br><span style="color:{theme.TEXT_MUTED}">{html.escape(view.detail)}</span>' if view.detail else "<br>&nbsp;"
        return f'<b>Động cơ {k + 1}:</b> <b style="color:{COLORS[view.level]}">{html.escape(view.headline)}</b>{detail}'
