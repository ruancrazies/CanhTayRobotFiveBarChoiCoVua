"""The bridge of the final window: everything of ``FiveBarBridge`` (arm poses, ESP32 status, STAT lines) plus every other line of the
firmware (``BoardLine``: I2C scan, encoder capture, servo debug), which the hardware test tab reads."""

from __future__ import annotations

from typing import Optional

from PySide6.QtCore import QObject, Signal

from desktop_app.core.event_bus import EventBus
from fivebar_app.arm_events import BoardLine
from fivebar_app.gui.bridge import FiveBarBridge


class FinalBridge(FiveBarBridge):
    boardLine = Signal(object)  # BoardLine

    def __init__(self, bus: EventBus, parent: Optional[QObject] = None) -> None:
        super().__init__(bus, parent)
        self._subscriptions.append(bus.subscribe(BoardLine, self.boardLine.emit, receiver=self))
