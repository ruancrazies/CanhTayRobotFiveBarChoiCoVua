"""GuiBridge plus the notifications this application adds (arm poses, ESP32 status, manual control, arm dimensions)."""

from __future__ import annotations

from typing import Optional

from PySide6.QtCore import QObject, Signal

from desktop_app.core.event_bus import EventBus
from desktop_app.gui.bridge import GuiBridge
from fivebar_app.arm_events import ArmPose, Esp32Status, GeometryChanged, ManualStatus, StepperMessage, StepperStat


class FiveBarBridge(GuiBridge):
    armPose = Signal(object)  # ArmPose
    esp32Status = Signal(object)  # Esp32Status
    manualStatus = Signal(object)  # ManualStatus
    geometryChanged = Signal(object)  # GeometryChanged
    stepperStat = Signal(object)  # StepperStat (bench-test firmware)
    stepperMessage = Signal(object)  # StepperMessage (bench-test firmware)

    def __init__(self, bus: EventBus, parent: Optional[QObject] = None) -> None:
        super().__init__(bus, parent)
        self._subscriptions.append(bus.subscribe(ArmPose, self.armPose.emit, receiver=self))
        self._subscriptions.append(bus.subscribe(Esp32Status, self.esp32Status.emit, receiver=self))
        self._subscriptions.append(bus.subscribe(ManualStatus, self.manualStatus.emit, receiver=self))
        self._subscriptions.append(bus.subscribe(GeometryChanged, self.geometryChanged.emit, receiver=self))
        self._subscriptions.append(bus.subscribe(StepperStat, self.stepperStat.emit, receiver=self))
        self._subscriptions.append(bus.subscribe(StepperMessage, self.stepperMessage.emit, receiver=self))

    @property
    def bus(self) -> EventBus:
        return self._bus
