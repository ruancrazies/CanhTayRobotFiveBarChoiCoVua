"""The GUI's only door to the rest of the program: the Event Bus, seen as Qt signals (SPEC 2 rule 2, 11.1).

``GuiBridge`` subscribes to every notification the GUI cares about with ``receiver=self``, so each one is delivered in the
GUI thread (queued when it was published from the camera, engine or robot thread) and re-emitted as a Qt signal. Widgets
connect to those signals and never touch the bus or another thread. Requests go the other way through ``request`` /
``publish``; the FSM (or the owner of the resource) decides whether to accept them.

The bridge also keeps the last state and the FSM flags (``FsmStatus``) so a widget created late can read them at once.
"""

from __future__ import annotations

import logging
from typing import Any, Optional

from PySide6.QtCore import QObject, Signal

from desktop_app.core.engine import EngineRestarted
from desktop_app.core.event_bus import Event, EventBus, Notification
from desktop_app.core.fsm import FsmRequest, FsmStatus, RequestRejected, State, StateChanged, Trigger
from desktop_app.core.game_state import GameUpdated
from desktop_app.core.ui_requests import (
    CameraStatus,
    ConnectionReport,
    CorrectionMapChanged,
    DetectorStatus,
    EmergencyStopRequest,
    FirmwareChecked,
    MaintenanceDone,
    ManualDone,
    ManualPosition,
    ModelLoaded,
    ModelLoadFailed,
    OffsetMeasured,
    PromotionChoiceAsked,
    ResumeOrNewAsked,
    SettingsApplied,
    SuspectSquares,
)

logger = logging.getLogger(__name__)

ESTOP_ALARM = "ESTOP"


class GuiBridge(QObject):
    """Bus notifications in, requests out. One per application."""

    stateChanged = Signal(object)  # StateChanged
    statusChanged = Signal(object)  # FsmStatus
    requestRejected = Signal(object)  # RequestRejected
    gameUpdated = Signal(object)  # GameUpdated
    engineRestarted = Signal(object)  # EngineRestarted
    modelLoaded = Signal(object)  # ModelLoaded
    modelLoadFailed = Signal(object)  # ModelLoadFailed
    resumeOrNewAsked = Signal(object)  # ResumeOrNewAsked
    promotionChoiceAsked = Signal(object)  # PromotionChoiceAsked
    cameraStatus = Signal(object)  # CameraStatus
    detectorStatus = Signal(object)  # DetectorStatus
    suspectSquares = Signal(object)  # SuspectSquares
    connectionReport = Signal(object)  # ConnectionReport
    correctionMapChanged = Signal(object)  # CorrectionMapChanged
    maintenanceDone = Signal(object)  # MaintenanceDone
    manualDone = Signal(object)  # ManualDone
    manualPosition = Signal(object)  # ManualPosition
    offsetMeasured = Signal(object)  # OffsetMeasured
    firmwareChecked = Signal(object)  # FirmwareChecked
    settingsApplied = Signal(object)  # SettingsApplied
    alarmRaised = Signal(str)  # alarm code of an ALARM request seen on the bus (camera loss, ESTOP, firmware alarms)

    def __init__(self, bus: EventBus, parent: Optional[QObject] = None) -> None:
        super().__init__(parent)
        self._bus = bus
        self._state = State.IDLE  # the FSM starts in IDLE (YOLO off)
        self._status: Optional[FsmStatus] = None
        routes: tuple[tuple[type[Notification], Any], ...] = (
            (StateChanged, self._on_state_changed),
            (FsmStatus, self._on_status),
            (RequestRejected, self.requestRejected.emit),
            (GameUpdated, self.gameUpdated.emit),
            (EngineRestarted, self.engineRestarted.emit),
            (ModelLoaded, self.modelLoaded.emit),
            (ModelLoadFailed, self.modelLoadFailed.emit),
            (ResumeOrNewAsked, self.resumeOrNewAsked.emit),
            (PromotionChoiceAsked, self.promotionChoiceAsked.emit),
            (CameraStatus, self.cameraStatus.emit),
            (DetectorStatus, self.detectorStatus.emit),
            (SuspectSquares, self.suspectSquares.emit),
            (ConnectionReport, self.connectionReport.emit),
            (CorrectionMapChanged, self.correctionMapChanged.emit),
            (MaintenanceDone, self.maintenanceDone.emit),
            (ManualDone, self.manualDone.emit),
            (ManualPosition, self.manualPosition.emit),
            (OffsetMeasured, self.offsetMeasured.emit),
            (FirmwareChecked, self.firmwareChecked.emit),
            (SettingsApplied, self.settingsApplied.emit),
        )
        self._subscriptions = []
        self._subscriptions.extend(bus.subscribe(event_type, handler, receiver=self) for event_type, handler in routes)
        self._subscriptions.append(bus.subscribe(FsmRequest, self._on_fsm_request, receiver=self))

    # ------------------------------------------------------------------ #
    # Read-only view of the FSM, as last announced on the bus
    # ------------------------------------------------------------------ #

    @property
    def state(self) -> State:
        return self._state

    @property
    def status(self) -> Optional[FsmStatus]:
        """The flags of the last accepted request; ``None`` before the FSM accepted anything."""
        return self._status

    @property
    def pause_pending(self) -> bool:
        return self._status.pause_pending if self._status is not None else False

    @property
    def homing_required(self) -> bool:
        return self._status.homing_required if self._status is not None else False

    @property
    def chain_started(self) -> bool:
        return self._status.chain_started if self._status is not None else False

    def _on_fsm_request(self, request: FsmRequest) -> None:
        if request.trigger is Trigger.ALARM:
            self.alarmRaised.emit(str(request.payload.get("alarm", "")))

    def _on_state_changed(self, event: StateChanged) -> None:
        self._state = event.current
        self.stateChanged.emit(event)

    def _on_status(self, event: FsmStatus) -> None:
        self._status = event
        self._state = event.state
        self.statusChanged.emit(event)

    # ------------------------------------------------------------------ #
    # Requests
    # ------------------------------------------------------------------ #

    def request(self, trigger: Trigger, **payload: Any) -> None:
        """Ask the FSM to handle ``trigger``. It may refuse (``requestRejected``)."""
        self._bus.publish(FsmRequest(trigger, dict(payload)))

    def publish(self, event: Event) -> None:
        """Publish any other request (``ui_requests``)."""
        self._bus.publish(event)

    def emergency_stop(self) -> None:
        """The Emergency Stop button: tell the hardware owner AND the FSM, so one failing path cannot hide the stop.

        ``EmergencyStopRequest`` reaches whoever holds the Robot Commander (it sends ESTOP at once, from this thread). The
        ALARM request puts the FSM into ERROR_RECOVER even when nobody listens for the first (no robot connected).
        """
        logger.warning("Emergency Stop pressed")
        try:
            self._bus.publish(EmergencyStopRequest())
        finally:
            self._bus.publish(FsmRequest(Trigger.ALARM, {"alarm": ESTOP_ALARM}))
