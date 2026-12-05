"""Requests and notices that travel between the GUI and whatever owns the engine, camera and robot (SPEC 2 rule 2, 11.1).

``FsmRequest`` (fsm.py) covers everything the FSM decides. The few things the FSM does NOT decide have their own events
here, so the GUI never holds a handle on the camera, the engine or the Robot Commander: it publishes a request and the
owner of that resource, subscribed to the bus, acts on it and answers with a notification.

* ``EmergencyStopRequest`` is the only request that must reach the hardware owner at once. The GUI also raises the ESTOP
  alarm to the FSM itself (``FsmRequest(ALARM, alarm="ESTOP")``), so the state machine reaches ERROR_RECOVER even when
  nobody listens for this request (no robot connected).
* Everything is a frozen dataclass of plain values: no Qt, no hardware, no vision types.

This module imports only the Event Bus, so ``core/`` keeps its rule of never importing ``gui/``.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Optional

from desktop_app.core.event_bus import Notification, Request


# --------------------------------------------------------------------------- #
# GUI -> owner of a resource
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class EmergencyStopRequest(Request):
    """The operator pressed Emergency Stop: send ESTOP to the ESP32 now."""


@dataclass(frozen=True)
class SetModeRequest(Request):
    """Play at another difficulty from the next engine move on. ``mode`` is an engine mode key (``MODE_KEYS``)."""

    mode: str


@dataclass(frozen=True)
class SelectCameraRequest(Request):
    """Use this camera. ``name`` is what the operating system calls it; ``index`` is what the camera manager opens."""

    index: int
    name: str


@dataclass(frozen=True)
class LoadModelRequest(Request):
    """Load this YOLO model file (``.pt`` or ``.onnx``). The owner answers with ``ModelLoaded`` or ``ModelLoadFailed``."""

    path: str


@dataclass(frozen=True)
class UseFallbackRequest(Request):
    """The model could not be loaded and the operator accepted the OpenCV fallback (or refused it: ``accepted`` False)."""

    accepted: bool


@dataclass(frozen=True)
class ResumeOrNewRequest(Request):
    """The operator's answer to ``ResumeOrNewAsked``: go on with the saved game, or start a new one."""

    resume: bool


@dataclass(frozen=True)
class DemoStartRequest(Request):
    """Demo only: start a game with one click. The demo session switches the system on (as YOLO_ON would) when it is off, then
    sends START with ``human_color`` once SETUP_CHECK is reached; in SETUP_CHECK it sends START at once."""

    human_color: bool


@dataclass(frozen=True)
class TakeBackRequest(Request):
    """Demo only: undo the human's last move and the engine's answer, so the human plays that move again. The demo session
    acts on it in WAIT_HUMAN; the owner of the real robot ignores it (the pieces on the board would no longer match)."""


@dataclass(frozen=True)
class PromotionChoiceRequest(Request):
    """The operator's choice for an uncertain promotion piece (``piece`` is a python-chess piece type)."""

    piece: int


@dataclass(frozen=True)
class JogRequest(Request):
    """Move one axis by a small step (Maintenance tab; the owner refuses unless the FSM is idle).

    ``axis`` is ``"alpha"``, ``"beta"`` or ``"z"``; ``delta`` is degrees for a joint and millimetres for Z.
    """

    axis: str
    delta: float


@dataclass(frozen=True)
class MaintenanceRequest(Request):
    """A Maintenance or Calibration action without parameters, named by ``action``."""

    action: str


@dataclass(frozen=True)
class HoverRequest(Request):
    """Take the gripper (Z up, no piece) over ``target`` plus ``(dx, dy)`` mm: Maintenance and Calibration tabs, to measure offsets.

    ``target`` is a square name (``"e4"``) or ``"park"``. For a square the point is its geometric centre plus the given offset, not
    the offset saved in the CorrectionMap: the operator is measuring what that offset has to be. The owner refuses unless the FSM is
    idle, answers with ``MaintenanceDone`` (action ``hover``).
    """

    target: str
    dx: float = 0.0
    dy: float = 0.0


@dataclass(frozen=True)
class MeasureOffsetRequest(Request):
    """Read where the gripper is now and answer with ``OffsetMeasured``: the offset that makes ``square`` aim at this point.

    Nothing is saved or moved: the operator looks at the proposal (it fills the draft of the probe) and saves it with
    ``SetOffsetsRequest``. The owner refuses unless the FSM is idle, and when a joint disagrees with its AS5600.
    """

    square: str


@dataclass(frozen=True)
class SetOffsetsRequest(Request):
    """Record offsets in the CorrectionMap and save the file: ``offsets`` is ``((square, dx, dy), ...)`` in mm.

    With ``replace`` the map becomes exactly these offsets, otherwise only the named squares change; (0, 0) removes a square's
    offset. All or nothing: one bad value refuses the whole request. The owner refuses unless the FSM is idle and answers with
    ``MaintenanceDone`` (action ``set_offsets``) and, on success, ``CorrectionMapChanged``.
    """

    offsets: tuple[tuple[str, float, float], ...]
    replace: bool = False


@dataclass(frozen=True)
class ManualRequest(Request):
    """One action of the Manual tab (the two steppers, the Z motor and the gripper servo), named by ``action`` (``MANUAL_*``).

    ``axis`` is ``"alpha"`` or ``"beta"`` for the joint actions and ignored otherwise; ``value`` is the step in degrees for
    ``MANUAL_JOINT_STEP``, the target angle in degrees for ``MANUAL_JOINT_GOTO`` and ``MANUAL_SERVO``, and ignored otherwise.
    The owner of the robot refuses every action unless the FSM is idle and answers with ``ManualDone`` (and ``ManualPosition``
    after an action that may have moved something). ``MANUAL_Z_STOP`` and ``MANUAL_DISABLE`` do not wait behind a move that runs.
    """

    action: str
    axis: str = ""
    value: float = 0.0


MAINTENANCE_RESET_CORRECTION_MAP = "reset_correction_map"
MAINTENANCE_CHECK_CONNECTIONS = "check_connections"
MAINTENANCE_REHOME = "rehome"
MAINTENANCE_SHOW_CORRECTION_MAP = "show_correction_map"  # answered with CorrectionMapChanged; allowed in every state
MAINTENANCE_JOG = "jog"  # the ``action`` of the MaintenanceDone that answers a JogRequest (not a MaintenanceRequest action)
MAINTENANCE_HOVER = "hover"  # ... that answers a HoverRequest
MAINTENANCE_SET_OFFSETS = "set_offsets"  # ... that answers a SetOffsetsRequest
MAINTENANCE_MEASURE_OFFSET = "measure_offset"  # ... a MeasureOffsetRequest that was refused (the success is an OffsetMeasured)
MANUAL_JOINT_STEP = "joint_step"  # turn one stepper by ``value`` degrees from where it is (RobotCommander.jog_joint)
MANUAL_JOINT_GOTO = "joint_goto"  # turn one stepper to the angle ``value`` (RobotCommander.move_joints_to)
MANUAL_Z_UP = "z_up"  # the DC motor: raise Z to the top switch
MANUAL_Z_DOWN = "z_down"  # the DC motor: lower Z to the bottom switch
MANUAL_Z_STOP = "z_stop"  # the DC motor: brake now
MANUAL_SERVO = "servo"  # the gripper servo to the angle ``value``
MANUAL_ENABLE = "enable"  # enable both stepper drivers
MANUAL_DISABLE = "disable"  # disable both stepper drivers (the homing is lost)
MANUAL_READ_POSITION = "read_position"  # ask POS and publish it as a ManualPosition
MANUAL_ACTIONS = frozenset(
    {
        MANUAL_JOINT_STEP,
        MANUAL_JOINT_GOTO,
        MANUAL_Z_UP,
        MANUAL_Z_DOWN,
        MANUAL_Z_STOP,
        MANUAL_SERVO,
        MANUAL_ENABLE,
        MANUAL_DISABLE,
        MANUAL_READ_POSITION,
    }
)
MAINTENANCE_ACTIONS = frozenset(
    {MAINTENANCE_RESET_CORRECTION_MAP, MAINTENANCE_CHECK_CONNECTIONS, MAINTENANCE_REHOME, MAINTENANCE_SHOW_CORRECTION_MAP}
)


# --------------------------------------------------------------------------- #
# Owner of a resource -> GUI
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class ModelLoaded(Notification):
    path: str


@dataclass(frozen=True)
class ModelLoadFailed(Notification):
    """The model was refused; the old one stays in use (SPEC 8.2). The GUI then asks about the OpenCV fallback."""

    path: str
    reason: str


@dataclass(frozen=True)
class ResumeOrNewAsked(Notification):
    """An unfinished game exists: the GUI asks ``msg.resume_or_new`` and answers with ``ResumeOrNewRequest``."""


@dataclass(frozen=True)
class PromotionChoiceAsked(Notification):
    """The detector is unsure of the promotion piece: the GUI asks ``msg.choose_promotion``."""


@dataclass(frozen=True)
class CameraStatus(Notification):
    """The camera manager lost the camera or got it back."""

    lost: bool


@dataclass(frozen=True)
class DetectorStatus(Notification):
    """What the Move Detector sees in WAIT_HUMAN (for the camera overlay and the status line)."""

    stable_frames: int
    required_frames: int
    candidate_uci: Optional[str] = None
    no_match_warning: bool = False
    needs_promotion_choice: bool = False


@dataclass(frozen=True)
class SuspectSquares(Notification):
    """Squares where the camera and the expected position disagree (ERROR_RECOVER highlights them). Empty = none."""

    squares: tuple[str, ...]


@dataclass(frozen=True)
class ConnectionReport(Notification):
    """Result of ``MaintenanceRequest(check_connections)``: one entry per link, ``True`` when it answered."""

    esp32: bool
    camera: bool
    engine: bool
    esp32_detail: str = ""  # why the ESP32 failed when it answered but must not be used (firmware mismatch), in English; "" otherwise


@dataclass(frozen=True)
class CorrectionMapChanged(Notification):
    """The CorrectionMap now holds exactly these offsets, ``((square, dx, dy), ...)`` in mm (every square with an offset, sorted).

    Published after every change and in answer to ``MaintenanceRequest(show_correction_map)``.
    """

    offsets: tuple[tuple[str, float, float], ...]


@dataclass(frozen=True)
class OffsetMeasured(Notification):
    """Answer to ``MeasureOffsetRequest``: the gripper is at (``x``, ``y``) mm and ``square`` would need (``dx``, ``dy``) to aim there.

    ``dx``, ``dy`` is the point minus the GEOMETRIC centre of the square (it replaces the offset in force, it is not added to it).
    ``within_limit`` is False when either value is over ``correction_map.max_offset_mm``: such an offset cannot be saved.
    """

    square: str
    x: float
    y: float
    dx: float
    dy: float
    within_limit: bool


@dataclass(frozen=True)
class MaintenanceDone(Notification):
    """A maintenance action finished (``ok``) or was refused (``detail`` says why, in English)."""

    action: str
    ok: bool
    detail: str = ""


@dataclass(frozen=True)
class ManualDone(Notification):
    """A manual action finished (``ok``) or was refused (``detail`` says why, in English)."""

    action: str
    ok: bool
    detail: str = ""


@dataclass(frozen=True)
class ManualPosition(Notification):
    """What ``POS`` said after a manual action: commanded angles ``a``, ``b``, AS5600 angles ``sa``, ``sb`` (degrees), the Z state
    (``TOP`` / ``BOTTOM`` / ``MID``) and whether the Commander counts the arm as homed."""

    a: float
    b: float
    sa: float
    sb: float
    z: str
    homed: bool


@dataclass(frozen=True)
class FirmwareChecked(Notification):
    """The owner asked the ESP32 ``INFO`` and compared it with the configuration (on every connect and every connection check).

    ``ok`` is False when the firmware version or the protocol version differs; ``detail`` then says how, in English.
    """

    ok: bool
    firmware: str
    protocol: int
    expected_firmware: str
    expected_protocol: int
    detail: str = ""


@dataclass(frozen=True)
class SettingsChanged(Request):
    """The Settings tab saved ``settings.yaml``: the owner of the robot takes ``settings`` into use (only while the FSM is idle)."""

    settings: Any


@dataclass(frozen=True)
class SettingsApplied(Notification):
    """Answer to a ``SettingsChanged``: ``ok`` False means it was refused (``detail`` says why, in English) and nothing changed."""

    ok: bool
    detail: str = ""
