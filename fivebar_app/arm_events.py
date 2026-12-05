"""Events this application adds to the Event Bus (frozen dataclasses, like every event of ``desktop_app.core.event_bus``)."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

from desktop_app.core.event_bus import Notification

# ``ArmPose.action`` values.
ACTION_REST = "rest"
ACTION_TRAVEL = "travel"
ACTION_DESCEND = "descend"
ACTION_GRIP = "grip"
ACTION_RELEASE = "release"
ACTION_ASCEND = "ascend"


@dataclass(frozen=True)
class ArmPose(Notification):
    """One frame of the arm: joint angles, gripper point, Z position (0 = TOP, 1 = BOTTOM) and gripper state."""

    alpha_deg: float
    beta_deg: float
    x_mm: float
    y_mm: float
    z_frac: float
    gripping: bool
    action: str
    move_uci: str = ""  # the chess move being played, "" at rest


@dataclass(frozen=True)
class Esp32Status(Notification):
    """What the ESP32 monitor knows. ``state`` is an ``Esp32State`` value; ``detail`` is English, for the log and a tooltip."""

    state: str
    port: str = ""
    firmware: str = ""
    protocol: int = 0
    detail: str = ""
    alarms: tuple[str, ...] = ()


@dataclass(frozen=True)
class StepperStat(Notification):
    """One ``STAT`` line of the firmware (firmware/src/main.cpp): step counters, step rates (steps/s) and the two limit switches of
    the joint steppers, motor 1 (alpha) first, then the Z stepper (A4988, motor 3)."""

    pos: tuple[int, int]
    rate: tuple[int, int]
    limit: tuple[bool, bool]  # the Z switches: TOP (pin 35), BOTTOM (pin 34)
    angles: tuple[float, float] = (-1.0, -1.0)  # AS5600 #1, #2 (degrees 0..360); -1 = no I2C answer, -2 = no magnet seen
    z_rate: int = 0  # Z stepper speed, steps/s, signed: > 0 raises Z
    servo_us: int = 0  # servo pulse width; 0 = no pulse
    z_pos: Optional[int] = None  # Z step counter (0 = TOP after a Z HOME); None: an old firmware (Z on an L298), flash firmware/


@dataclass(frozen=True)
class BoardLine(Notification):
    """Any other line of the bench-test firmware (``PONG``, ``READY``, ``I2C``, ``CAP...``, ``SVDBG``, ``ERR``, ``OK``): the hardware
    test tab reads them."""

    text: str


@dataclass(frozen=True)
class StepperMessage(Notification):
    """A line of the bench-test firmware worth showing (``ERR,limit``, ``READY,...``); ``text`` is the raw line."""

    text: str


# ``ArmPose.move_uci`` of the frames played by the manual control (the arm view shows "Điều khiển thủ công" instead of a move).
MANUAL_TAG = "manual"


@dataclass(frozen=True)
class ManualStatus(Notification):
    """The manual control started (``busy``) or finished a motion. ``message_id`` is a string id of ``fivebar_app.gui.strings``
    (``manual.msg.*``), ``values`` fill its fields; ``ok`` is False when the motion was refused or stopped."""

    busy: bool
    message_id: str = ""
    values: tuple[tuple[str, str], ...] = ()
    ok: bool = True


@dataclass(frozen=True)
class GeometryChanged(Notification):
    """The arm dimensions in use changed (the "Kích thước cánh tay" tab applied a draft). ``saved`` is True once written to disk."""

    saved: bool = False
