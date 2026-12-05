"""Does the firmware on the ESP32 match this PC's configuration? (pure logic: no Qt, no serial port)

``INFO`` answers ``INFO FW=<firmware.version> PROTO=<protocol version>``. The PC knows both values it expects:

* ``PROTO`` must equal ``PROTOCOL_VERSION`` of config/protocol_commands.py: a different wire protocol means commands may mean
  something else, so the link must not be used;
* ``FW`` must equal ``firmware.version`` of config/settings.yaml: the firmware headers (joint limits, speeds, pins, sensor
  calibration...) are generated from that file, so a different ``FW`` means the board runs limits the PC does not know about.

The firmware reports only these two tokens, so the check cannot see a header that was changed without bumping
``firmware.version``: whoever changes a firmware key bumps the version too (the Settings tab asks for it).
"""

from __future__ import annotations

from dataclasses import dataclass

from config.protocol_commands import PROTOCOL_VERSION
from desktop_app.hardware.protocol import DataLine

FIELD_FIRMWARE = "FW"
FIELD_PROTOCOL = "PROTO"


@dataclass(frozen=True)
class FirmwareCheck:
    """What ``INFO`` said, what the PC expected, and every way they differ (English, for the log)."""

    firmware: str
    protocol: int
    expected_firmware: str
    expected_protocol: int
    problems: tuple[str, ...] = ()

    @property
    def ok(self) -> bool:
        return not self.problems

    @property
    def firmware_matches(self) -> bool:
        return self.firmware == self.expected_firmware

    @property
    def protocol_matches(self) -> bool:
        return self.protocol == self.expected_protocol

    def describe(self) -> str:
        if self.ok:
            return f"firmware {self.firmware}, protocol {self.protocol}: matches the configuration"
        return "; ".join(self.problems)


def verify_firmware(info: DataLine, expected_firmware: str, expected_protocol: int = PROTOCOL_VERSION) -> FirmwareCheck:
    """Compare an ``INFO`` data line with the expected firmware version and protocol version."""
    firmware = str(info.fields[FIELD_FIRMWARE])
    protocol = int(info.fields[FIELD_PROTOCOL])
    problems: list[str] = []
    if protocol != expected_protocol:
        problems.append(f"protocol version is {protocol}, the PC speaks {expected_protocol}")
    if firmware != expected_firmware:
        problems.append(f"firmware version is {firmware!r}, firmware.version in settings.yaml is {expected_firmware!r}")
    return FirmwareCheck(firmware, protocol, expected_firmware, expected_protocol, tuple(problems))
