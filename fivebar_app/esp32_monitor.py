"""Is the ESP32 connected? A background thread that opens the serial port, asks ``INFO``, then keeps the link alive with ``PING``.

With the main firmware (firmware/) it sends only ``PING`` and ``INFO``, which never move anything.

With the bench-test firmware (thuphancung/src/main.cpp, the one hw_tester_gui.py uses: it answers ``PONG,<enc1>,<enc2>,fw=svtest`` and
streams ``STAT,...`` lines) the state is ``TESTER``: the port stays open, every ``STAT`` line is published as ``StepperStat`` and
``send()`` writes its stepper commands (``ST 1 MOVE 400 800`` ...), which ``fivebar_app.stepper_drive`` builds. Commands and
``STAT`` lines pass through ``fivebar_app.angle_servo``, which does the angle correction and the servo angles. That firmware
has no heartbeat, so ``stop()`` sends ``STOP`` before it closes the port. Opening the port resets most ESP32 boards, so the boot-time
``!alarm:`` lines (for example ``LIMIT_Z`` or ``SENSOR_FAULT`` when the switches or sensors are not wired yet) are read and shown
as warnings. Every change is published on the Event Bus as ``Esp32Status``; ``status`` holds the last one for a window that is
built later. The firmware stops safely when ``PING`` stops, so closing the application needs no extra command.
"""

from __future__ import annotations

import logging
import re
import threading
import time
from enum import Enum
from typing import Callable, Optional, Protocol

from config.protocol_commands import PROTOCOL_VERSION
from desktop_app.core.event_bus import EventBus
from fivebar_app.angle_servo import AngleServo
from fivebar_app.arm_events import BoardLine, Esp32Status, StepperMessage, StepperStat

logger = logging.getLogger(__name__)

ALARM_PREFIX = "!alarm:"
_INFO = re.compile(r"^INFO\s+FW=(\S+)\s+PROTO=(\d+)\s*$")
MISSED_PINGS_BEFORE_LOST = 3
TESTER_FIRMWARE = "svtest"  # fw= of the PONG of the bench-test firmware
TESTER_PREFIXES = ("STAT,", "READY,", "PONG,", "I2C,")  # lines only the bench-test firmware sends
TESTER_SHOWN_PREFIXES = ("ERR,", "READY,", "ZSTOP,")  # bench-test lines published as StepperMessage
SCAN_READY_S = 3.0  # a READY this soon after SCAN is the answer of the I2C scan


class Esp32State(str, Enum):
    NO_PORT = "no_port"  # serial.port is not set
    CONNECTING = "connecting"
    CONNECTED = "connected"  # answers PING and INFO, firmware matches the configuration
    MISMATCH = "mismatch"  # answers, but another firmware or protocol version than the configuration
    UNREACHABLE = "unreachable"  # the port cannot be opened, or nothing answers on it
    LOST = "lost"  # was connected, stopped answering
    TESTER = "tester"  # the bench-test firmware (thuphancung): the steppers can be driven with send()


class SerialLike(Protocol):
    """The part of ``serial.Serial`` this module uses (tests give a fake)."""

    def readline(self) -> bytes: ...
    def write(self, data: bytes) -> object: ...
    def reset_input_buffer(self) -> None: ...
    def close(self) -> None: ...


def open_serial(port: str, baud: int) -> SerialLike:
    """Open ``port`` with a short read timeout so the thread can look at its stop flag."""
    import serial  # imported here: the rest of the application never needs a serial port

    link = serial.Serial()
    link.port = port
    link.baudrate = baud
    link.timeout = 0.1
    link.write_timeout = 1.0
    link.open()
    return link  # type: ignore[return-value]


def parse_stat(line: str) -> Optional[StepperStat]:
    """``STAT,pos1,rate1,pos2,rate2,lim1,lim2,enc1_deg,enc2_deg,zrate,servo_us,zpos`` -> ``StepperStat``; ``None`` for any other
    line. A line without ``zpos`` comes from the old firmware (Z on an L298, ``dc`` in the zrate slot): ``z_pos`` is None then."""
    if not line.startswith("STAT,"):
        return None
    fields = line.split(",")[1:]
    try:
        p1, r1, p2, r2, l1, l2 = (int(value) for value in fields[:6])
    except ValueError:
        return None
    try:
        a1, a2 = float(fields[6]), float(fields[7])
        z_rate, servo_us = int(fields[8]), int(fields[9])
    except (ValueError, IndexError):
        a1 = a2 = -1.0
        z_rate = servo_us = 0
    try:
        z_pos: Optional[int] = int(fields[10])
    except (ValueError, IndexError):
        z_pos = None
    return StepperStat((p1, p2), (r1, r2), (bool(l1), bool(l2)), (a1, a2), z_rate, servo_us, z_pos)


def parse_info(line: str) -> Optional[tuple[str, int]]:
    """``INFO FW=4b-s5 PROTO=1`` -> ``("4b-s5", 1)``; ``None`` for any other line."""
    match = _INFO.match(line.strip())
    return (match.group(1), int(match.group(2))) if match else None


class Esp32Monitor:
    def __init__(
        self,
        bus: EventBus,
        *,
        port: Optional[str],
        baud: int,
        expected_firmware: str,
        expected_protocol: int = PROTOCOL_VERSION,
        ping_interval_s: float = 0.5,
        reply_timeout_s: float = 1.0,
        boot_wait_s: float = 1.5,
        retry_s: float = 2.0,
        steps_per_rev: int = 3200,
        opener: Optional[Callable[[str, int], SerialLike]] = None,
    ) -> None:
        self._bus = bus
        self._port = port.strip() if port else ""
        self._baud = baud
        self._expected_firmware = expected_firmware
        self._expected_protocol = expected_protocol
        self._ping_interval_s = ping_interval_s
        self._reply_timeout_s = reply_timeout_s
        self._boot_wait_s = boot_wait_s
        self._retry_s = retry_s
        self._opener = opener if opener is not None else open_serial
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()
        self._status = Esp32Status(Esp32State.NO_PORT.value if not self._port else Esp32State.CONNECTING.value, self._port)
        self._alarms: list[str] = []
        self._write_lock = threading.Lock()
        self._tester_link: Optional[SerialLike] = None  # set while the bench-test firmware is being served
        self._servo = AngleServo(self._write, steps_per_rev=steps_per_rev)
        self._tester_seen = False
        self._hold_until = 0.0  # a long blocking command (CAP) keeps the board silent: no LOST before this time
        self._last_scan = -1e9  # SCAN makes the firmware print READY too: that READY is not a reset

    # ------------------------------------------------------------------ #

    @property
    def status(self) -> Esp32Status:
        with self._lock:
            return self._status

    def start(self) -> None:
        if self._thread is not None:
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="esp32-monitor", daemon=True)
        self._thread.start()

    @property
    def tester(self) -> bool:
        """True while the bench-test firmware is connected and ``send()`` reaches it."""
        return self._tester_link is not None

    def send(self, line: str) -> bool:
        """One command line for the bench-test firmware (through ``AngleServo``); False when it is not connected."""
        return self.tester and self._servo.command(line)

    def _write(self, line: str) -> bool:
        with self._write_lock:
            link = self._tester_link
            if link is None:
                return False
            if line.strip() == "SCAN":
                self._last_scan = time.monotonic()
            try:
                link.write(f"{line}\n".encode("ascii"))
            except Exception as exc:  # noqa: BLE001 - a dead port: the serving loop notices it and reconnects
                logger.warning("ESP32: cannot send %r: %s", line, exc)
                return False
        logger.debug("ESP32 <- %s", line)
        return True

    def hold(self, seconds: float) -> None:
        """The board will be silent for up to ``seconds`` (an encoder capture blocks its loop): do not call the link lost meanwhile."""
        self._hold_until = time.monotonic() + max(0.0, seconds)

    def stop(self, timeout_s: float = 3.0) -> None:
        self.send("STOP")  # the bench-test firmware has no heartbeat: a running motor would keep running
        self._stop.set()
        thread, self._thread = self._thread, None
        if thread is not None:
            thread.join(timeout=timeout_s)

    def _publish(self, state: Esp32State, firmware: str = "", protocol: int = 0, detail: str = "") -> None:
        status = Esp32Status(state.value, self._port, firmware, protocol, detail, tuple(self._alarms))
        with self._lock:
            if status == self._status and state is not Esp32State.CONNECTING:
                return
            self._status = status
        logger.info("ESP32 %s%s", state.value, f": {detail}" if detail else "")
        self._bus.publish(status)

    # ------------------------------------------------------------------ #
    # Thread
    # ------------------------------------------------------------------ #

    def _run(self) -> None:
        if not self._port:
            self._publish(Esp32State.NO_PORT, detail="serial.port is not set (config/local.yaml or --port)")
            return
        while not self._stop.is_set():
            self._publish(Esp32State.CONNECTING)
            try:
                link = self._opener(self._port, self._baud)
            except Exception as exc:  # noqa: BLE001 - pyserial raises SerialException, OSError or ValueError
                self._publish(Esp32State.UNREACHABLE, detail=f"cannot open {self._port}: {exc}")
                self._stop.wait(self._retry_s)
                continue
            try:
                self._serve(link)
            except Exception as exc:  # noqa: BLE001 - a dead port must lead to a new attempt, not to a dead thread
                self._publish(Esp32State.LOST, detail=f"serial error: {exc}")
            finally:
                try:
                    link.close()
                except Exception:  # noqa: BLE001
                    logger.debug("closing the serial port failed", exc_info=True)
            self._stop.wait(self._retry_s)

    def _serve(self, link: SerialLike) -> None:
        self._alarms = []
        self._tester_seen = False
        self._drain(link, self._boot_wait_s)  # the board may be resetting: collect what it says
        info = None
        if not self._tester_seen:
            for _ in range(MISSED_PINGS_BEFORE_LOST):
                lines = self._command(link, "INFO")
                if lines is not None:
                    info = next((parse_info(line) for line in lines if parse_info(line)), None)
                    break
                if self._stop.is_set() or self._tester_seen:
                    break
        if info is None and (self._tester_seen or self._probe_tester(link)):
            self._serve_tester(link)
            return
        if info is None:
            if not self._stop.is_set():
                self._publish(Esp32State.UNREACHABLE, detail=f"nothing answered INFO (nor PING of the bench-test firmware) on {self._port}")
            return
        firmware, protocol = info
        problems = []
        if protocol != self._expected_protocol:
            problems.append(f"protocol {protocol}, expected {self._expected_protocol}")
        if firmware != self._expected_firmware:
            problems.append(f"firmware {firmware!r}, expected {self._expected_firmware!r}")
        state = Esp32State.MISMATCH if problems else Esp32State.CONNECTED
        self._publish(state, firmware, protocol, "; ".join(problems))
        missed = 0
        while not self._stop.is_set():
            before = tuple(self._alarms)
            if self._command(link, "PING") is None:
                missed += 1
                if missed >= MISSED_PINGS_BEFORE_LOST:
                    self._publish(Esp32State.LOST, detail="no answer to PING")
                    return
            else:
                missed = 0
            if tuple(self._alarms) != before:
                self._publish(state, firmware, protocol, "; ".join(problems))
            self._stop.wait(self._ping_interval_s)

    # ------------------------------------------------------------------ #
    # Bench-test firmware (thuphancung)
    # ------------------------------------------------------------------ #

    def _probe_tester(self, link: SerialLike) -> bool:
        """Send the bench-test ``PING``; True when ``PONG,...`` (or any other bench-test line) comes back in time."""
        if self._stop.is_set():
            return False
        link.write(b"PING\n")
        deadline = time.monotonic() + self._reply_timeout_s
        while time.monotonic() < deadline and not self._stop.is_set():
            self._note(self._read(link))
            if self._tester_seen:
                return True
        return False

    def _serve_tester(self, link: SerialLike) -> None:
        """Keep the port open for ``send()``, publish every ``STAT``; LOST when the board says nothing for a while."""
        silence_s = max(2.0, self._reply_timeout_s * MISSED_PINGS_BEFORE_LOST)
        self._servo.reset()
        with self._write_lock:
            self._tester_link = link
        lost = False
        try:
            self._publish(Esp32State.TESTER, TESTER_FIRMWARE, 0, "bench-test firmware (thuphancung): steppers driven by ST commands")
            last_line = last_ping = time.monotonic()
            while not self._stop.is_set():
                line = self._read(link)
                now = time.monotonic()
                if line:
                    last_line = now
                    stat = parse_stat(line)
                    if stat is not None:
                        stat = self._servo.on_stat(stat)
                        for text in self._servo.lines():
                            self._bus.publish(BoardLine(text))
                        self._bus.publish(stat)
                    elif line.startswith(("CL,", "OK,cl=")):
                        continue  # an older firmware: these lines come from AngleServo now
                    else:
                        if line.startswith("READY,") and now - self._last_scan < SCAN_READY_S:
                            self._bus.publish(BoardLine(line))  # the answer of SCAN, not a reset of the board
                            continue
                        self._servo.on_line(line)
                        if line.startswith(TESTER_SHOWN_PREFIXES):
                            logger.info("ESP32 (bench test): %s", line)
                            self._bus.publish(StepperMessage(line))
                        self._bus.publish(BoardLine(line))
                    continue
                if now - last_line > silence_s and now > self._hold_until:
                    lost = True
                    break
                if now < self._hold_until:
                    continue
                if now - last_ping > self._ping_interval_s and now - last_line > self._ping_interval_s:
                    self.send("PING")  # STAT may be switched off (STAT 0): PONG keeps the link alive then
                    last_ping = now
        finally:
            with self._write_lock:
                self._tester_link = None  # before LOST is published: whoever reacts to it sees send() refused already
        if lost:
            self._publish(Esp32State.LOST, TESTER_FIRMWARE, 0, "the bench-test firmware stopped sending STAT / PONG")

    # ------------------------------------------------------------------ #
    # Lines
    # ------------------------------------------------------------------ #

    def _note(self, line: str) -> bool:
        """Remember an ``!alarm:`` line (True when the line was one) and whether a bench-test line was seen."""
        if line.startswith(TESTER_PREFIXES):
            self._tester_seen = True
        if not line.startswith(ALARM_PREFIX):
            return False
        code = line[len(ALARM_PREFIX):].strip()
        if code and code not in self._alarms:
            self._alarms.append(code)
        return True

    def _read(self, link: SerialLike) -> str:
        return link.readline().decode("ascii", errors="replace").strip()

    def _drain(self, link: SerialLike, seconds: float) -> None:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline and not self._stop.is_set():
            self._note(self._read(link))
        link.reset_input_buffer()

    def _command(self, link: SerialLike, text: str) -> Optional[list[str]]:
        """Send one command; the data lines before its ``ok``, or ``None`` when no ``ok`` came in time (or ``error:`` did)."""
        link.write(f"{text}\n".encode("ascii"))
        data: list[str] = []
        deadline = time.monotonic() + self._reply_timeout_s
        while time.monotonic() < deadline and not self._stop.is_set():
            line = self._read(link)
            if not line or self._note(line):
                continue
            if self._tester_seen:
                return None  # the bench-test firmware: it never answers ok
            if line == "ok":
                return data
            if line.startswith("error:"):
                return None
            data.append(line)
        return None
