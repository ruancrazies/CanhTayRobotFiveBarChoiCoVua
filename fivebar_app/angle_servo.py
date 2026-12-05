"""All the mathematics between the program and the ESP32: the board only sends pulses and reports counters and raw encoder angles.

``AngleServo`` sits inside ``Esp32Monitor``, between ``send()`` and the port, and between the port and the published ``STAT``:

* ``SV <angle>`` becomes ``SV US <pulse width>`` (the board knows no servo angles);
* after every ``ST n MOVE`` it waits until the arm stands still, compares the encoder (corrected with the table of
  ``tools.hieu_chinh_encoder``, ``data/calibration/encoder_table.json``) with the step counter, computes the missing pulses, has the
  board send them (``ST n CORR steps speed accel``: pulses that do not change the counter, so the counter stays the commanded
  angle) and measures again. At the angle: done. Not possible: stop, ``ST n POS`` sets the counter to the measured angle.

Meanwhile the published rate of that motor is at least 1, so the rest of the program sees a motor that is not finished yet. The
result is one line, published before the first ``STAT`` with rate 0:

    CL,n,ok,err,tries,steps | CL,n,fail,why,err,tries,steps | CL,n,skip,why

Local commands, never sent to the board: ``CL 0`` / ``CL 1`` (off / on), ``CL REF`` (the arm may have been turned by hand: take a new
reference), ``CL ?``; answered by ``OK,cl=1,cal1=0,cal2=0,fw=1``. No Qt, no serial port here.
"""

from __future__ import annotations

import json
import logging
import math
import os
import threading
import time
from collections import deque
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Callable, Optional

from desktop_app.utils.settings import REPO_ROOT
from fivebar_app.arm_events import StepperStat

logger = logging.getLogger(__name__)

TABLE_PATH = REPO_ROOT / "data" / "calibration" / "encoder_table.json"
CAL_N = 64  # points of the encoder table
CAL_MAX = 4500  # 1/100 degree

TOL_DEG = 1.0  # this close = at the angle
SLIP_DEG = 5.0  # from here on the motor has slipped: whole groups of 4 full steps
SETTLE_S = 0.35  # the arm stops shaking
SAMPLES = 3  # STAT lines averaged into one measurement
SPREAD_DEG = 0.6  # the samples differ more than this: still shaking
SPREAD_WAIT_S = 2.0
MAX_TRIES = 6
MAX_S = 20.0
MAX_TRIM_DEG = 4.5  # all the small corrections of one move together, so the motor is not pushed over its holding point
CORR_SPS = 100  # slow: the most torque
CORR_ACC = 300
HAND_DEG = 3.6  # off by more than this while it stood still = turned by hand: take a new reference
START_S = 0.4  # a command just sent may not show in the first STAT lines
POS_WAIT_S = 0.6
JUMP_DEG = 150.0  # more than this between two STAT lines: the encoder turns cannot be counted any more
PING_S = 2.0
LOST_S = 1.0  # an encoder that cannot be read for a shorter time than this is not lost (one bad I2C reading)

SV_MIN_US, SV_MAX_US = 500, 2400  # SG90: 0 and 180 degrees

IDLE, MOVE, SETTLE, CORR, REPOS = "idle", "move", "settle", "corr", "repos"


def wrap180(deg: float) -> float:
    return deg - 360.0 * math.floor((deg + 180.0) / 360.0)


def servo_us(angle_deg: float) -> int:
    angle = min(max(angle_deg, 0.0), 180.0)
    return round(SV_MIN_US + (SV_MAX_US - SV_MIN_US) * angle / 180.0)


@dataclass(frozen=True)
class EncoderTable:
    """true angle = read angle + table / 100 (between two points: a straight line); ``sign``: the encoder for "+" steps."""

    sign: int
    table: tuple[int, ...]

    def __post_init__(self) -> None:
        if self.sign not in (1, -1) or len(self.table) != CAL_N or any(abs(v) > CAL_MAX for v in self.table):
            raise ValueError("bad encoder table")

    def linear(self, deg: float) -> float:
        x = deg * CAL_N / 360.0
        k = math.floor(x)
        f = x - k
        return deg + (self.table[k % CAL_N] * (1 - f) + self.table[(k + 1) % CAL_N] * f) / 100.0


def load_tables(path: Path = TABLE_PATH) -> list[Optional[EncoderTable]]:
    """The tables of motor 1 and 2; None: not calibrated."""
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return [None, None]
    except (OSError, ValueError) as exc:
        logger.warning("%s cannot be used: %s", path, exc)
        return [None, None]
    tables: list[Optional[EncoderTable]] = []
    for key in ("1", "2"):
        try:
            tables.append(EncoderTable(int(data[key]["sign"]), tuple(int(v) for v in data[key]["table"])) if key in data else None)
        except (ValueError, KeyError, TypeError) as exc:
            logger.warning("%s: table of motor %s cannot be used: %s", path, key, exc)
            tables.append(None)
    return tables


def save_table(motor: int, table: EncoderTable, path: Path = TABLE_PATH) -> None:
    tables = load_tables(path)
    tables[motor - 1] = table
    data = {str(k + 1): {"sign": t.sign, "table": list(t.table)} for k, t in enumerate(tables) if t is not None}
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(data, indent=1) + "\n", encoding="utf-8")
    os.replace(temp, path)


class _Motor:
    def __init__(self) -> None:
        self.state = IDLE
        self.pos = 0
        self.rate = 0
        self.limit_refused = False
        # encoder, turns counted on
        self.lin: Optional[float] = None  # the last good reading; None: lost
        self.good = False  # read in the last STAT
        self.good_pos = 0
        self.good_at = 0.0
        self.turn = 0.0
        self.gen = 0
        # reference: at counter ref[0] the encoder stood at ref[1] (valid while gen == ref[2])
        self.ref: Optional[tuple[int, float, int]] = None
        # the move / correction under way
        self.has_ref = False
        self.expected: Optional[int] = None  # the counter at the end of the move; None: not known
        self.length = 0
        self.sent_at = 0.0
        self.seen = False  # a rate > 0 was seen since the command
        self.still = 0  # STAT lines in a row with rate 0 and the same counter
        self.settle_at = 0.0
        self.samples: deque[float] = deque(maxlen=SAMPLES)
        self.check_started = 0.0
        self.err = 0.0
        self.tries = self.no_gain = self.trim = self.sent = 0
        # REPOS
        self.new_pos: Optional[int] = None
        self.line = ""


class AngleServo:
    def __init__(
        self,
        write: Callable[[str], bool],
        *,
        steps_per_rev: int = 3200,
        table_path: Path = TABLE_PATH,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        """``write(line)``: send one line to the board, False when it did not go out."""
        self._write = write
        self._path = table_path
        self._clock = clock
        self._deg = 360.0 / steps_per_rev
        self._cycle = max(1, round(steps_per_rev / 50))  # a slipping motor slips by 4 full steps = 1/50 turn
        self._lock = threading.RLock()  # a STOP and a correction must not cross: STOP wins
        self._on = True
        self._lines: list[str] = []
        self.reset()

    def reset(self) -> None:
        """A new connection, or the board rebooted."""
        with self._lock:
            self._m = [_Motor(), _Motor()]
            self._tables = load_tables(self._path)
            self._able: Optional[bool] = None  # the firmware has CORR and POS; None: it has not said yet
            self._pinged = -1e9

    # ------------------------------------------------------------------ #
    # Commands of the program
    # ------------------------------------------------------------------ #

    def command(self, line: str) -> bool:
        """One command line of the program: handled here, translated, or sent on as it is."""
        t = line.split()
        with self._lock:
            if len(t) >= 2 and t[0] == "CL":
                return self._local(t[1])
            if len(t) == 2 and t[0] == "SV":
                try:
                    return self._write(f"SV US {servo_us(float(t[1]))}")
                except ValueError:
                    return self._write(line)  # SV OFF, SV SEQ, SV BB
            if t == ["STOP"]:
                for m in self._m:
                    self._cancel(m)
                return self._write(line)
            if len(t) >= 3 and t[0] == "ST" and t[1] in ("1", "2"):
                return self._stepper(self._m[int(t[1]) - 1], int(t[1]), t, line)
            return self._write(line)

    def _local(self, word: str) -> bool:
        if word in ("0", "1"):
            self._on = word == "1"
        elif word == "REF":
            for m in self._m:
                m.ref = None
        if self._able is not None:
            cal = [int(table is not None) for table in self._tables]
            self._lines.append(f"OK,cl={int(self._on)},cal1={cal[0]},cal2={cal[1]},fw={int(self._able)}")
        return True

    def _stepper(self, m: _Motor, n: int, t: list[str], line: str) -> bool:
        what = t[2]
        if what == "MOVE" and len(t) >= 5:
            try:
                steps = int(t[3])
            except ValueError:
                return self._write(line)
            return self._move(m, n, steps, line) if steps else True
        if what in ("STOP", "HALT"):
            correcting = m.state in (SETTLE, CORR)
            self._cancel(m)
            return self._write(f"ST {n} HALT" if correcting else line)
        if what == "RUN":
            if m.state in (SETTLE, CORR, REPOS):
                m.ref = None
            m.state = IDLE
        elif what in ("EN", "ZERO", "HOME"):
            m.state = IDLE
            m.ref = None
        return self._write(line)

    def _cancel(self, m: _Motor) -> None:
        """Stopped by the user. In the middle of a correction the counter is the wanted angle, not the real one: set it later."""
        if m.state in (SETTLE, CORR):
            m.state, m.new_pos, m.line, m.settle_at = REPOS, None, "", self._clock()
            m.samples.clear()
        elif m.state == MOVE:
            m.state = IDLE

    def _move(self, m: _Motor, n: int, steps: int, line: str) -> bool:
        k = n - 1
        moving = m.rate > 0
        keep = self._ref_good(k) and (moving or m.state != IDLE or abs(self._measured(k) - m.pos) * self._deg <= HAND_DEG)
        if not keep:
            m.ref = (m.pos, m.turn, m.gen) if self._ready(k) and not moving and m.state == IDLE else None
        m.has_ref = m.ref is not None
        m.expected = m.pos + steps if m.state == IDLE and not moving else None
        m.length = abs(steps)
        m.err, m.tries, m.no_gain, m.trim, m.sent = 0.0, 0, 0, 0, 0
        self._start(m, MOVE)
        if not self._write(line):
            m.state = IDLE
            return False
        return True

    def _start(self, m: _Motor, state: str) -> None:
        m.state, m.seen, m.still, m.sent_at, m.limit_refused = state, False, 0, self._clock(), False

    # ------------------------------------------------------------------ #
    # Lines of the board
    # ------------------------------------------------------------------ #

    def on_line(self, text: str) -> None:
        """Any line that is not a ``STAT``."""
        with self._lock:
            if text.startswith("READY,"):
                self.reset()
            if text.startswith(("READY,", "PONG,")):
                self._able = ",pc=1" in text
            elif text.startswith("ERR,limit"):
                for m in self._m:
                    if m.state == CORR and not m.seen:
                        m.limit_refused = True

    def lines(self) -> list[str]:
        """The lines to publish now."""
        with self._lock:
            lines, self._lines = self._lines, []
            return lines

    def on_stat(self, stat: StepperStat) -> StepperStat:
        """Follow the motors, correct them; the ``STAT`` to publish (after ``lines()``)."""
        with self._lock:
            now = self._clock()
            if self._able is None and now - self._pinged > PING_S:
                self._pinged = now
                self._write("PING")
            rates = list(stat.rate)
            for k in (0, 1):
                m = self._m[k]
                self._track(k, stat, now)
                m.still = m.still + 1 if stat.rate[k] == 0 and stat.pos[k] == m.pos else 0
                m.pos, m.rate = stat.pos[k], stat.rate[k]
                if m.rate > 0:
                    m.seen = True
                if m.state != IDLE:
                    self._step(k, now)
                if m.state != IDLE and rates[k] == 0:
                    rates[k] = 1
            return replace(stat, rate=(rates[0], rates[1]))

    def _track(self, k: int, stat: StepperStat, now: float) -> None:
        m = self._m[k]
        deg = stat.angles[k]
        m.good = deg >= 0
        if not m.good:
            if now - m.good_at > LOST_S:
                m.lin = None
            return
        table = self._tables[k]
        lin = table.linear(deg) if table is not None else deg
        if m.lin is None or now - m.good_at > LOST_S or abs(stat.pos[k] - m.good_pos) * self._deg > JUMP_DEG:
            m.gen += 1
            m.turn = lin
        else:
            m.turn += wrap180(lin - m.lin)
        m.lin, m.good_pos, m.good_at = lin, stat.pos[k], now

    def _ready(self, k: int) -> bool:
        return bool(self._on and self._able and self._tables[k] is not None and self._m[k].lin is not None)

    def _ref_good(self, k: int) -> bool:
        m = self._m[k]
        return m.ref is not None and m.ref[2] == m.gen and self._ready(k)

    def _measured(self, k: int, turn: Optional[float] = None) -> float:
        """Where the motor really is, in steps of the counter (needs ``_ref_good``)."""
        m, table = self._m[k], self._tables[k]
        assert m.ref is not None and table is not None
        return m.ref[0] + table.sign * ((m.turn if turn is None else turn) - m.ref[1]) / self._deg

    # ------------------------------------------------------------------ #
    # The check after a move
    # ------------------------------------------------------------------ #

    def _step(self, k: int, now: float) -> None:
        m = self._m[k]
        if m.state == REPOS:
            self._repos(k, now)
        elif m.state == SETTLE:
            self._settle(k, now)
        elif m.state == CORR and m.limit_refused:
            self._fail(k, "limit")
        elif m.still >= 2 and (m.seen or now - m.sent_at > START_S):
            if m.state == MOVE:
                if m.expected is not None and m.pos != m.expected:  # refused, or stopped early by a limit switch
                    m.state = IDLE
                    return
                if not m.has_ref:
                    why = self._skip_why(k)
                    if why:
                        self._lines.append(f"CL,{k + 1},skip,{why}")
                    m.state = IDLE
                    return
                m.check_started = now
            m.state, m.settle_at = SETTLE, now
            m.samples.clear()

    def _skip_why(self, k: int) -> str:
        if not self._on:
            return ""  # switched off on purpose
        if not self._able:
            return "fw"
        if self._m[k].lin is None:
            return "enc"
        return "nocal" if self._tables[k] is None else "ref"

    def _average(self, k: int, now: float) -> Optional[float]:
        """The encoder once the arm stands still; None: wait."""
        m = self._m[k]
        if now - m.settle_at < SETTLE_S or not m.good:
            return None
        m.samples.append(m.turn)
        if len(m.samples) < SAMPLES:
            return None
        if max(m.samples) - min(m.samples) > SPREAD_DEG and now - m.settle_at < SPREAD_WAIT_S:
            return None
        return sum(m.samples) / len(m.samples)

    def _settle(self, k: int, now: float) -> None:
        m = self._m[k]
        if not self._ref_good(k):
            m.ref, m.state = None, IDLE
            self._lines.append(f"CL,{k + 1},fail,enc,0.0,{m.tries},{m.sent}")
            return
        turn = self._average(k, now)
        if turn is None:
            return
        measured = self._measured(k, turn)
        miss = m.pos - measured  # steps still missing, signed
        err = miss * self._deg
        size = abs(err)
        if size <= TOL_DEG:
            self._lines.append(f"CL,{k + 1},ok,{err:.1f},{m.tries},{m.sent}")
            m.state = IDLE
            return
        m.no_gain = m.no_gain + 1 if m.tries and size > m.err - 0.5 else 0
        trim = size < SLIP_DEG
        steps = round(miss) if trim else round(miss / self._cycle) * self._cycle
        why = ""
        if size > m.length * self._deg + 20.0:
            why = "range"  # the reading makes no sense: do not follow it
        elif m.tries and size > m.err + 15.0:
            why = "worse"
        elif m.no_gain >= 2:
            why = "stuck"
        elif m.tries >= MAX_TRIES:
            why = "tries"
        elif now - m.check_started > MAX_S:
            why = "time"
        elif trim and abs(m.trim + steps) * self._deg > MAX_TRIM_DEG:
            why = "trim"
        if why:
            self._fail(k, why, measured)
            return
        if trim:
            m.trim += steps
        m.err = size
        m.tries += 1
        m.sent += steps
        self._start(m, CORR)
        if not self._write(f"ST {k + 1} CORR {steps} {CORR_SPS} {CORR_ACC}"):
            m.state = IDLE  # the link is gone

    def _fail(self, k: int, why: str, measured: Optional[float] = None) -> None:
        """Give up: the counter gets the measured angle, then the failure is told."""
        m = self._m[k]
        if not self._ref_good(k):
            m.ref, m.state = None, IDLE
            self._lines.append(f"CL,{k + 1},fail,enc,0.0,{m.tries},{m.sent}")
            return
        if measured is None:
            measured = self._measured(k)
        m.line = f"CL,{k + 1},fail,{why},{(m.pos - measured) * self._deg:.1f},{m.tries},{m.sent}"
        self._set_pos(k, round(measured))

    def _set_pos(self, k: int, pos: int) -> None:
        m = self._m[k]
        m.state, m.new_pos, m.sent_at = REPOS, pos, self._clock()
        self._write(f"ST {k + 1} POS {pos}")

    def _repos(self, k: int, now: float) -> None:
        m = self._m[k]
        if m.new_pos is None:  # stopped by the user: measure first
            if not self._ref_good(k):
                m.ref, m.state = None, IDLE
                return
            turn = self._average(k, now)
            if turn is not None:
                self._set_pos(k, round(self._measured(k, turn)))
            return
        if m.pos == m.new_pos or now - m.sent_at > POS_WAIT_S:
            if m.pos != m.new_pos:
                logger.warning("motor %d: the counter was not set to %d", k + 1, m.new_pos)
            if m.line:
                self._lines.append(m.line)
            m.state = IDLE
