"""The rest position remembered as the angles of the two AS5600 encoders (pure logic: no Qt, no serial port).

The steppers are counted from 0 at power-on, so the program does not know where the arm is until a sync. The encoders are absolute
inside one turn: once their readings at the rest position are saved, the joint angles come straight from them:

    joint = joint at rest + direction * (encoder now - encoder at rest)

How the sensor is mounted is learned by itself: after a motor turned its joint ``LEARN_MIN_DEG`` or more, the encoder must have
turned as much, one way or the other. Saved is the direction of the encoder for "+" steps of the motor (``per_step``), so that it
stays right when ``electrical.tb6600.jointN_dir_high_counts_up`` is changed. Until it is known, the encoders can only say "the arm
is at rest". A growing joint angle is counter-clockwise seen from above (+Y toward the board), like in the five-bar formulas.
Encoder 1 is joint alpha, encoder 2 joint beta, one encoder turn per joint turn.

Saved in ``data/calibration/encoder_rest.json``.
"""

from __future__ import annotations

import json
import logging
import math
import os
import threading
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Optional, Sequence

from desktop_app.core.event_bus import EventBus
from desktop_app.utils.settings import REPO_ROOT
from fivebar_app.arm_events import StepperStat

logger = logging.getLogger(__name__)

DEFAULT_PATH = REPO_ROOT / "data" / "calibration" / "encoder_rest.json"
SAMPLES = 10  # STAT lines averaged into one reading (0.5 s)
FRESH_S = 1.0  # a reading older than this is not used
STILL_DEG = 1.0  # the samples of one reading spread more than this: the arm moves
TURN_SAMPLES = 6  # STAT lines (0.3 s) looked at to say which way an encoder turns
TURN_MIN_DEG = 0.4  # less than this in that time: it stands still (noise)
REST_TOLERANCE_DEG = 1.0  # this close to the saved angles = at rest (the direction does not matter)
LEARN_MIN_DEG = 8.0
LEARN_MAX_DEG = 90.0
LEARN_TOLERANCE_DEG = 2.0
LIMIT_MARGIN_DEG = 15.0  # an angle this far outside the joint limits is a wrong reading

# Error codes (``manual.msg.*`` string ids)
CODE_NO_READING = "enc_no_reading"
CODE_NOT_SAVED = "enc_not_saved"
CODE_DIRECTION = "enc_direction"
CODE_OUTSIDE = "enc_outside"

Pair = tuple[float, float]
Limits = Optional[tuple[float, float, float, float]]


class EncoderRestError(RuntimeError):
    def __init__(self, code: str) -> None:
        super().__init__(code)
        self.code = code


@dataclass(frozen=True)
class RestRecord:
    encoder: Pair  # encoder angles at rest, degrees
    joints: Pair  # (alpha, beta) at rest, degrees
    per_step: tuple[int, int] = (0, 0)  # the encoder for "+" motor steps: +1 grows, -1 shrinks, 0 = not known yet


def angle_diff(a: float, b: float) -> float:
    """``a - b`` the short way round (-180..180)."""
    return (a - b + 180.0) % 360.0 - 180.0


def circular_mean(values: Sequence[float]) -> float:
    first = values[0]
    return (first + sum(angle_diff(v, first) for v in values) / len(values)) % 360.0


def load_record(path: Path) -> Optional[RestRecord]:
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        encoder = tuple(float(v) for v in data["encoder_deg"])
        joints = tuple(float(v) for v in data["joint_deg"])
        # "direction": the name used before, learned while "+" steps meant a growing joint angle (the same numbers)
        per_step = tuple(int(v) for v in (data["encoder_per_plus_step"] if "encoder_per_plus_step" in data else data["direction"]))
    except FileNotFoundError:
        return None
    except (OSError, ValueError, KeyError, TypeError) as exc:
        logger.warning("%s cannot be used: %s", path, exc)
        return None
    if not (len(encoder) == len(joints) == len(per_step) == 2 and all(math.isfinite(v) for v in (*encoder, *joints))
            and all(d in (-1, 0, 1) for d in per_step)):
        logger.warning("%s cannot be used: bad values", path)
        return None
    return RestRecord(encoder, joints, per_step)  # type: ignore[arg-type]


def save_record(path: Path, record: RestRecord) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    data = {"encoder_deg": list(record.encoder), "joint_deg": list(record.joints), "encoder_per_plus_step": list(record.per_step)}
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    os.replace(temp, path)


class EncoderRest:
    def __init__(
        self,
        bus: EventBus,
        degrees_for: Callable[[int, int], float],
        path: Path = DEFAULT_PATH,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        """``degrees_for(motor, steps)``: how far that many steps turn the joint (``StepperDrive.degrees_for``)."""
        self._degrees_for = degrees_for
        self._path = path
        self._clock = clock
        self._lock = threading.RLock()
        self._samples: deque[tuple[float, StepperStat]] = deque(maxlen=SAMPLES)
        self._base: list[Optional[tuple[float, int]]] = [None, None]  # (encoder, step counter) the direction is learned from
        self._record = load_record(path)
        self._subscription = bus.subscribe(StepperStat, self._on_stat)

    @property
    def record(self) -> Optional[RestRecord]:
        with self._lock:
            return self._record

    def close(self) -> None:
        self._subscription.cancel()

    # ------------------------------------------------------------------ #
    # Readings
    # ------------------------------------------------------------------ #

    def reading(self) -> Optional[Pair]:
        """Both encoder angles, averaged; None while the arm moves, or when a sensor does not answer or sees no magnet."""
        with self._lock:
            samples = list(self._samples)
        if len(samples) < SAMPLES or self._clock() - samples[0][0] > FRESH_S:
            return None
        stats = [stat for _, stat in samples]
        if any(stat.rate != (0, 0) or min(stat.angles) < 0.0 or stat.pos != stats[0].pos for stat in stats):
            return None
        result = []
        for k in (0, 1):
            values = [stat.angles[k] for stat in stats]
            diffs = [angle_diff(v, values[0]) for v in values]
            if max(diffs) - min(diffs) > STILL_DEG:
                return None
            result.append(circular_mean(values))
        return result[0], result[1]

    def direction(self, k: int) -> int:
        """+1: the encoder of joint ``k`` (0, 1) grows when the joint turns counter-clockwise; -1: clockwise; 0: not known yet."""
        record = self.record
        return record.per_step[k] * self._step_sign(k) if record is not None else 0

    def turning(self, k: int) -> Optional[int]:
        """Which way the encoder of joint ``k`` turns now: +1 grows, -1 shrinks, 0 stands still; None: it cannot be read.

        ``turning(k) * direction(k)`` is the way the joint turns: +1 counter-clockwise, -1 clockwise."""
        with self._lock:
            samples = list(self._samples)[-TURN_SAMPLES:]
        if len(samples) < 2 or self._clock() - samples[-1][0] > FRESH_S:
            return None
        values = [stat.angles[k] for _, stat in samples]
        if min(values) < 0.0:
            return None
        moved = sum(angle_diff(b, a) for a, b in zip(values, values[1:]))
        return 0 if abs(moved) < TURN_MIN_DEG else (1 if moved > 0 else -1)

    def _on_stat(self, stat: StepperStat) -> None:
        with self._lock:
            self._samples.append((self._clock(), stat))
            reading = self.reading()
            if reading is not None:
                self._learn(reading, stat.pos)

    def _learn(self, reading: Pair, pos: tuple[int, int]) -> None:
        """Compare what each motor turned with what its encoder turned (called with the lock held, the arm stands still)."""
        for k in (0, 1):
            base = self._base[k]
            if base is None:
                self._base[k] = (reading[k], pos[k])
                continue
            joint = self._degrees_for(k + 1, pos[k] - base[1])
            turned = angle_diff(reading[k], base[0])
            if abs(joint) < LEARN_MIN_DEG:
                if abs(abs(turned) - abs(joint)) > LEARN_TOLERANCE_DEG:
                    self._base[k] = (reading[k], pos[k])  # turned by hand
                continue
            self._base[k] = (reading[k], pos[k])
            if abs(joint) > LEARN_MAX_DEG:
                continue
            for direction in (1, -1):
                if abs(turned - direction * joint) <= LEARN_TOLERANCE_DEG:
                    self._set_per_step(k, direction * self._step_sign(k))
                    break
            else:
                logger.warning("encoder %d turned %.1f deg while its motor turned the joint %.1f deg", k + 1, turned, joint)

    def _step_sign(self, k: int) -> int:
        return 1 if self._degrees_for(k + 1, 1) > 0 else -1

    def _set_per_step(self, k: int, per_step: int) -> None:
        record = self._record
        if record is None or record.per_step[k] == per_step:
            return
        pair = (per_step, record.per_step[1]) if k == 0 else (record.per_step[0], per_step)
        self._store(RestRecord(record.encoder, record.joints, pair))
        logger.info("encoder %d: %+d for the + steps of its motor (learned)", k + 1, per_step)

    def _store(self, record: RestRecord) -> None:
        self._record = record
        try:
            save_record(self._path, record)
        except OSError:
            logger.exception("%s not written", self._path)

    # ------------------------------------------------------------------ #
    # Use
    # ------------------------------------------------------------------ #

    def save_rest(self, alpha_deg: float, beta_deg: float) -> Pair:
        """The arm stands at rest, at (alpha, beta): remember the encoder angles. Returns them."""
        reading = self.reading()
        if reading is None:
            raise EncoderRestError(CODE_NO_READING)
        with self._lock:
            per_step = self._record.per_step if self._record is not None else (0, 0)
            record = RestRecord(reading, (float(alpha_deg), float(beta_deg)), per_step)
            save_record(self._path, record)  # an OSError reaches the caller: nothing was saved
            self._record = record
        logger.info("rest position: encoders %.2f, %.2f deg = alpha %.2f, beta %.2f", *reading, alpha_deg, beta_deg)
        return reading

    def joints(self, limits: Limits = None) -> Pair:
        """(alpha, beta) of the arm now, from the encoders. Raises ``EncoderRestError``."""
        record = self.record
        if record is None:
            raise EncoderRestError(CODE_NOT_SAVED)
        reading = self.reading()
        if reading is None:
            raise EncoderRestError(CODE_NO_READING)
        result = []
        for k in (0, 1):
            moved = angle_diff(reading[k], record.encoder[k])
            direction = self.direction(k)
            if direction == 0 and abs(moved) > REST_TOLERANCE_DEG:
                raise EncoderRestError(CODE_DIRECTION)
            angle = record.joints[k] + direction * moved
            if limits is not None:
                low, high = limits[2 * k], limits[2 * k + 1]
                middle = (low + high) / 2.0
                angle = middle + angle_diff(angle, middle)  # the turn the joint can be in
                if not low - LIMIT_MARGIN_DEG <= angle <= high + LIMIT_MARGIN_DEG:
                    raise EncoderRestError(CODE_OUTSIDE)
            result.append(angle)
        return result[0], result[1]
