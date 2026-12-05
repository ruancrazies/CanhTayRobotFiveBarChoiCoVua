"""What the encoder check (``fivebar_app.angle_servo``, on the PC) said about the last move of each motor (pure logic: no Qt, no serial port).

After every ``ST n MOVE`` it compares the encoder with the commanded angle, sends the missing steps and reports one line:

    CL,n,ok,err,tries,steps         at the angle (tries = 0: no correction was needed)
    CL,n,fail,why,err,tries,steps   could not be brought to the angle
    CL,n,skip,why                   not checked

The line always comes before the first ``STAT`` with rate 0. ``CL ?`` is answered by ``OK,cl=1,cal1=0,cal2=0,fw=1``.
This class only watches: it never makes a motor move.
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from typing import Optional

from fivebar_app.arm_events import StepperStat
from fivebar_app.encoder_rest import angle_diff

GOOD, BAD, UNKNOWN, RUNNING, WAIT = "ok", "err", "warn", "run", "info"  # levels, the names of LEVEL_COLORS

FAIL_WHY = {
    "enc": "encoder mất tín hiệu", "stuck": "bù mà không tiến được (kẹt hoặc quá tải)", "range": "góc encoder vô lý",
    "worse": "càng bù càng lệch", "tries": "đã thử đủ số lần", "time": "bù quá lâu", "trim": "tải nặng, bù thêm sẽ bị trượt",
    "limit": "chạm công tắc hành trình",
}
SKIP_WHY = {
    "enc": "encoder không trả lời hoặc không thấy nam châm", "nocal": "encoder chưa hiệu chỉnh",
    "fw": "ESP32 chạy firmware cũ, hãy nạp lại", "ref": "chưa có góc mốc, hãy chạy lại khi động cơ đang đứng yên",
}
_STATE = re.compile(r"^OK,cl=(\d),cal1=(\d),cal2=(\d),fw=(\d)$")


@dataclass(frozen=True)
class View:
    """One motor, as shown: a level and the texts."""

    level: str
    headline: str
    detail: str = ""


class AngleWatch:
    def __init__(self, degrees_per_step: float) -> None:
        self._deg = degrees_per_step
        self.reset()

    def reset(self) -> None:
        """The link was lost or the board rebooted: nothing is known any more."""
        self.correction_on: Optional[bool] = None  # None: CL ? was not answered yet
        self.firmware_ok = True
        self.calibrated: list[Optional[bool]] = [None, None]
        self._last: Optional[StepperStat] = None
        self._busy = [False, False]
        self._base_pos = [0, 0]
        self._turned: list[Optional[float]] = [0.0, 0.0]  # encoder since the move began; None: it was lost on the way
        self._line: list[Optional[str]] = [None, None]
        self._result: list[Optional[View]] = [None, None]

    @property
    def known(self) -> bool:
        return self.correction_on is not None

    def on_line(self, text: str) -> None:
        state = _STATE.match(text)
        if state:
            self.correction_on = state[1] == "1"
            self.firmware_ok = state[4] == "1"
            self.calibrated = [state[2] == "1", state[3] == "1"]
            return
        p = text.split(",")
        if len(p) >= 3 and p[0] == "CL" and p[1] in ("1", "2"):
            self._line[int(p[1]) - 1] = text

    def on_stat(self, stat: StepperStat) -> list[tuple[int, View]]:
        """Follow the motors. Returns (motor 1 / 2, result) of each move that ended with this STAT."""
        done: list[tuple[int, View]] = []
        last = self._last
        for k in (0, 1):
            if last is None:
                self._begin(k, stat)
            else:
                self._add_turn(k, last, stat)
            if stat.rate[k] > 0:
                self._busy[k] = True
                continue
            if self._busy[k] or self._line[k] is not None:
                view = self._finish(k, stat)
                self._result[k] = view
                done.append((k + 1, view))
                self._busy[k] = False
                self._line[k] = None
            self._begin(k, stat)
        self._last = stat
        return done

    def view(self, k: int) -> View:
        """What to show for motor ``k`` (0, 1) now."""
        stat = self._last
        if stat is None:
            return View(WAIT, "Chưa có số liệu từ ESP32")
        if self._busy[k]:
            if stat.rate[k] == 1:  # AngleServo says 1 while it waits, measures, or is about to send correction steps
                return View(RUNNING, "Đang kiểm tra góc / bù góc…")
            return View(RUNNING, "Đang chạy…")
        if stat.angles[k] < 0:
            why = "không thấy nam châm" if stat.angles[k] < -1.5 else "không trả lời"
            return View(BAD, f"CHƯA bù được: encoder {why}", self._detail(k))
        if not self.known:
            return View(UNKNOWN, "Chưa rõ: đang hỏi ESP32", self._detail(k))
        if not self.firmware_ok:
            return View(BAD, "CHƯA bù được: ESP32 chạy firmware cũ, hãy nạp lại", self._detail(k))
        if not self.correction_on:
            return View(UNKNOWN, "Bù góc đang TẮT (CL 0)", self._detail(k))
        if not self.calibrated[k]:
            return View(BAD, "CHƯA bù được: encoder chưa hiệu chỉnh", self._detail(k))
        result = self._result[k]
        return result if result is not None else View(WAIT, "Sẵn sàng bù góc: hãy cho động cơ chạy để xem")

    # ------------------------------------------------------------------ #

    def _detail(self, k: int) -> str:
        result = self._result[k]
        return result.detail if result is not None else ""

    def _begin(self, k: int, stat: StepperStat) -> None:
        self._base_pos[k] = stat.pos[k]
        self._turned[k] = 0.0

    def _add_turn(self, k: int, last: StepperStat, stat: StepperStat) -> None:
        turned = self._turned[k]
        if last.angles[k] < 0 or stat.angles[k] < 0:
            self._turned[k] = None
        elif turned is not None:
            self._turned[k] = turned + angle_diff(stat.angles[k], last.angles[k])

    def _turns(self, k: int, stat: StepperStat) -> str:
        want = abs(stat.pos[k] - self._base_pos[k]) * self._deg
        turned = self._turned[k]
        return f"lệnh quay {want:.1f}°, encoder đọc " + ("—" if turned is None else f"{abs(turned):.1f}°")

    def _finish(self, k: int, stat: StepperStat) -> View:
        line = self._line[k]
        p = line.split(",") if line is not None else []
        if len(p) == 6 and p[2] == "ok":
            if p[4] == "0":
                return View(GOOD, f"ĐÚNG GÓC, không cần bù (lệch {p[3]}°)", self._turns(k, stat))
            return View(GOOD, f"BÙ ĐƯỢC: đã bù {p[5]} xung ({p[4]} lần), còn lệch {p[3]}°", self._turns(k, stat))
        if len(p) == 7 and p[2] == "fail":
            left = "" if p[3] == "enc" else f", còn lệch {p[4]}°"
            # no angles: after a failure AngleServo sets the step counter to the measured angle
            return View(BAD, f"KHÔNG bù được: {FAIL_WHY.get(p[3], p[3])}{left}")
        if len(p) >= 3 and p[2] == "skip":
            why = SKIP_WHY.get(p[3] if len(p) > 3 else "", "không rõ lý do")
            return View(UNKNOWN, f"CHƯA kiểm tra được góc: {why}", self._turns(k, stat))
        return View(UNKNOWN, "Lần chạy này không được kiểm tra (chạy liên tục, về Home hoặc bị dừng)")
