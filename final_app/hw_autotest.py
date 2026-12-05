"""Automatic test of every part of the board, one after the other (the "Kiểm tra tự động toàn bộ mạch" box of the hardware test tab).

It uses only the commands of the firmware in ``firmware/`` and reads the answers from the bus (``StepperStat`` for every ``STAT``
line, ``BoardLine`` for the others). No Qt: ``report(name, verdict, detail)`` and ``note(text, level)`` are called from the worker
thread; the tab turns them into Qt signals.

Items (the motion items only when asked for):

1. ESP32 and firmware: the bench-test firmware answers and streams ``STAT``;
2. the two I2C buses, one AS5600 on each: ``SCAN`` -> ``I2C,enc1=...,found1=...,enc2=...,found2=...``;
3. the two AS5600 encoders (#1 = upper, #2 = lower): an angle, the magnet seen, with its noise;
4. the two Z limit switches (NC: a broken wire reads as pressed, both pressed at once is a fault);
5. stepper 1 and stepper 2: ``N`` steps forward and back, the counter must move exactly ``N`` and come back; the encoders show
   whether the joint really turned;
6. the servo: ``SV <angle>`` must show in ``STAT`` as the pulse width, then back to the open angle;
7. the Z motor: up to the TOP switch, down to the BOTTOM switch, up again (``z_move``), with the travel times;
8. the stop: ``STOP`` while stepper 1 turns must bring its rate to 0 at once.
"""

from __future__ import annotations

import logging
import threading
import time
from typing import Callable, Optional

from desktop_app.core.event_bus import EventBus
from fivebar_app.arm_events import BoardLine, StepperStat
from final_app.hw_noise import angle_diff, parse_i2c

logger = logging.getLogger(__name__)

ENCODERS = (("Encoder trên (AS5600 #1)", "SDA = GPIO21, SCL = GPIO22"), ("Encoder dưới (AS5600 #2)", "SDA = GPIO16 (RX2), SCL = GPIO17 (TX2)"))

OK = "ok"
WARN = "warn"
FAIL = "fail"
SKIP = "skip"

Reporter = Callable[[str, str, str], None]
Noter = Callable[[str, str], None]
ZMove = Callable[[bool, Callable[[], bool]], Optional[str]]


class AutoTestAborted(Exception):
    pass


class HardwareAutoTest:
    def __init__(
        self,
        bus: EventBus,
        send: Callable[[str], bool],
        connected: Callable[[], bool],
        *,
        report: Reporter,
        note: Noter,
        z_move: Optional[ZMove] = None,
        top_index: int = 0,
        bottom_index: int = 1,
        open_deg: float = 90.0,
        steps: int = 400,
        speed_sps: int = 800,
        motion: bool = True,
        z_test: bool = True,
    ) -> None:
        self._send_raw = send
        self._connected = connected
        self._report = report
        self._note = note
        self._z_move = z_move
        self._top, self._bottom = top_index, bottom_index
        self._open_deg = open_deg
        self._steps = steps
        self._speed = speed_sps
        self._motion = motion
        self._z_test = z_test
        self._abort = threading.Event()
        self._cond = threading.Condition()
        self._stat: Optional[StepperStat] = None
        self._stat_count = 0
        self._lines: list[str] = []
        self._subs = [bus.subscribe(StepperStat, self._on_stat), bus.subscribe(BoardLine, self._on_line)]
        self._thread: Optional[threading.Thread] = None

    # ------------------------------------------------------------------ #

    def start(self, on_finished: Callable[[], None]) -> None:
        def run() -> None:
            try:
                self._run()
            except AutoTestAborted:
                self._send_raw("STOP")
                self._note("Đã dừng kiểm tra tự động.", "warn")
            except Exception as exc:  # noqa: BLE001
                logger.exception("automatic hardware test crashed")
                self._send_raw("STOP")
                self._note(f"Kiểm tra tự động bị lỗi: {exc}", "err")
            finally:
                for sub in self._subs:
                    sub.cancel()
                on_finished()

        self._thread = threading.Thread(target=run, name="hw-autotest", daemon=True)
        self._thread.start()

    def abort(self) -> None:
        self._abort.set()
        with self._cond:
            self._cond.notify_all()

    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    # ------------------------------------------------------------------ #

    def _on_stat(self, stat: StepperStat) -> None:
        with self._cond:
            self._stat = stat
            self._stat_count += 1
            self._cond.notify_all()

    def _on_line(self, line: BoardLine) -> None:
        with self._cond:
            self._lines.append(line.text)
            self._cond.notify_all()

    def _check(self) -> None:
        if self._abort.is_set():
            raise AutoTestAborted()

    def _send(self, line: str) -> None:
        self._check()
        if not self._send_raw(line):
            raise RuntimeError(f"không gửi được lệnh {line!r}: mất kết nối ESP32")

    def _sleep(self, seconds: float) -> None:
        if self._abort.wait(seconds):
            raise AutoTestAborted()

    def _next_stat(self, timeout_s: float = 1.0) -> Optional[StepperStat]:
        with self._cond:
            count = self._stat_count
            self._cond.wait_for(lambda: self._stat_count != count or self._abort.is_set(), timeout_s)
            self._check()
            return self._stat if self._stat_count != count else None

    def _stats(self, n: int) -> list[StepperStat]:
        found = []
        for _ in range(n):
            stat = self._next_stat(1.0)
            if stat is not None:
                found.append(stat)
        return found

    def _wait_line(self, prefix: str, timeout_s: float) -> Optional[str]:
        deadline = time.monotonic() + timeout_s
        with self._cond:
            while True:
                for index, text in enumerate(self._lines):
                    if text.startswith(prefix):
                        del self._lines[: index + 1]
                        return text
                left = deadline - time.monotonic()
                if left <= 0 or self._abort.is_set():
                    self._check()
                    return None
                self._cond.wait(left)

    def _wait_idle(self, motor_index: int, timeout_s: float) -> Optional[StepperStat]:
        """Wait until the motor moved and stopped again; the last STAT (None on a timeout)."""
        began = time.monotonic()
        moved = False
        last = None
        while time.monotonic() - began < timeout_s:
            stat = self._next_stat(0.5)
            if stat is None:
                continue
            last = stat
            if stat.rate[motor_index] > 0:
                moved = True
            elif (moved or time.monotonic() - began > 0.6) and stat.rate[motor_index] == 0:
                return stat
        return last

    # ------------------------------------------------------------------ #

    def _run(self) -> None:
        self._note("Bắt đầu kiểm tra tự động toàn bộ mạch.", "run")
        if not self._test_link():
            return
        self._test_i2c()
        self._test_encoders()
        self._test_switches()
        if self._motion:
            self._send("LIMSAFE 0")
            for motor in (1, 2):
                self._test_stepper(motor)
            self._test_servo()
            self._test_stop()
        else:
            for name in ("Động cơ bước 1", "Động cơ bước 2", "Servo kẹp", "Lệnh dừng STOP"):
                self._report(name, SKIP, "Không chọn kiểm tra chuyển động")
        if self._motion and self._z_test and self._z_move is not None:
            self._test_z()
        else:
            self._report("Động cơ Z + công tắc", SKIP, "Không chọn kiểm tra trục Z")
        self._send_raw("STOP")
        self._note("Kiểm tra tự động xong.", "ok")

    def _test_link(self) -> bool:
        name = "ESP32 + firmware"
        if not self._connected():
            self._report(name, FAIL, "Chưa kết nối ESP32 chạy firmware của thư mục firmware/ (xem huy hiệu ESP32 ở đầu cửa sổ)")
            return False
        stats = self._stats(3)
        if not stats:
            self._report(name, FAIL, "Không nhận được dòng STAT (firmware có đang bật STAT 1 không?)")
            return False
        self._report(name, OK, f"Firmware test trả lời, nhận {len(stats)} dòng STAT liên tiếp")
        return True

    def _test_i2c(self) -> None:
        name = "Bus I2C + AS5600"
        with self._cond:
            self._lines.clear()
        self._send("SCAN")
        line = self._wait_line("I2C,", 3.0)
        if line is None:
            self._report(name, FAIL, "Không có trả lời I2C sau lệnh SCAN")
            return
        parsed = parse_i2c(line)
        if parsed is None:
            self._report(name, FAIL, "Firmware cũ (dùng ADS1115): hãy nạp lại firmware trong thư mục firmware/")
            return
        for (answers, found), (label, wires) in zip(parsed, ENCODERS):
            if answers:
                self._report(f"I2C {label}", OK, f"AS5600 trả lời ở 0x36; thiết bị trên bus: {found}")
            elif found == "none":
                self._report(f"I2C {label}", FAIL, f"Không thấy thiết bị nào: kiểm tra 3V3/GND và dây {wires}")
            else:
                self._report(f"I2C {label}", FAIL, f"Có thiết bị {found} nhưng không có AS5600 (0x36)")

    def _test_encoders(self) -> None:
        stats = self._stats(10)
        for index, (name, wires) in enumerate(ENCODERS):
            values = [s.angles[index] for s in stats]
            if not values or -1.0 in values:
                self._report(name, FAIL, f"AS5600 không trả lời: kiểm tra 3V3/GND và dây {wires}")
            elif min(values) < 0:
                self._report(name, FAIL, "AS5600 trả lời nhưng không thấy nam châm: kiểm tra loại nam châm, khoảng cách 0,5–3 mm, đúng tâm")
            else:
                deltas = [angle_diff(value, values[0]) for value in values]
                self._report(name, OK, f"Góc ≈ {values[0]:.1f}°, dao động {max(deltas) - min(deltas):.2f}° trong {len(values)} mẫu")

    def _test_switches(self) -> None:
        stat = self._next_stat(1.0)
        name_top, name_bottom = "Công tắc Z TRÊN (chân 35)", "Công tắc Z DƯỚI (chân 34)"
        if stat is None:
            self._report(name_top, FAIL, "Không có STAT")
            self._report(name_bottom, FAIL, "Không có STAT")
            return
        top, bottom = stat.limit[self._top], stat.limit[self._bottom]
        if top and bottom:
            for name in (name_top, name_bottom):
                self._report(name, FAIL, "Cả hai công tắc cùng báo chạm: với công tắc NC nghĩa là đứt dây / chưa lắp")
            return
        self._report(name_top, OK, "Đang chạm (Z ở trên cùng)" if top else "Nhả")
        self._report(name_bottom, OK, "Đang chạm (Z ở dưới cùng)" if bottom else "Nhả")

    def _test_stepper(self, motor: int) -> None:
        name = f"Động cơ bước {motor}"
        index = motor - 1
        before = self._next_stat(1.0)
        if before is None:
            self._report(name, FAIL, "Không có STAT")
            return
        self._send(f"ST {motor} EN 1")
        self._send(f"ST {motor} ACC 3000")
        self._send(f"ST {motor} MOVE {self._steps} {self._speed}")
        timeout = self._steps / self._speed * 2 + 3 + 25  # 25 s: AngleServo may be sending correction steps
        forward = self._wait_idle(index, timeout)
        if forward is None:
            self._report(name, FAIL, "Không có STAT trong lúc chạy")
            return
        delta = forward.pos[index] - before.pos[index]
        enc_delta = [
            abs(angle_diff(forward.angles[k], before.angles[k])) for k in (0, 1) if forward.angles[k] >= 0 and before.angles[k] >= 0
        ]
        self._send(f"ST {motor} MOVE {-self._steps} {self._speed}")
        back = self._wait_idle(index, timeout)
        back_delta = (back.pos[index] - before.pos[index]) if back is not None else None
        if delta == 0:
            self._report(name, FAIL, "Bộ đếm xung không đổi: firmware không phát xung (LIMSAFE? ERR,limit?)")
            return
        turned = max(enc_delta, default=0.0)
        moved = turned > 1.0
        detail = (
            f"Đi +{self._steps} xung: bộ đếm đổi {delta:+d}; quay về: lệch {back_delta:+d} xung. "
            + (f"Encoder đổi {turned:.1f}° → khớp thật sự quay." if moved else "Encoder gần như không đổi: quan sát xem động cơ có quay không (TB6600, nguồn 24 V, dây A/B).")
        )
        verdict = OK if delta == self._steps and back_delta == 0 else WARN
        self._report(name, verdict if moved or verdict != OK else WARN, detail)

    def _test_servo(self) -> None:
        name = "Servo kẹp"
        angle = 45.0 if self._open_deg > 90 else 135.0
        expected = round(500 + 1900 * angle / 180.0)
        self._send(f"SV {angle:.1f}")
        self._sleep(0.8)
        stat = self._next_stat(1.0)
        got = stat.servo_us if stat is not None else 0
        self._send(f"SV {self._open_deg:.1f}")
        self._sleep(0.6)
        if stat is None:
            self._report(name, FAIL, "Không có STAT")
        elif abs(got - expected) <= 3:
            self._report(name, OK, f"Xung {got} µs cho góc {angle:g}° rồi về góc mở {self._open_deg:g}°: quan sát servo phải quay")
        else:
            self._report(name, FAIL, f"STAT báo {got} µs, mong đợi {expected} µs")

    def _test_stop(self) -> None:
        name = "Lệnh dừng STOP"
        self._send("ST 1 RUN 600")
        started = None
        for _ in range(6):
            stat = self._next_stat(0.5)
            if stat is not None and stat.rate[0] > 0:
                started = stat
                break
        self._send("STOP")
        if started is None:
            self._report(name, WARN, "Động cơ 1 không chạy được để thử dừng")
            return
        t0 = time.monotonic()
        while time.monotonic() - t0 < 1.0:
            stat = self._next_stat(0.3)
            if stat is not None and stat.rate[0] == 0:
                self._report(name, OK, f"Động cơ 1 dừng sau {(time.monotonic() - t0) * 1000:.0f} ms")
                return
        self._report(name, FAIL, "Động cơ 1 vẫn chạy sau STOP")

    def _test_z(self) -> None:
        name = "Động cơ Z + công tắc"
        assert self._z_move is not None
        stopped = self._abort.is_set
        times = []
        for down, label in ((False, "lên TRÊN"), (True, "xuống DƯỚI"), (False, "lên TRÊN")):
            t0 = time.monotonic()
            result = self._z_move(down, stopped)
            self._check()
            if result is not None:
                self._report(name, FAIL, f"Không đi {label} được: {result} (Z_TIMEOUT = không tới công tắc kịp; LIMIT_Z = cả 2 công tắc báo chạm)")
                return
            times.append(f"{label} {time.monotonic() - t0:.1f} s")
        self._report(name, OK, "Đi " + ", ".join(times) + ". Lấy thời gian hạ (ở tốc độ electrical.z_axis.speed_steps_s) làm electrical.z_axis.full_travel_ms")
