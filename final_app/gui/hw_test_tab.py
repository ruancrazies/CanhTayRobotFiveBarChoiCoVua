"""The "Kiểm tra phần cứng" tab: every part of the board, one by one, like thuphancung/hw_tester_gui.py, plus an automatic test.

* 2 steppers (TB6600 + Nema17): turn - / +, N steps, one turn, Home - / + to the switch, Zero, HALT, driver on / off, speed,
  steps, acceleration, pulses per turn, position and real rate from ``STAT``;
* Z stepper (Nema17 + A4988, firmware motor 3): speed slider (+ = raise), lower / stop / raise, quick stop, home to the TOP switch,
  zero, driver on / off; the firmware stops Z by itself on the switch it runs into;
* SG90 servo: angle slider, 0 / 90 / 180, pulse off, sweep 0..180, raw pulse width, the test sequence, the bit-bang test, auto-off;
* the 2 limit switches (NC): state, press counter, "stop the stepper when pressed" (LIMSAFE);
* the 2 AS5600 encoders read over I2C, one bus each (#1 upper, #2 lower): gauge, angle, turns, zero, magnet state;
* I2C scan of the two buses, the encoder noise measurement (``CAP``) with spectrum, histogram and filter table;
* a status panel and a Vietnamese log of what happened, the raw serial lines, and the automatic test of the whole board.

Commands go through ``send`` (``Esp32Monitor.send``): only while the bench-test firmware is connected and the program is off (a
game would fight with them). STOP is always allowed.
"""

from __future__ import annotations

import csv
import html
import logging
import math
import time
from typing import Callable, Optional

from PySide6.QtCore import QPointF, QRectF, Qt, QTimer, Signal
from PySide6.QtGui import QColor, QPainter, QPen
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDialog,
    QFileDialog,
    QFormLayout,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QPlainTextEdit,
    QPushButton,
    QScrollArea,
    QSlider,
    QSpinBox,
    QSplitter,
    QTableWidget,
    QTableWidgetItem,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)

from desktop_app.core.fsm import StateChanged
from desktop_app.gui.button_policy import jog_enabled
from desktop_app.utils import theme
from desktop_app.utils.settings import Settings
from fivebar_app.arm_events import BoardLine, Esp32Status, StepperStat
from fivebar_app.esp32_monitor import Esp32State
from final_app.angle_watch import FAIL_WHY, SKIP_WHY
from final_app.gui.bridge import FinalBridge
from final_app.hw_autotest import FAIL, OK, SKIP, WARN, HardwareAutoTest, ZMove
from final_app.hw_noise import LSB_DEG, angle_diff, compute_noise, filter_table, parse_enc, parse_i2c

logger = logging.getLogger(__name__)

LEVEL_COLORS = {"ok": "#3ccf6e", "warn": "#f0a53a", "err": "#ff5b5b", "run": "#6aa0ff", "info": theme.TEXT}
VERDICT_TEXT = {OK: "ĐẠT", WARN: "CẦN XEM", FAIL: "LỖI", SKIP: "bỏ qua"}
VERDICT_COLOR = {OK: "#3ccf6e", WARN: "#f0a53a", FAIL: "#ff5b5b", SKIP: theme.TEXT_MUTED}
PPR_CHOICES = (200, 400, 800, 1600, 3200, 6400)
SEND_GAP_S = 0.04
Z_SLIDER_MAX_SPS = 8000  # MAX_SPS of the firmware
ENC_NAMES = ("Encoder trên (AS5600 #1)", "Encoder dưới (AS5600 #2)")
ENC_WIRES = ("SDA = D21, SCL = D22", "SDA = RX2 (GPIO16), SCL = TX2 (GPIO17)")


def _button(text: str, callback: Callable[[], None]) -> QPushButton:
    button = QPushButton(text)
    button.clicked.connect(lambda _checked=False: callback())
    button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
    return button


def _spin(lo: int, hi: int, value: int, step: int = 50) -> QSpinBox:
    spin = QSpinBox()
    spin.setRange(lo, hi)
    spin.setSingleStep(step)
    spin.setValue(value)
    return spin


# --------------------------------------------------------------------------- #
# Small widgets
# --------------------------------------------------------------------------- #


class Led(QWidget):
    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setFixedSize(24, 24)
        self._color = QColor("#666666")

    def set_color(self, color: str) -> None:
        self._color = QColor(color)
        self.update()

    def paintEvent(self, _event) -> None:  # noqa: N802
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.setBrush(self._color)
        p.setPen(QPen(QColor("#222222"), 1))
        p.drawEllipse(QRectF(2, 2, 20, 20))


class Gauge(QWidget):
    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setFixedSize(110, 110)
        self._deg = 0.0

    def set_angle(self, deg: float) -> None:
        self._deg = deg
        self.update()

    def paintEvent(self, _event) -> None:  # noqa: N802
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        c = self.width() / 2
        p.setPen(QPen(QColor(theme.TEXT_MUTED), 2))
        p.drawEllipse(QRectF(6, 6, self.width() - 12, self.height() - 12))
        for a in range(0, 360, 90):
            r = math.radians(a - 90)
            p.drawLine(QPointF(c + (c - 12) * math.cos(r), c + (c - 12) * math.sin(r)), QPointF(c + (c - 6) * math.cos(r), c + (c - 6) * math.sin(r)))
        a = math.radians(self._deg - 90)
        p.setPen(QPen(QColor("#ff4d4d"), 3))
        p.drawLine(QPointF(c, c), QPointF(c + (c - 14) * math.cos(a), c + (c - 14) * math.sin(a)))


class Plot(QWidget):
    """A line plot (time or spectrum) or a histogram, drawn with QPainter."""

    def __init__(self, title: str, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setMinimumSize(420, 150)
        self._title = title
        self._xs: list[float] = []
        self._ys: list[float] = []
        self._bars: list[int] = []
        self._xlabel = ""
        self._color = QColor("#6aa0ff")
        self._message = ""

    def set_line(self, xs: list[float], ys: list[float], xlabel: str, color: str = "#6aa0ff") -> None:
        self._xs, self._ys, self._bars, self._xlabel, self._color, self._message = xs, ys, [], xlabel, QColor(color), ""
        self.update()

    def set_bars(self, counts: list[int], lo: float, hi: float, xlabel: str) -> None:
        self._bars, self._xs, self._ys, self._xlabel, self._message = counts, [lo, hi], [], xlabel, ""
        self.update()

    def set_message(self, text: str) -> None:
        self._xs, self._ys, self._bars, self._message = [], [], [], text
        self.update()

    def paintEvent(self, _event) -> None:  # noqa: N802
        p = QPainter(self)
        p.fillRect(self.rect(), QColor("#ffffff"))
        p.setPen(QColor("#222222"))
        p.drawText(6, 14, self._title)
        if self._message:
            p.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, self._message)
            return
        L, R, T, B = 56.0, 8.0, 20.0, 22.0
        w, h = float(self.width()), float(self.height())
        p.setPen(QColor("#888888"))
        p.drawRect(QRectF(L, T, w - L - R, h - T - B))
        if self._bars:
            top = max(self._bars) or 1
            bw = (w - L - R) / len(self._bars)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(QColor("#7aa6e0"))
            for i, count in enumerate(self._bars):
                bh = count / top * (h - T - B)
                p.drawRect(QRectF(L + i * bw, h - B - bh, max(1.0, bw - 1), bh))
            p.setPen(QColor("#222222"))
            p.drawText(QPointF(L, h - 6), f"{self._xs[0]:.3g}")
            p.drawText(QPointF(w - R - 80, h - 6), f"{self._xs[1]:.3g} {self._xlabel}")
            p.drawText(QPointF(4, T + 10), f"{top}")
            return
        if len(self._ys) < 2:
            return
        lo, hi = min(self._ys), max(self._ys)
        if hi - lo < 1e-9:
            hi = lo + 1e-3
        x0, x1 = self._xs[0], self._xs[-1]
        sx = (w - L - R) / ((x1 - x0) or 1)
        pts = [QPointF(L + (x - x0) * sx, h - B - (y - lo) / (hi - lo) * (h - T - B)) for x, y in zip(self._xs, self._ys)]
        p.setPen(QPen(self._color, 1))
        p.drawPolyline(pts)
        p.setPen(QColor("#222222"))
        p.drawText(QPointF(4, T + 10), f"{hi:.3g}")
        p.drawText(QPointF(4, h - B), f"{lo:.3g}")
        p.drawText(QPointF(L, h - 6), f"{x0:.3g}")
        p.drawText(QPointF(w - R - 90, h - 6), f"{x1:.3g} {self._xlabel}")


# --------------------------------------------------------------------------- #
# Panels
# --------------------------------------------------------------------------- #


class StepperPanel(QGroupBox):
    def __init__(self, tab: "HwTestTab", index: int, default_ppr: int) -> None:
        super().__init__(f"Động cơ bước {index}  (TB6600 #{index} + Nema17, khớp {'α' if index == 1 else 'β'})")
        self.tab, self.i = tab, index
        self.dir, self.target, self.mode, self.n = 1, 0, "run", 0
        self.speed = _spin(50, 8000, 800)
        self.steps = _spin(1, 1_000_000, 400)
        self.accel = _spin(100, 50000, 3000, 100)
        self.ppr = QComboBox()
        for value in PPR_CHOICES:
            self.ppr.addItem(str(value), value)
        found = self.ppr.findData(default_ppr)
        if found < 0:
            self.ppr.addItem(str(default_ppr), default_ppr)
            found = self.ppr.count() - 1
        self.ppr.setCurrentIndex(found)
        self.conv = QLabel()
        self.conv.setWordWrap(True)
        self.conv.setStyleSheet(f"color: {theme.TEXT_MUTED};")
        self.enable = QCheckBox("Bật driver (ENA)")
        self.enable.setChecked(True)
        self.pos = QLabel("0")
        self.pos.setStyleSheet("font-family: monospace; font-weight: bold;")
        self.rate = QLabel("0")
        self.rate.setStyleSheet("font-family: monospace;")
        grid = QGridLayout(self)
        form = QFormLayout()
        form.addRow("Tốc độ (xung/s)", self.speed)
        form.addRow("Số xung N", self.steps)
        form.addRow("Gia tốc (xung/s²)", self.accel)
        form.addRow("Xung/vòng (vi bước)", self.ppr)
        grid.addLayout(form, 0, 0, 1, 3)
        grid.addWidget(self.conv, 1, 0, 1, 3)
        rows = (
            (("◀ Quay −", lambda: self.run(-1)), ("■ Dừng", lambda: self.cmd("STOP", "yêu cầu dừng (giảm tốc)")), ("Quay + ▶", lambda: self.run(1))),
            (("Chạy −N xung", lambda: self.move(-1)), ("HALT", lambda: self.cmd("HALT", "dừng ngay lập tức (HALT)")), ("Chạy +N xung", lambda: self.move(1))),
            (("◀ −1 vòng", lambda: self.move_rev(-1)), ("Zero vị trí", lambda: self.cmd("ZERO", "đặt bộ đếm về 0")), ("+1 vòng ▶", lambda: self.move_rev(1))),
            (("Home − (tới công tắc)", lambda: self.home(-1)), None, ("Home + (tới công tắc)", lambda: self.home(1))),
        )
        self.buttons: list[QPushButton] = []
        for r, row in enumerate(rows, start=2):
            for c, item in enumerate(row):
                if item is None:
                    continue
                button = _button(*item)
                self.buttons.append(button)
                grid.addWidget(button, r, c)
        self.stop_buttons = [b for b in self.buttons if b.text() in ("■ Dừng", "HALT")]
        grid.addWidget(self.enable, 6, 0)
        grid.addWidget(QLabel("Vị trí:"), 6, 1, alignment=Qt.AlignmentFlag.AlignRight)
        grid.addWidget(self.pos, 6, 2)
        grid.addWidget(QLabel("Tốc độ thực:"), 7, 1, alignment=Qt.AlignmentFlag.AlignRight)
        grid.addWidget(self.rate, 7, 2)
        self.enable.toggled.connect(self.on_enable)
        for widget in (self.speed, self.steps):
            widget.valueChanged.connect(lambda _v: self.update_conv())
        self.ppr.currentIndexChanged.connect(lambda _i: self.update_conv())
        self.update_conv()

    def P(self) -> int:  # noqa: N802 - the name of the bench-test GUI
        return max(1, int(self.ppr.currentData() or 3200))

    def rev(self, steps: float) -> float:
        return steps / self.P()

    def rpm(self, sps: float) -> float:
        return sps * 60.0 / self.P()

    def update_conv(self) -> None:
        speed, steps = self.speed.value(), self.steps.value()
        self.conv.setText(
            f"{speed} xung/s ≈ {self.rpm(speed):.1f} vòng/phút | {steps} xung ≈ {self.rev(steps):.3f} vòng ({self.rev(steps) * 360:.1f}°)"
        )

    def show_counts(self, p: int, r: int) -> None:
        self.pos.setText(f"{p}  ({self.rev(p):.3f} vòng, {self.rev(p) * 360 % 360:.1f}°)")
        self.rate.setText(f"{r}  ({self.rpm(r):.1f} vòng/phút)")

    def cmd(self, c: str, note: Optional[str] = None) -> None:
        if self.tab.send(f"ST {self.i} {c}", always=c in ("STOP", "HALT")) and note:
            self.tab.note(f"Động cơ bước {self.i}: {note}", "info")

    def _acc(self) -> None:
        self.cmd(f"ACC {self.accel.value()}")

    def on_enable(self, on: bool) -> None:
        self.cmd(f"EN {1 if on else 0}", f"đã {'BẬT' if on else 'TẮT'} driver")

    def run(self, d: int) -> None:
        self.dir, self.target, self.mode = d, self.speed.value(), "run"
        self._acc()
        self.cmd(f"RUN {d * self.speed.value()}")

    def move(self, d: int) -> None:
        self.dir, self.target, self.mode, self.n = d, self.speed.value(), "move", self.steps.value()
        self._acc()
        self.cmd(f"MOVE {d * self.steps.value()} {self.speed.value()}")

    def move_rev(self, d: int) -> None:
        self.dir, self.target, self.mode, self.n = d, self.speed.value(), "move", self.P()
        self._acc()
        self.cmd(f"MOVE {d * self.P()} {self.speed.value()}")

    def home(self, d: int) -> None:
        self.dir, self.target, self.mode = d, min(self.speed.value(), 600), "home"
        if self.tab.t_lim[self.i - 1]:
            self.tab.note(f"Động cơ bước {self.i}: công tắc {self.i} đang chạm sẵn, vị trí được đặt về 0", "ok")
        else:
            self.tab.note(f"Động cơ bước {self.i}: bắt đầu Home (chiều {'+' if d > 0 else '-'}) tới công tắc {self.i}", "info")
        self._acc()
        self.cmd(f"HOME {d * self.target}")


class EncoderPanel(QGroupBox):
    def __init__(self, title: str) -> None:
        super().__init__(title)
        self.off, self.last, self.turns, self.raw_ang, self.cur = 0.0, None, 0, 0.0, 0.0
        self.gauge = Gauge()
        self.ang = QLabel("—")
        self.ang.setStyleSheet("font-size: 18px; font-weight: bold;")
        self.info = QLabel("")
        self.tot = QLabel("")
        self.zero_button = _button("Zero góc", self.zero)
        grid = QGridLayout(self)
        grid.addWidget(self.gauge, 0, 0, 4, 1)
        grid.addWidget(self.ang, 0, 1)
        grid.addWidget(self.info, 1, 1)
        grid.addWidget(self.tot, 2, 1)
        grid.addWidget(self.zero_button, 3, 1)

    def zero(self) -> None:
        self.off, self.last, self.turns = self.raw_ang, None, 0

    def update_angle(self, deg: float) -> None:
        if deg < 0:
            self.last = None  # the turns made while it cannot be read are not known
            self.ang.setText("—")
            self.info.setText("Không thấy nam châm" if deg < -1.5 else "AS5600 không trả lời")
            return
        self.raw_ang = deg
        a = (self.raw_ang - self.off) % 360.0
        if self.last is not None:
            d = a - self.last
            if d > 180:
                self.turns -= 1
            elif d < -180:
                self.turns += 1
        self.last, self.cur = a, a
        self.gauge.set_angle(a)
        self.info.setText(f"Góc thô: {deg:.2f}°")
        self.ang.setText(f"{a:.1f}°")
        self.tot.setText(f"Tổng: {self.turns * 360 + a:.1f}°  ({self.turns} vòng)")


# --------------------------------------------------------------------------- #
# Noise tool
# --------------------------------------------------------------------------- #


class NoiseDialog(QDialog):
    def __init__(self, tab: "HwTestTab") -> None:
        super().__init__(tab)
        self.tab = tab
        self.setWindowTitle("Đo nhiễu encoder")
        self.resize(1100, 820)
        self.buf: list[int] = []
        self.meta: Optional[tuple[int, int, int]] = None
        self.last: Optional[tuple[dict, list[int]]] = None
        self.idx = 0
        self.cond_s = ""
        self._token = 0
        self.channel = QComboBox()
        self.channel.addItems(list(ENC_NAMES))
        self.count = QComboBox()
        self.count.setEditable(True)
        self.count.addItems(["256", "512", "1024", "2000"])
        self.count.setCurrentText("1024")
        self.condition = QComboBox()
        self.condition.setEditable(True)
        self.condition.addItems(["Đứng yên, không tải", "Stepper 1 chạy", "Stepper 2 chạy", "Cả 2 stepper chạy", "Z chạy", "Servo chạy", "Tất cả chạy"])
        self.go = _button("▶ Đo", self.start)
        top = QHBoxLayout()
        for label, widget in (("Encoder:", self.channel), ("Số mẫu:", self.count), ("Điều kiện:", self.condition)):
            top.addWidget(QLabel(label))
            top.addWidget(widget)
        top.addWidget(self.go)
        top.addWidget(_button("Lưu CSV", self.save))
        top.addStretch(1)
        self.msg = QLabel("Giữ yên encoder, chọn điều kiện rồi bấm Đo. Để so sánh: đo lần 1 khi mọi thứ đứng yên, các lần sau bật từng thiết bị.")
        self.msg.setWordWrap(True)
        self.c_time = Plot("Dao động quanh giá trị trung bình theo thời gian (°)")
        self.c_spec = Plot("Phổ biên độ (tìm nhiễu 50 Hz, nhiễu từ driver/PWM...)")
        self.c_hist = Plot("Phân bố giá trị (histogram)")
        self.text = QPlainTextEdit()
        self.text.setReadOnly(True)
        self.text.setStyleSheet("font-family: monospace;")
        self.filters = QTableWidget(0, 6)
        self.filters.setHorizontalHeaderLabels(["Bộ lọc", "σ (°)", "p-p (°)", "Giảm σ", "Trễ (mẫu)", "Trễ (ms)"])
        self.filters.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.history = QTableWidget(0, 6)
        self.history.setHorizontalHeaderLabels(["Giờ", "Enc", "Điều kiện", "Hz thực", "σ (°)", "p-p (°)"])
        self.history.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        layout = QVBoxLayout(self)
        layout.addLayout(top)
        layout.addWidget(self.msg)
        mid = QGridLayout()
        mid.addWidget(self.c_time, 0, 0)
        mid.addWidget(self.c_hist, 0, 1)
        mid.addWidget(self.c_spec, 1, 0)
        mid.addWidget(self.text, 1, 1)
        layout.addLayout(mid, 2)
        bottom = QHBoxLayout()
        box1 = QGroupBox("Thử các bộ lọc trên dữ liệu vừa đo")
        QVBoxLayout(box1).addWidget(self.filters)
        box2 = QGroupBox("Lịch sử các lần đo (so sánh điều kiện)")
        v2 = QVBoxLayout(box2)
        v2.addWidget(self.history)
        v2.addWidget(_button("Xóa bảng", lambda: self.history.setRowCount(0)))
        bottom.addWidget(box1)
        bottom.addWidget(box2)
        layout.addLayout(bottom, 1)

    def say(self, text: str, color: str = theme.TEXT) -> None:
        self.msg.setText(text)
        self.msg.setStyleSheet(f"color: {color};")

    def start(self) -> None:
        if not self.tab.connected():
            self.say("Chưa kết nối ESP32.", LEVEL_COLORS["err"])
            return
        try:
            n = max(64, min(2000, int(self.count.currentText())))
        except ValueError:
            self.say("Số mẫu không hợp lệ.", LEVEL_COLORS["err"])
            return
        self.idx = self.channel.currentIndex()
        self.cond_s = self.condition.currentText()
        self.buf, self.meta = [], None
        self._token += 1
        token = self._token
        est = n * 0.005 + 4
        self.tab.hold(est)
        self.tab.send(f"CAP {self.idx + 1} {n}")
        self.say(f"Đang đo {n} mẫu (khoảng {est - 4:.0f} s)… giữ yên encoder.", LEVEL_COLORS["warn"])
        self.go.setEnabled(False)
        QTimer.singleShot(int(est * 1000), lambda: self.timeout(token))

    def timeout(self, token: int) -> None:
        if token == self._token and self.meta is None:
            self.fail("Hết thời gian chờ dữ liệu từ ESP32.")

    def fail(self, why: str) -> None:
        self.tab.hold(0)
        self.go.setEnabled(True)
        self.say("Lỗi: " + why, LEVEL_COLORS["err"])

    def on_line(self, line: str) -> None:
        try:
            if line.startswith("CAPBEGIN,"):
                _, ch, n, dt = line.split(",")
                self.meta = (int(ch), int(n), int(dt))
                self.buf = []
            elif line.startswith("CAPERR"):
                self._token += 1
                self.fail(f"{ENC_NAMES[self.idx]} không trả lời trong lúc đo: kiểm tra dây {ENC_WIRES[self.idx]}, rồi bấm 'Dò lại I2C / AS5600'.")
            elif line.startswith("CAPEND"):
                self.finish()
            elif line.startswith("CAP,"):
                self.buf += [int(x) for x in line.split(",")[1:] if x.strip().lstrip("-").isdigit()]
        except ValueError:
            pass

    def finish(self) -> None:
        self.tab.hold(0)
        self.go.setEnabled(True)
        if not self.meta or len(self.buf) < 32:
            self.fail("Dữ liệu nhận được không đủ.")
            return
        _, n, dt = self.meta
        raws = self.buf[:n]
        d = compute_noise(raws, dt)
        self.last = (d, raws)
        fs, n = d["fs"], d["n"]
        self.c_time.set_line([i * 1000 / fs for i in range(n)] if fs else list(range(n)), d["dev"], "ms")
        if d["freqs"]:
            self.c_spec.set_line(d["freqs"], d["amp"], "Hz", "#c0392b")
        else:
            self.c_spec.set_message("Cần numpy để xem phổ:  pip install numpy")
        flat = d["raw"]
        mean_raw = sum(flat) / n
        lo_r, hi_r = min(flat), max(flat)
        span = hi_r - lo_r + 1
        bins = span if span <= 40 else 40
        width = span / bins
        counts = [0] * bins
        for r in flat:
            counts[min(bins - 1, int((r - lo_r) / width))] += 1
        self.c_hist.set_bars(counts, (lo_r - mean_raw) * LSB_DEG, (hi_r + 1 - mean_raw) * LSB_DEG, "°")
        lines = [
            f"Số mẫu: {n}   Tốc độ lấy mẫu thực: {fs:.0f} Hz   ({n / fs if fs else 0:.2f} s)",
            f"Trung bình: {d['mean_deg']:.2f}°",
            f"σ: {d['sd']:.3f}° = {d['sd'] / LSB_DEG:.1f} LSB",
            f"Peak-to-peak: {d['pp']:.2f}° = {d['pp'] / LSB_DEG:.0f} LSB",
            f"Min / Max: {d['vmin']:.2f}° / {d['vmax']:.2f}°   Trôi: {d['drift']:+.2f}°",
        ]
        if d["peaks"]:
            lines.append("Đỉnh phổ: " + ",  ".join(f"{f:.1f} Hz ({a:.3f}°)" for f, a in d["peaks"]) + f"   (nền ≈ {d['floor']:.4f}°)")
        lines.append("")
        lines += ["• " + t for t in d["hints"]]
        self.text.setPlainText("\n".join(lines))
        rows = filter_table(d["v"], fs)
        self.filters.setRowCount(len(rows))
        for r, (name, s, pp, red, lag, ms) in enumerate(rows):
            for c, value in enumerate((name, f"{s:.3f}", f"{pp:.2f}", f"{red:.0f}%", f"{lag:g}", f"{ms:.1f}")):
                self.filters.setItem(r, c, QTableWidgetItem(value))
        r = self.history.rowCount()
        self.history.insertRow(r)
        for c, value in enumerate((time.strftime("%H:%M:%S"), f"#{self.idx + 1}", self.cond_s, f"{fs:.0f}", f"{d['sd']:.3f}", f"{d['pp']:.2f}")):
            self.history.setItem(r, c, QTableWidgetItem(value))
        self.say(f"Đo xong ({self.cond_s}): σ = {d['sd']:.3f}°, p-p = {d['pp']:.2f}°.", LEVEL_COLORS["ok"])
        self.tab.note(f"Đo nhiễu {ENC_NAMES[self.idx]} ({self.cond_s}): σ = {d['sd']:.3f}°, p-p = {d['pp']:.2f}°.", "info")

    def save(self) -> None:
        if not self.last:
            self.say("Chưa có dữ liệu để lưu.", LEVEL_COLORS["err"])
            return
        path, _ = QFileDialog.getSaveFileName(self, "Lưu CSV", time.strftime("nhieu_encoder_%Y%m%d_%H%M%S.csv"), "CSV (*.csv)")
        if not path:
            return
        d, raws = self.last
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["# encoder", f"AS5600 #{self.idx + 1}", "dieu_kien", self.cond_s, "fs_hz", f"{d['fs']:.2f}"])
            w.writerow(["index", "time_ms", "raw", "deg"])
            for i, r in enumerate(raws):
                w.writerow([i, f"{i * 1000 / d['fs']:.3f}" if d["fs"] else i, r, f"{r * LSB_DEG:.3f}"])
        self.say("Đã lưu " + path, LEVEL_COLORS["ok"])


# --------------------------------------------------------------------------- #
# The tab
# --------------------------------------------------------------------------- #


class HwTestTab(QWidget):
    autoResult = Signal(str, str, str)
    autoNote = Signal(str, str)
    autoFinished = Signal()

    STATUS_ROWS = (
        ("esp", "ESP32"), ("s1", "Động cơ bước 1"), ("s2", "Động cơ bước 2"), ("z", "Động cơ Z (A4988)"), ("sv", "Servo SG90"),
        ("l1", "Công tắc 1 (Z TRÊN, chân 35)"), ("l2", "Công tắc 2 (Z DƯỚI, chân 34)"), ("enc0", ENC_NAMES[0]), ("enc1", ENC_NAMES[1]),
    )

    def __init__(
        self,
        bridge: FinalBridge,
        settings: Settings,
        *,
        send: Optional[Callable[[str], bool]] = None,
        connected: Callable[[], bool] = lambda: False,
        hold: Callable[[float], None] = lambda _s: None,
        z_move: Optional[ZMove] = None,
        busy_elsewhere: Callable[[], bool] = lambda: False,
        top_index: int = 0,
        bottom_index: int = 1,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._bridge = bridge
        self._settings = settings
        self._send = send
        self.connected = connected
        self.hold = hold
        self._z_move = z_move
        self._busy_elsewhere = busy_elsewhere
        self._top, self._bottom = top_index, bottom_index
        self._last_sent: dict[str, float] = {}
        self._pending: dict[str, str] = {}
        self.lim_cnt, self.lim_prev = [0, 0], [0, 0]
        self._z_dir = 0  # sign of the last Z run command (+ = raise)
        self._old_fw_warned = False
        self._last_scan_sent = -1e9
        self._autotest: Optional[HardwareAutoTest] = None
        self.noise: Optional[NoiseDialog] = None
        self.reset_track()

        # -- top bar
        self.link_label = QLabel("Chưa kết nối")
        self.link_label.setStyleSheet("font-weight: bold;")
        self.lock_label = QLabel("")
        self.lock_label.setStyleSheet(f"color: {theme.STATUS_WARN};")
        self.scan_button = _button("Dò lại I2C / AS5600", lambda: self.send("SCAN"))
        self.ping_button = _button("PING", lambda: self.send("PING"))
        self.noise_button = _button("Đo nhiễu encoder…", self.open_noise)
        self.stop_button = _button("⏹ DỪNG TẤT CẢ (STOP)", self.emergency)
        self.stop_button.setObjectName(theme.ESTOP_OBJECT_NAME)
        top = QHBoxLayout()
        for widget in (self.link_label, self.scan_button, self.ping_button, self.noise_button):
            top.addWidget(widget)
        top.addWidget(self.lock_label, 1)
        top.addWidget(self.stop_button)

        # -- steppers
        ppr = int(settings.drive.pulses_per_rev)
        self.steppers = [StepperPanel(self, 1, ppr), StepperPanel(self, 2, ppr)]

        # -- Z stepper (A4988, firmware motor 3)
        z_cfg = settings.electrical.z_axis
        self._z_steps_rev = z_cfg.steps_per_rev
        z_box = QGroupBox(f"Động cơ bước trục Z (Nema17 + A4988, {z_cfg.steps_per_rev} xung/vòng)  — dương = NÂNG")
        self.z_slider = QSlider(Qt.Orientation.Horizontal)
        self.z_slider.setRange(-Z_SLIDER_MAX_SPS, Z_SLIDER_MAX_SPS)
        self.z_slider.setSingleStep(50)
        self.z_slider.setPageStep(500)
        self.z_label = QLabel("Tốc độ: 0 xung/s")
        self.z_pos_label = QLabel("Vị trí Z: ?")
        self.z_pos_label.setStyleSheet("font-family: monospace; font-weight: bold;")
        self.z_speed = _spin(50, Z_SLIDER_MAX_SPS, int(z_cfg.speed_steps_s), 50)
        self.z_enable = QCheckBox("Bật driver A4988 (EN)")
        self.z_enable.setChecked(True)
        z_grid = QGridLayout(z_box)
        z_grid.addWidget(self.z_slider, 0, 0, 1, 4)
        z_grid.addWidget(self.z_label, 1, 0, 1, 2)
        z_grid.addWidget(self.z_pos_label, 1, 2, 1, 2)
        z_grid.addWidget(QLabel("Tốc độ nút (xung/s)"), 2, 0)
        z_grid.addWidget(self.z_speed, 2, 1)
        z_grid.addWidget(self.z_enable, 2, 2, 1, 2)
        self.z_buttons = [
            _button("▼ Hạ", lambda: self.z_run(-self.z_speed.value())),
            _button("■ Dừng", lambda: self.z_cmd("STOP")),
            _button("Nâng ▲", lambda: self.z_run(self.z_speed.value())),
            _button("Dừng gấp", lambda: self.z_cmd("HALT")),
            _button("Về TRÊN (Home)", lambda: self.z_cmd(f"HOME {self.z_speed.value()}", direction=1)),
            _button("Zero vị trí", lambda: self.z_cmd("ZERO")),
        ]
        for k, button in enumerate(self.z_buttons):
            z_grid.addWidget(button, 3 + k // 3, k % 3)
        warn = QLabel("Firmware TỰ DỪNG Z khi chạm công tắc theo chiều đang chạy (TRÊN khi nâng, DƯỚI khi hạ) và không cho chạy "
                      "tiếp về phía công tắc đang chạm. Nút Nâng mà Z đi xuống: đổi electrical.z_axis.raise_dir_high.")
        warn.setWordWrap(True)
        warn.setStyleSheet(f"color: {theme.TEXT_MUTED};")
        z_grid.addWidget(warn, 5, 0, 1, 4)
        self.z_slider.valueChanged.connect(self.on_z_slider)
        self.z_slider.sliderReleased.connect(lambda: self.z_run(self.z_slider.value(), from_slider=True))
        self.z_enable.toggled.connect(lambda on: self.z_cmd(f"EN {1 if on else 0}"))

        # -- servo
        sv_box = QGroupBox("Servo SG90 (tay kẹp)")
        self.sv_slider = QSlider(Qt.Orientation.Horizontal)
        self.sv_slider.setRange(0, 180)
        self.sv_slider.setValue(int(settings.grasp.open_deg))
        self.sv_label = QLabel(f"{int(settings.grasp.open_deg)}°")
        self.sweep_check = QCheckBox("Quét 0↔180°")
        self.us_spin = _spin(500, 2500, 1500, 10)
        self.hold_spin = _spin(0, 60000, 0, 500)
        sv_grid = QGridLayout(sv_box)
        sv_grid.addWidget(self.sv_slider, 0, 0, 1, 5)
        sv_grid.addWidget(self.sv_label, 1, 0)
        self.sv_buttons = [_button(f"{a}°", lambda a=a: self.set_sv(a)) for a in (0, 90, 180)]
        for c, button in enumerate(self.sv_buttons):
            sv_grid.addWidget(button, 1, c + 1)
        self.sv_off_button = _button("Tắt xung", lambda: self.send("SV OFF"))
        sv_grid.addWidget(self.sv_off_button, 1, 4)
        self.sv_open_button = _button(f"Mở kẹp ({settings.grasp.open_deg:g}°)", lambda: self.set_sv(float(settings.grasp.open_deg)))
        self.sv_close_button = _button(f"Đóng kẹp ({settings.grasp.close_deg.P:g}°)", lambda: self.set_sv(float(settings.grasp.close_deg.P)))
        sv_grid.addWidget(self.sv_open_button, 2, 0, 1, 2)
        sv_grid.addWidget(self.sv_close_button, 2, 2, 1, 2)
        sv_grid.addWidget(self.sweep_check, 2, 4)
        sv_grid.addWidget(QLabel("Xung (µs)"), 3, 0)
        sv_grid.addWidget(self.us_spin, 3, 1)
        self.us_button = _button("Gửi µs", lambda: self.send(f"SV US {self.us_spin.value()}"))
        sv_grid.addWidget(self.us_button, 3, 2)
        self.seq_button = _button("Chuỗi thử", lambda: self.send("SV SEQ"))
        self.bb_button = _button("Bit-bang", lambda: self.send(f"SV BB {self.us_spin.value()}"))
        sv_grid.addWidget(self.seq_button, 3, 3)
        sv_grid.addWidget(self.bb_button, 3, 4)
        sv_grid.addWidget(QLabel("Tự tắt sau (ms, 0 = giữ)"), 4, 0, 1, 2)
        sv_grid.addWidget(self.hold_spin, 4, 2)
        self.hold_button = _button("Đặt", lambda: self.send(f"SV HOLD {self.hold_spin.value()}"))
        sv_grid.addWidget(self.hold_button, 4, 3)
        self.sv_slider.valueChanged.connect(self.on_servo)
        self.sv_slider.sliderReleased.connect(lambda: self.send(f"SV {self.sv_slider.value():.1f}"))
        self.sweep_check.toggled.connect(self.toggle_sweep)
        self._sweep_timer = QTimer(self)
        self._sweep_timer.setInterval(20)
        self._sweep_timer.timeout.connect(self.do_sweep)
        self.sw_a, self.sw_d = 90.0, 2.0

        # -- limit switches
        lim_box = QGroupBox("Công tắc hành trình (NC, 3V3 + kéo xuống 10k)")
        lim_grid = QGridLayout(lim_box)
        self.leds = [Led(), Led()]
        self.lim_labels = [QLabel("Công tắc 1: ?"), QLabel("Công tắc 2: ?")]
        for i in range(2):
            lim_grid.addWidget(self.leds[i], i, 0)
            lim_grid.addWidget(self.lim_labels[i], i, 1)
        self.safe_check = QCheckBox("Tự dừng động cơ bước khi chạm (1→ĐC1, 2→ĐC2) — LIMSAFE")
        self.safe_check.setToolTip("Trên robot này hai công tắc là công tắc trục Z: chương trình tắt LIMSAFE khi kết nối.")
        lim_grid.addWidget(self.safe_check, 2, 0, 1, 2)
        lim_grid.addWidget(_button("Reset đếm", self.reset_counts), 3, 0, 1, 2)
        self.safe_check.toggled.connect(self.on_safe)

        # -- encoders
        self.encoders = [EncoderPanel(f"{name} — {wires}") for name, wires in zip(ENC_NAMES, ENC_WIRES)]

        # -- automatic test
        auto_box = QGroupBox("Kiểm tra tự động toàn bộ mạch")
        self.auto_motion = QCheckBox("Gồm các bước chuyển động (động cơ bước, servo, STOP)")
        self.auto_motion.setChecked(True)
        self.auto_z = QCheckBox("Gồm trục Z (nâng tới TRÊN, hạ tới DƯỚI, nâng lại)")
        self.auto_z.setChecked(z_move is not None)
        self.auto_z.setEnabled(z_move is not None)
        self.auto_steps = _spin(10, 20000, 400, 50)
        self.auto_button = _button("▶ Chạy kiểm tra", self.run_autotest)
        self.auto_stop = _button("■ Dừng kiểm tra", self.abort_autotest)
        self.auto_table = QTableWidget(0, 3)
        self.auto_table.setHorizontalHeaderLabels(["Bộ phận", "Kết quả", "Chi tiết"])
        self.auto_table.horizontalHeader().setSectionResizeMode(2, QHeaderView.ResizeMode.Stretch)
        self.auto_table.verticalHeader().setVisible(False)
        self.auto_table.setWordWrap(True)
        auto_layout = QGridLayout(auto_box)
        auto_layout.addWidget(self.auto_motion, 0, 0, 1, 3)
        auto_layout.addWidget(self.auto_z, 1, 0, 1, 3)
        auto_layout.addWidget(QLabel("Số xung thử mỗi động cơ"), 2, 0)
        auto_layout.addWidget(self.auto_steps, 2, 1)
        auto_layout.addWidget(self.auto_button, 3, 0)
        auto_layout.addWidget(self.auto_stop, 3, 1)
        auto_layout.addWidget(self.auto_table, 4, 0, 1, 3)
        note = QLabel("Đặt cánh tay ở chỗ trống, không vướng: các bước chuyển động chạy động cơ thật. Bấm Dừng khẩn cấp nếu cần.")
        note.setWordWrap(True)
        note.setStyleSheet(f"color: {theme.TEXT_MUTED};")
        auto_layout.addWidget(note, 5, 0, 1, 3)
        self.autoResult.connect(self._on_auto_result)
        self.autoNote.connect(self.note)
        self.autoFinished.connect(self._on_auto_finished)

        # -- status and logs
        status_box = QGroupBox("Trạng thái hiện tại")
        status_form = QFormLayout(status_box)
        self.status_labels: dict[str, QLabel] = {}
        for key, name in self.STATUS_ROWS:
            label = QLabel("—")
            label.setWordWrap(True)
            self.status_labels[key] = label
            status_form.addRow(QLabel(name + ":"), label)
        self.log_view = QTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.document().setMaximumBlockCount(600)
        self.raw_view = QPlainTextEdit()
        self.raw_view.setReadOnly(True)
        self.raw_view.setMaximumBlockCount(400)
        self.raw_view.setStyleSheet("font-family: monospace; font-size: 11px;")
        log_box = QGroupBox("Nhật ký thông báo")
        log_layout = QVBoxLayout(log_box)
        log_layout.addWidget(self.log_view, 3)
        log_layout.addWidget(QLabel("Dòng serial (gửi > / nhận):"))
        log_layout.addWidget(self.raw_view, 2)
        log_layout.addWidget(_button("Xóa nhật ký", lambda: (self.log_view.clear(), self.raw_view.clear())))

        # -- layout
        col1 = QVBoxLayout()
        for panel in self.steppers:
            col1.addWidget(panel)
        col1.addStretch(1)
        col2 = QVBoxLayout()
        for box in (z_box, sv_box, lim_box):
            col2.addWidget(box)
        col2.addStretch(1)
        col3 = QVBoxLayout()
        for panel in self.encoders:
            col3.addWidget(panel)
        col3.addWidget(auto_box, 1)
        controls = QWidget()
        grid = QHBoxLayout(controls)
        grid.addLayout(col1)
        grid.addLayout(col2)
        grid.addLayout(col3)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(controls)
        right = QWidget()
        right_layout = QVBoxLayout(right)
        right_layout.addWidget(status_box)
        right_layout.addWidget(log_box, 1)
        splitter = QSplitter()
        splitter.addWidget(scroll)
        splitter.addWidget(right)
        splitter.setStretchFactor(0, 3)
        splitter.setStretchFactor(1, 1)
        layout = QVBoxLayout(self)
        layout.addLayout(top)
        layout.addWidget(splitter, 1)

        self._controls: list[QWidget] = [
            self.scan_button, self.ping_button, self.noise_button, self.z_slider, self.sv_slider, self.sweep_check, self.us_button,
            self.seq_button, self.bb_button, self.hold_button, self.sv_off_button, self.sv_open_button, self.sv_close_button,
            self.safe_check, self.auto_button, *self.sv_buttons, self.z_buttons[0], self.z_buttons[2], self.z_buttons[4],
            self.z_buttons[5], self.z_speed, self.z_enable,
        ]
        for panel in self.steppers:
            self._controls += [b for b in panel.buttons if b not in panel.stop_buttons] + [panel.enable]

        bridge.stepperStat.connect(self.on_stat)
        bridge.boardLine.connect(self.on_line)
        bridge.esp32Status.connect(self.on_status)
        bridge.stateChanged.connect(self._on_state_changed)
        self.note("Sẵn sàng. Kết nối ESP32 (firmware trong thư mục firmware/) rồi thử từng bộ phận, hoặc chạy kiểm tra tự động.", "info")
        self.refresh_controls()

    # ------------------------------------------------------------------ #
    # Sending
    # ------------------------------------------------------------------ #

    @property
    def allowed(self) -> bool:
        return jog_enabled(self._bridge.state) and not self._busy_elsewhere()

    def send(self, line: str, *, always: bool = False) -> bool:
        """Send one command line; refused (False, with a note) when not connected or while the program runs."""
        if self._send is None or not self.connected():
            self.note("Chưa kết nối ESP32 (firmware test): lệnh không được gửi.", "err")
            return False
        if not always and line != "STOP" and not self.allowed:
            self.note("Chỉ thử phần cứng khi chương trình đang tắt và cánh tay không chạy (tab Chơi cờ: Tắt).", "warn")
            return False
        ok = self._send(line)
        if ok and line == "SCAN":
            self._last_scan_sent = time.monotonic()
        if ok and not line.startswith(("ST 3 RUN ", "SV ")):
            self.raw_view.appendPlainText("> " + line)
        return ok

    def send_throttled(self, key: str, line: str) -> None:
        now = time.monotonic()
        if now - self._last_sent.get(key, 0.0) >= SEND_GAP_S:
            self._last_sent[key] = now
            self.send(line)
        else:
            self._pending[key] = line
            QTimer.singleShot(int(SEND_GAP_S * 1000), lambda: self._flush(key))

    def _flush(self, key: str) -> None:
        line = self._pending.pop(key, None)
        if line is not None:
            self._last_sent[key] = time.monotonic()
            self.send(line)

    # ------------------------------------------------------------------ #
    # Log and status
    # ------------------------------------------------------------------ #

    def note(self, msg: str, level: str = "info") -> None:
        color = LEVEL_COLORS.get(level, theme.TEXT)
        self.log_view.append(f'<span style="color:{color}">[{time.strftime("%H:%M:%S")}] {html.escape(msg)}</span>')

    def set_status(self, key: str, text: str, color: str = theme.TEXT) -> None:
        label = self.status_labels[key]
        label.setText(text)
        label.setStyleSheet(f"color: {color};")

    def reset_track(self) -> None:
        self.t_run, self.t_reached = [False, False], [False, False]
        self.t_lim: list[Optional[bool]] = [None, None]
        self.t_z: Optional[int] = None
        self.t_sv, self.t_sv_t, self.t_sv_ok = None, 0.0, True
        self.enc_ref: list[Optional[float]] = [None, None]
        self.enc_mv, self.enc_t = [False, False], [0.0, 0.0]
        self.enc_warned = [0.0, 0.0]

    def reset_counts(self) -> None:
        self.lim_cnt = [0, 0]

    def refresh_controls(self) -> None:
        connected = self.connected()
        enabled = connected and self.allowed and not (self._autotest is not None and self._autotest.running)
        for widget in self._controls:
            widget.setEnabled(enabled)
        self.auto_stop.setEnabled(self._autotest is not None and self._autotest.running)
        self.stop_button.setEnabled(True)
        if not connected:
            self.lock_label.setText("Chưa kết nối firmware test: các nút bị khóa.")
        elif not jog_enabled(self._bridge.state):
            self.lock_label.setText("Chương trình đang bật: tắt chương trình để thử phần cứng.")
        elif self._busy_elsewhere():
            self.lock_label.setText("Cánh tay đang chạy (điều khiển thủ công / hiệu chỉnh).")
        else:
            self.lock_label.setText("")

    def _on_state_changed(self, _event: StateChanged) -> None:
        if not jog_enabled(self._bridge.state):
            self.sweep_check.setChecked(False)
        self.refresh_controls()

    def on_status(self, status: Esp32Status) -> None:
        state = status.state
        if state == Esp32State.TESTER.value:
            text, color = f"Đã kết nối firmware test ({status.port})", LEVEL_COLORS["ok"]
            self.reset_track()
            self.note(f"Đã kết nối ESP32 (cổng {status.port}), firmware test.", "ok")
            QTimer.singleShot(300, self._sync_limsafe)
        elif state in (Esp32State.CONNECTED.value, Esp32State.MISMATCH.value):
            text, color = "ESP32 chạy firmware cũ của chessrobot: nạp firmware/ của bản này", LEVEL_COLORS["err"]
            self.note("ESP32 đang chạy firmware khác (giao thức HOME/MOVE): hãy nạp firmware trong thư mục firmware/.", "err")
        elif state == Esp32State.CONNECTING.value:
            text, color = f"Đang kết nối ({status.port})…", LEVEL_COLORS["warn"]
        elif state == Esp32State.LOST.value:
            text, color = "Mất kết nối", LEVEL_COLORS["err"]
            self.note(f"Mất kết nối ESP32: {status.detail}", "err")
        elif state == Esp32State.NO_PORT.value:
            text, color = "Chưa chọn cổng COM (serial.port)", LEVEL_COLORS["err"]
        else:
            text, color = f"Không kết nối được ({status.port})", LEVEL_COLORS["err"]
        self.link_label.setText(text)
        self.link_label.setStyleSheet(f"color: {color}; font-weight: bold;")
        self.set_status("esp", text, color)
        self.refresh_controls()

    def _sync_limsafe(self) -> None:
        self.safe_check.blockSignals(True)
        self.safe_check.setChecked(False)  # BenchRobot sent LIMSAFE 0 on connect
        self.safe_check.blockSignals(False)

    # ------------------------------------------------------------------ #
    # Lines from the board
    # ------------------------------------------------------------------ #

    def on_line(self, line: BoardLine) -> None:
        text = line.text
        if text.startswith("CAP"):
            if self.noise is not None:
                self.noise.on_line(text)
            return
        self.raw_view.appendPlainText(text)
        if text.startswith(("PONG,", "READY,")) and ",z=step" not in text and not self._old_fw_warned:
            self._old_fw_warned = True
            self.note("ESP32 đang chạy firmware cũ (trục Z dùng L298): hãy nạp lại firmware trong thư mục firmware/ (trục Z A4988).", "err")
        if text.startswith("ERR,limit"):
            self.note("Lệnh bị chặn: công tắc hành trình đang chạm theo chiều này. Quay chiều ngược lại hoặc tắt LIMSAFE.", "warn")
        elif text.startswith("ERR,zlimit"):
            self.note("Lệnh Z bị chặn: công tắc ở phía đó đang chạm (TRÊN khi nâng, DƯỚI khi hạ). Chạy Z theo chiều ngược lại.", "warn")
        elif text.startswith("ERR,nodc"):
            self.note("Firmware mới không còn lệnh DC (L298 đã thay bằng A4988): dùng khung Động cơ bước trục Z.", "warn")
        elif text.startswith("ZSTOP,"):
            self.note_zstop(text)
        elif text.startswith("CL,"):
            self.note_correction(text)
        elif text.startswith("I2C,"):
            parsed = parse_i2c(text)
            if parsed is None:
                self.note("ESP32 đang chạy firmware cũ (dùng ADS1115): hãy nạp lại firmware trong thư mục firmware/.", "err")
                return
            for k, (answers, found) in enumerate(parsed):
                if answers:
                    self.note(f"{ENC_NAMES[k]}: đã thấy AS5600 (0x36). Thiết bị trên bus: {found}.", "ok")
                elif found == "none":
                    self.note(f"{ENC_NAMES[k]}: KHÔNG thấy thiết bị nào. Kiểm tra nguồn 3V3/GND và dây {ENC_WIRES[k]}.", "err")
                else:
                    self.note(f"{ENC_NAMES[k]}: thấy {found} nhưng không có AS5600 (0x36).", "err")
        elif text.startswith("ENC,"):
            enc = parse_enc(text)
            if enc is None or enc["enc"] not in (1, 2):
                return
            name = ENC_NAMES[enc["enc"] - 1]
            detail = f"(AGC {enc.get('agc', 0)}, độ lớn từ trường {enc.get('mag', 0)})"
            if not enc.get("md"):
                self.note(f"{name}: không thấy nam châm {detail}. Kiểm tra loại nam châm và khoảng cách.", "err")
            elif enc.get("ml"):
                self.note(f"{name}: nam châm yếu, hãy đưa lại gần chip hơn {detail}.", "warn")
            elif enc.get("mh"):
                self.note(f"{name}: nam châm quá mạnh, hãy đưa ra xa chip hơn {detail}.", "warn")
            else:
                self.note(f"{name}: nam châm tốt {detail}.", "ok")
        elif text.startswith("READY,") and time.monotonic() - self._last_scan_sent < 3.0:
            return  # the answer of SCAN
        elif text.startswith("READY,"):
            self.note("ESP32 vừa khởi động lại (READY): bộ đếm xung về 0, driver bật.", "warn")
            self.reset_track()
            for check in [panel.enable for panel in self.steppers] + [self.z_enable]:
                check.blockSignals(True)
                check.setChecked(True)
                check.blockSignals(False)
            QTimer.singleShot(300, self._sync_limsafe)

    def note_correction(self, text: str) -> None:
        """``CL,n,ok,err,tries,steps`` / ``CL,n,fail,why,err,tries,steps`` / ``CL,n,skip,why``: the encoder check after a MOVE."""
        p = text.split(",")
        name = f"Động cơ bước {p[1]}" if len(p) > 2 else "Động cơ bước"
        if len(p) == 6 and p[2] == "ok":
            self.note(f"{name}: đúng góc, không cần bù (lệch {p[3]}°)." if p[4] == "0"
                      else f"{name}: đã bù {p[5]} xung ({p[4]} lần), còn lệch {p[3]}°.", "ok")
        elif len(p) == 7 and p[2] == "fail":
            why = FAIL_WHY.get(p[3], p[3])
            left = "" if p[3] == "enc" else f", còn lệch {p[4]}°"
            self.note(f"{name}: KHÔNG tới đúng góc – {why}{left}. Đã dừng.", "err")
        elif len(p) >= 3 and p[2] == "skip":
            why = SKIP_WHY.get(p[3] if len(p) > 3 else "", "không rõ lý do")
            self.note(f"{name}: đã phát đủ xung nhưng CHƯA kiểm tra được góc – {why}. Không bù.", "warn")

    def on_stat(self, stat: StepperStat) -> None:
        p1, p2 = stat.pos
        r1, r2 = stat.rate
        l1, l2 = (int(v) for v in stat.limit)
        self.steppers[0].show_counts(p1, r1)
        self.steppers[1].show_counts(p2, r2)
        for i, pressed in enumerate((l1, l2)):
            if pressed and not self.lim_prev[i]:
                self.lim_cnt[i] += 1
            self.lim_prev[i] = pressed
            self.leds[i].set_color("#ff3b3b" if pressed else "#2ccc2c")
            self.lim_labels[i].setText(f"Công tắc {i + 1}: {'ĐÃ CHẠM / hở' if pressed else 'Nhả (bình thường)'}   [đếm: {self.lim_cnt[i]}]")
        for panel, deg in zip(self.encoders, stat.angles):
            panel.update_angle(deg)
        self.z_label.setText(f"Tốc độ: {stat.z_rate:+d} xung/s" if stat.z_rate else "Tốc độ: 0 xung/s (đứng yên)")
        if stat.z_pos is None:
            self.z_pos_label.setText("Vị trí Z: firmware cũ")
        else:
            self.z_pos_label.setText(f"Vị trí Z: {stat.z_pos} xung ({stat.z_pos / self._z_steps_rev:+.2f} vòng)")
        self.track((p1, p2), (r1, r2), (l1, l2), stat.angles, stat.z_rate, stat.servo_us, stat.z_pos)

    def track(self, p, r, lim, v, z_rate: int, svus: int, z_pos: Optional[int] = None) -> None:  # type: ignore[no-untyped-def]
        """State changes -> Vietnamese notes (the logic of the bench-test GUI)."""
        now = time.monotonic()
        for i in range(2):
            pressed, prev = lim[i], self.t_lim[i]
            if prev is None:
                if pressed:
                    self.note(f"Công tắc {i + 1} đang ở trạng thái CHẠM/HỞ ngay khi kết nối (kiểm tra dây nếu chưa nhấn).", "warn")
            elif pressed and not prev:
                self.note(f"Chạm công tắc hành trình {i + 1}.", "warn")
            elif prev and not pressed:
                self.note(f"Công tắc hành trình {i + 1} đã nhả.", "ok")
            self.t_lim[i] = bool(pressed)
            self.set_status(f"l{i + 1}", f"ĐÃ CHẠM  (đếm: {self.lim_cnt[i]})" if pressed else f"Nhả – bình thường  (đếm: {self.lim_cnt[i]})",
                            LEVEL_COLORS["err"] if pressed else LEVEL_COLORS["ok"])
        for i in range(2):
            sp, name = self.steppers[i], f"Động cơ bước {i + 1}"
            sign = "+" if sp.dir > 0 else "-"
            if r[i] > 0:
                if not self.t_run[i]:
                    self.t_run[i], self.t_reached[i] = True, False
                    what = {"run": "chạy liên tục", "move": f"chạy {sp.n} xung ({sp.rev(sp.n):.3g} vòng)", "home": "về Home"}[sp.mode]
                    self.note(f"{name} bắt đầu {what} – chiều {sign}, tốc độ đặt {sp.target} xung/s ({sp.rpm(sp.target):.1f} vòng/phút).", "run")
                elif not self.t_reached[i] and sp.target and r[i] >= 0.98 * sp.target:
                    self.t_reached[i] = True
                    self.note(f"{name} đang chạy ổn định ở {r[i]} xung/s ({sp.rpm(r[i]):.1f} vòng/phút).", "run")
                self.set_status(f"s{i + 1}", f"Đang chạy {r[i]} xung/s = {sp.rpm(r[i]):.1f} vòng/phút (chiều {sign}) – vị trí {p[i]}", LEVEL_COLORS["run"])
            else:
                if self.t_run[i]:
                    self.t_run[i] = False
                    if lim[i] and sp.mode == "home":
                        self.note(f"{name}: Home xong – chạm công tắc {i + 1}, vị trí đặt về 0.", "ok")
                    elif lim[i] and self.safe_check.isChecked():
                        self.note(f"{name} đã dừng do chạm công tắc {i + 1} (vị trí {p[i]}).", "warn")
                    elif sp.mode == "move":
                        self.note(f"{name} đã chạy xong {sp.n} xung, vị trí hiện tại {p[i]} ({sp.rev(p[i]):.3f} vòng).", "ok")
                    else:
                        self.note(f"{name} đã dừng tại vị trí {p[i]} ({sp.rev(p[i]):.3f} vòng).", "info")
                self.set_status(f"s{i + 1}", f"Đứng yên – vị trí {p[i]} ({sp.rev(p[i]):.3f} vòng)", theme.TEXT_MUTED)
        sign = (z_rate > 0) - (z_rate < 0)
        where = f" – vị trí {z_pos}" if z_pos is not None else ""
        if self.t_z is not None and sign != self.t_z:
            if sign > 0:
                self.note(f"Động cơ Z chạy NÂNG – {z_rate} xung/s.", "run")
            elif sign < 0:
                self.note(f"Động cơ Z chạy HẠ – {-z_rate} xung/s.", "run")
            else:
                self.note(f"Động cơ Z đã dừng{where}.", "info")
        self.t_z = sign
        if sign:
            self.set_status("z", f"{'Nâng' if sign > 0 else 'Hạ'} – {abs(z_rate)} xung/s{where}", LEVEL_COLORS["run"])
        else:
            self.set_status("z", f"Đứng yên{where}", theme.TEXT_MUTED)
        angle = (svus - 500) * 180.0 / 1900.0
        if self.t_sv is None:
            self.t_sv = svus
        elif svus != self.t_sv:
            self.t_sv, self.t_sv_t, self.t_sv_ok = svus, now, False
        elif not self.t_sv_ok and now - self.t_sv_t > 0.6:
            self.t_sv_ok = True
            self.note("Servo đã tắt xung (không giữ vị trí)." if svus == 0 else f"Servo đã đến góc {angle:.0f}°.", "info")
        self.set_status("sv", "Tắt xung" if svus == 0 else f"Góc {angle:.0f}° ({svus} µs)", theme.TEXT_MUTED if svus == 0 else LEVEL_COLORS["run"])
        for k, name in enumerate(ENC_NAMES):
            if v[k] < 0:
                no_magnet = v[k] < -1.5
                self.enc_ref[k], self.enc_mv[k] = None, False
                if self.enc_warned[k] != v[k]:
                    self.enc_warned[k] = v[k]
                    if no_magnet:
                        self.note(f"{name}: AS5600 trả lời nhưng không thấy nam châm (loại nam châm, khoảng cách 0,5–3 mm, đúng tâm).", "err")
                    else:
                        self.note(f"{name}: AS5600 không trả lời – kiểm tra dây {ENC_WIRES[k]}, nguồn 3V3 (và đã nạp firmware mới chưa).", "err")
                self.set_status(f"enc{k}", "Không thấy nam châm" if no_magnet else "AS5600 không trả lời", LEVEL_COLORS["err"])
                continue
            if self.enc_warned[k]:
                self.enc_warned[k] = 0.0
                self.note(f"{name}: đã đọc được lại.", "ok")
            ref = self.enc_ref[k]
            if ref is None:
                self.enc_ref[k] = v[k]
            elif abs(angle_diff(v[k], ref)) > 2.0:
                self.enc_ref[k], self.enc_t[k] = v[k], now
                if not self.enc_mv[k]:
                    self.enc_mv[k] = True
                    self.note(f"{name} bắt đầu quay.", "run")
            elif self.enc_mv[k] and now - self.enc_t[k] > 0.8:
                self.enc_mv[k] = False
                self.note(f"{name} đã dừng tại {self.encoders[k].cur:.1f}°.", "info")
            self.set_status(f"enc{k}", f"{self.encoders[k].cur:.1f}° – {'đang quay' if self.enc_mv[k] else 'đứng yên'}",
                            LEVEL_COLORS["run"] if self.enc_mv[k] else theme.TEXT_MUTED)

    # ------------------------------------------------------------------ #
    # Actions
    # ------------------------------------------------------------------ #

    def emergency(self) -> None:
        self.sweep_check.setChecked(False)
        self.abort_autotest()
        if self._send is not None:
            self._send("STOP")
        self.z_slider.blockSignals(True)
        self.z_slider.setValue(0)
        self.z_slider.blockSignals(False)
        self.note("DỪNG: đã gửi STOP (dừng ngay 2 động cơ khớp và động cơ Z).", "warn")

    def on_safe(self, on: bool) -> None:
        if self.send(f"LIMSAFE {1 if on else 0}"):
            self.note(f"Tự dừng động cơ bước khi chạm công tắc: {'BẬT' if on else 'TẮT'}.", "info")

    def z_cmd(self, what: str, *, direction: int = 0) -> None:
        """``ST 3 <what>``; STOP / HALT are always allowed (they only stop Z)."""
        stopping = what in ("STOP", "HALT")
        if stopping:
            self.z_slider.blockSignals(True)
            self.z_slider.setValue(0)
            self.z_slider.blockSignals(False)
        if direction:
            self._z_dir = direction
        self.send(f"ST 3 {what}", always=stopping)

    def z_run(self, speed: int, *, from_slider: bool = False) -> None:
        """Run Z at ``speed`` steps/s (+ = raise, 0 = slow down to a stop)."""
        if not from_slider:
            self.z_slider.blockSignals(True)
            self.z_slider.setValue(int(speed))
            self.z_slider.blockSignals(False)
        self.z_label.setText(f"Tốc độ đặt: {int(speed):+d} xung/s")
        if speed:
            self._z_dir = 1 if speed > 0 else -1
        self.send(f"ST 3 RUN {int(speed)}", always=speed == 0)

    def on_z_slider(self, value: int) -> None:
        if value:
            self._z_dir = 1 if value > 0 else -1
        self.z_label.setText(f"Tốc độ đặt: {value:+d} xung/s")
        self.send_throttled("z", f"ST 3 RUN {value}")

    def note_zstop(self, text: str) -> None:
        """``ZSTOP,top|bottom|leave,<pos>``: the firmware stopped Z on a switch."""
        p = text.split(",")
        why, pos = (p[1] if len(p) > 1 else ""), (p[2] if len(p) > 2 else "?")
        self.z_slider.blockSignals(True)
        self.z_slider.setValue(0)
        self.z_slider.blockSignals(False)
        expected = {1: "top", -1: "bottom"}.get(self._z_dir)
        if why == "leave":
            self.note("Z đã dừng: chạy mãi mà công tắc phía sau vẫn chạm – Z đang chạy NGƯỢC chiều. "
                      "Đổi electrical.z_axis.raise_dir_high (tab Cấu hình chung) rồi thử lại.", "err")
        elif why in ("top", "bottom") and expected is not None and why != expected:
            self.note(f"Z dừng ở công tắc {'TRÊN' if why == 'top' else 'DƯỚI'} trong khi lệnh là "
                      f"{'NÂNG' if self._z_dir > 0 else 'HẠ'}: chiều DIR bị ngược, đổi electrical.z_axis.raise_dir_high.", "err")
        elif why in ("top", "bottom"):
            self.note(f"Z tự dừng: chạm công tắc {'TRÊN' if why == 'top' else 'DƯỚI'} (vị trí {pos} xung).", "ok")
        else:
            self.note(f"Z dừng: {text}", "warn")

    def on_servo(self, value: int) -> None:
        self.sv_label.setText(f"{value}°")
        if not self._sweep_timer.isActive():
            self.send_throttled("sv", f"SV {value:.1f}")

    def set_sv(self, angle: float) -> None:
        self.sv_slider.blockSignals(True)
        self.sv_slider.setValue(int(round(angle)))
        self.sv_slider.blockSignals(False)
        self.sv_label.setText(f"{angle:g}°")
        self.send(f"SV {angle:.1f}")

    def toggle_sweep(self, on: bool) -> None:
        if on and not (self.connected() and self.allowed):
            self.sweep_check.setChecked(False)
            return
        self.note(f"Servo: {'bắt đầu' if on else 'dừng'} quét 0↔180°.", "info")
        if on:
            self.sw_a = float(self.sv_slider.value())
            self._sweep_timer.start()
        else:
            self._sweep_timer.stop()

    def do_sweep(self) -> None:
        if not self.connected() or not self.allowed:
            self.sweep_check.setChecked(False)
            return
        self.sw_a += self.sw_d
        if self.sw_a >= 180:
            self.sw_a, self.sw_d = 180.0, -2.0
        if self.sw_a <= 0:
            self.sw_a, self.sw_d = 0.0, 2.0
        self.sv_slider.blockSignals(True)
        self.sv_slider.setValue(int(self.sw_a))
        self.sv_slider.blockSignals(False)
        self.sv_label.setText(f"{self.sw_a:.0f}°")
        if self._send is not None:
            self._send(f"SV {self.sw_a:.1f}")

    def open_noise(self) -> None:
        if self.noise is None:
            self.noise = NoiseDialog(self)
        self.noise.show()
        self.noise.raise_()

    # ------------------------------------------------------------------ #
    # Automatic test
    # ------------------------------------------------------------------ #

    def run_autotest(self) -> None:
        if self._send is None or not self.connected():
            self.note("Chưa kết nối ESP32: không chạy kiểm tra tự động được.", "err")
            return
        if not self.allowed:
            self.note("Tắt chương trình trước khi kiểm tra tự động.", "warn")
            return
        if self._autotest is not None and self._autotest.running:
            return
        self.auto_table.setRowCount(0)
        send = self._send
        self._autotest = HardwareAutoTest(
            self._bridge.bus, send, self.connected,
            report=lambda name, verdict, detail: self.autoResult.emit(name, verdict, detail),
            note=lambda text, level: self.autoNote.emit(text, level),
            z_move=self._z_move if self.auto_z.isChecked() else None,
            top_index=self._top, bottom_index=self._bottom,
            open_deg=float(self._settings.grasp.open_deg),
            steps=self.auto_steps.value(),
            motion=self.auto_motion.isChecked(),
            z_test=self.auto_z.isChecked(),
        )
        self._autotest.start(lambda: self.autoFinished.emit())
        self.refresh_controls()

    def abort_autotest(self) -> None:
        if self._autotest is not None and self._autotest.running:
            self._autotest.abort()

    def _on_auto_result(self, name: str, verdict: str, detail: str) -> None:
        row = self.auto_table.rowCount()
        self.auto_table.insertRow(row)
        verdict_item = QTableWidgetItem(VERDICT_TEXT.get(verdict, verdict))
        verdict_item.setForeground(QColor(VERDICT_COLOR.get(verdict, theme.TEXT)))
        for column, item in enumerate((QTableWidgetItem(name), verdict_item, QTableWidgetItem(detail))):
            item.setToolTip(detail)
            self.auto_table.setItem(row, column, item)
        self.auto_table.resizeRowsToContents()
        level = {OK: "ok", WARN: "warn", FAIL: "err"}.get(verdict, "info")
        self.note(f"[Tự động] {name}: {VERDICT_TEXT.get(verdict, verdict)} – {detail}", level)

    def _on_auto_finished(self) -> None:
        rows = self.auto_table.rowCount()
        bad = sum(1 for r in range(rows) if self.auto_table.item(r, 1).text() == VERDICT_TEXT[FAIL])
        warn = sum(1 for r in range(rows) if self.auto_table.item(r, 1).text() == VERDICT_TEXT[WARN])
        self.note(f"Kết quả kiểm tra tự động: {rows} mục, {bad} lỗi, {warn} cần xem.", "err" if bad else "warn" if warn else "ok")
        self.refresh_controls()

    def close_tab(self) -> None:
        self._sweep_timer.stop()
        self.abort_autotest()
