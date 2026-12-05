"""Encoder noise statistics of the bench-test GUI (thuphancung/hw_tester_gui.py), pure Python (numpy only for the spectrum).

The firmware's ``CAP <ch> <n>`` reads ``n`` raw angles (12 bits) of AS5600 1 or 2 over I2C as fast as it can and sends them back
(``CAPBEGIN,ch,n,dt_us`` / ``CAP,v,v,...`` / ``CAPEND``). ``compute_noise`` turns them into statistics in degrees, a spectrum, hints in
Vietnamese, and ``filter_table`` tries the usual filters on the same data.
"""

from __future__ import annotations

import math
from typing import Optional

try:
    import numpy as np
except Exception:  # noqa: BLE001
    np = None  # type: ignore[assignment]

COUNTS = 4096  # AS5600: 12 bits per turn
LSB_DEG = 360.0 / COUNTS  # 1 LSB = 0.0879 degrees


def sd_of(x: list[float]) -> float:
    m = sum(x) / len(x)
    return math.sqrt(sum((a - m) ** 2 for a in x) / len(x))


def drift(x: list[float]) -> float:
    n = len(x)
    mx = (n - 1) / 2
    my = sum(x) / n
    den = sum((i - mx) ** 2 for i in range(n))
    return (sum((i - mx) * (a - my) for i, a in enumerate(x)) / den) * (n - 1) if den else 0.0


def f_ma(x: list[float], n: int) -> list[float]:
    out: list[float] = []
    q: list[float] = []
    s = 0.0
    for a in x:
        q.append(a)
        s += a
        if len(q) > n:
            s -= q.pop(0)
        out.append(s / len(q))
    return out


def f_med(x: list[float], n: int) -> list[float]:
    out = []
    for i in range(len(x)):
        window = sorted(x[max(0, i - n + 1): i + 1])
        out.append(window[len(window) // 2])
    return out


def f_ema(x: list[float], alpha: float) -> list[float]:
    y, out = x[0], []
    for v in x:
        y += alpha * (v - y)
        out.append(y)
    return out


FILTERS = (
    [("Không lọc", [], 0.0)]
    + [(f"Trung bình trượt N={n}", [("ma", n)], (n - 1) / 2) for n in (4, 8, 16, 32)]
    + [(f"Median N={n}", [("med", n)], (n - 1) / 2) for n in (3, 5, 9)]
    + [(f"EMA α={a}", [("ema", a)], (1 - a) / a) for a in (0.3, 0.1, 0.05)]
    + [("Median 5 + TB trượt 8", [("med", 5), ("ma", 8)], 2 + 3.5), ("Median 5 + EMA 0.1", [("med", 5), ("ema", 0.1)], 2 + 9)]
)
_FN = {"ma": f_ma, "med": f_med, "ema": f_ema}


def filter_table(v: list[float], fs: float) -> list[tuple[str, float, float, float, float, float]]:
    """(name, sigma deg, peak-to-peak deg, sigma reduction %, lag samples, lag ms) of every filter on ``v``."""
    n = len(v)
    settle = min(n // 4, 100)
    base = sd_of(v[settle:])
    rows = []
    for name, pipe, lag in FILTERS:
        y = v
        for kind, p in pipe:
            y = _FN[kind](y, p)  # type: ignore[operator]
        y = y[settle:]
        s = sd_of(y)
        rows.append((name, s, max(y) - min(y), (1 - s / base) * 100 if base > 0 else 0.0, lag, lag * 1000 / fs if fs else 0.0))
    return rows


def unwrap(raws: list[int]) -> list[int]:
    """Raw angles without the jump between 4095 and 0 (a shaft resting near 0 degrees is not noisy)."""
    out = [raws[0]]
    for raw in raws[1:]:
        out.append(out[-1] + (raw - out[-1] + COUNTS // 2) % COUNTS - COUNTS // 2)
    return out


def compute_noise(raws: list[int], dt_us: int) -> dict:
    """Noise statistics (degrees) of raw AS5600 angles; ``raw`` of the result is the unwrapped angle in LSB."""
    n = len(raws)
    raws = unwrap(raws)
    fs = n * 1e6 / dt_us if dt_us > 0 else 0.0
    v = [r * LSB_DEG for r in raws]
    mean = sum(v) / n
    dev = [a - mean for a in v]
    sd = math.sqrt(sum(a * a for a in dev) / n)
    pp = max(v) - min(v)
    dr = drift(v)
    d: dict = dict(
        n=n, fs=fs, raw=raws, v=v, dev=dev, mean=mean, sd=sd, pp=pp, vmin=min(v), vmax=max(v), drift=dr,
        mean_deg=mean % 360.0,
        freqs=None, amp=None, peaks=[], floor=0.0,
    )
    if np is not None and n >= 64 and fs > 0:
        w = np.hanning(n)
        amp = 2 * np.abs(np.fft.rfft(np.array(dev) * w)) / w.sum()
        freqs = np.fft.rfftfreq(n, 1 / fs)
        d["freqs"], d["amp"] = freqs.tolist(), amp.tolist()
        d["floor"] = float(np.median(amp[2:])) if len(amp) > 3 else 0.0
        peaks = [i for i in range(2, len(amp) - 1) if amp[i] > amp[i - 1] and amp[i] >= amp[i + 1]]
        peaks.sort(key=lambda i: -amp[i])
        d["peaks"] = [(float(freqs[i]), float(amp[i])) for i in peaks[:3]]
    hints = []
    if sd < 0.06:
        hints.append(f"Nhiễu rất thấp (σ ≈ {sd / LSB_DEG:.1f} LSB, gần giới hạn của AS5600).")
    elif sd < 0.2:
        hints.append("Nhiễu thấp.")
    elif sd < 0.6:
        hints.append("Nhiễu trung bình.")
    else:
        hints.append("Nhiễu cao.")
    strong = [(f, a) for f, a in d["peaks"] if d["floor"] > 0 and a > 5 * d["floor"]]
    mains = [f for f, a in strong if any(abs(f - m) < 1.5 for m in (50, 100, 150))]
    other = [f for f, a in strong if f not in mains]
    if mains:
        hints.append(f"Có đỉnh phổ ~{mains[0]:.0f} Hz: nhiễu lưới điện 50 Hz (và hài). Đi dây xa dây nguồn/driver, bọc chống nhiễu, thêm tụ lọc.")
    if other:
        hints.append(f"Có đỉnh phổ ~{other[0]:.0f} Hz: thử tắt từng thiết bị (stepper/DC PWM/servo) để tìm nguồn nhiễu.")
    if pp > 9 * sd and pp > 4 * LSB_DEG:
        hints.append("Có xung nhọn (spike): peak-to-peak lớn hơn nhiều so với σ → lọc Median rất hiệu quả.")
    if not strong and sd >= 0.2:
        hints.append("Phổ phẳng: nhiễu băng rộng → dùng trung bình/EMA; kiểm tra khoảng cách nam châm và gắn tụ 100 nF sát VCC/GND của AS5600.")
    if abs(dr) > 2 * sd and abs(dr) > 2 * LSB_DEG:
        hints.append(f"Tín hiệu trôi {dr:+.2f}° trong lúc đo: encoder có thể đang xoay hoặc nguồn 3V3 chưa ổn định. Giữ yên và đo lại.")
    d["hints"] = hints
    return d


def parse_i2c(line: str) -> Optional[tuple[tuple[bool, str], tuple[bool, str]]]:
    """``I2C,enc1=0x36,found1=0x36,enc2=none,found2=none`` -> ``((True, "0x36"), (False, "none"))`` (AS5600 #1, #2: answers,
    devices on its bus); None for another line, also for the ``I2C,ads=...`` of the old firmware with the ADS1115."""
    if not line.startswith("I2C,"):
        return None
    fields: dict[str, str] = {}
    for part in line.split(",")[1:]:
        if "=" in part:
            key, value = part.split("=", 1)
            fields[key.strip()] = value.strip()
    if "enc1" not in fields or "enc2" not in fields:
        return None
    first, second = ((fields[f"enc{k}"] != "none", fields.get(f"found{k}", "none")) for k in (1, 2))
    return first, second


def parse_enc(line: str) -> Optional[dict[str, int]]:
    """``ENC,1,md=1,ml=0,mh=0,agc=90,mag=1800,raw=512`` -> ``{"enc": 1, "md": 1, ...}``; None for another line."""
    parts = line.split(",")
    if parts[0] != "ENC" or len(parts) < 3:
        return None
    try:
        return {"enc": int(parts[1]), **{key: int(value) for key, value in (part.split("=", 1) for part in parts[2:])}}
    except ValueError:
        return None


def angle_diff(a: float, b: float) -> float:
    """``a - b`` in degrees, the short way round (-180..180)."""
    return (a - b + 180.0) % 360.0 - 180.0
