"""Hieu chinh encoder AS5600 cua mot dong co buoc, de may tinh bu goc dung.

    python -m tools.hieu_chinh_encoder --motor 1

PHAI THAO TAY MAY: dong co quay TRON MOT VONG roi quay ve. Dong app truoc. Ctrl+C de dung.
Dong co khong tai khong mat buoc, nen so xung cho biet goc that; encoder lech bao nhieu o tung goc
thi luu vao data/calibration/encoder_table.json tren may tinh (ESP32 khong tinh toan).
"""

from __future__ import annotations

import argparse
import csv
import time
from pathlib import Path

import numpy as np

from fivebar_app.angle_servo import CAL_N, EncoderTable, save_table
from tools.do_dong_co import parse_stat

STEPS = 3200
BINS = CAL_N
SPEED = 200
ACCEL = 400
DEG = 360.0 / STEPS
MAX_BAD = 0.05  # so dong hong (mat tin hieu, so doc nhay le loi) duoc bo qua; nhieu hon thi khong tin so lieu
SPIKE_DEG = 2.0
DATA = Path(__file__).resolve().parent.parent / "data"


class CalError(RuntimeError):
    pass


def wrap(deg):
    return (deg + 180.0) % 360.0 - 180.0


def clean(rows, name: str):
    """Bo dong mat tin hieu va so doc nhay le loi. CalError neu qua nhieu, hoac mat lien tuc."""
    lost = [k for k, r in enumerate(rows) if r[1] < 0]
    limit = MAX_BAD * len(rows)
    if len(lost) > limit:
        raise CalError(f"lượt {name}: encoder mất tín hiệu {len(lost)}/{len(rows)} lần, lần đầu ở {abs(rows[lost[0]][0] - rows[0][0]) * DEG:.0f} độ")
    good = [r for r in rows if r[1] >= 0]
    pos = np.array([r[0] for r in good], float)
    enc = np.array([r[1] for r in good], float)
    # phan con lai sau khi tru chuyen dong thay doi cham; so doc hong nhay ra khoi trung vi cua 5 dong lien tiep
    sign = 1.0 if np.sum(wrap(np.diff(enc)) * np.sign(np.diff(pos))) > 0 else -1.0
    rest = wrap(enc - sign * pos * DEG)
    window = np.stack([np.roll(rest, k) for k in range(-2, 3)])
    off = np.abs(wrap(rest - (rest + np.median(wrap(window - rest), axis=0))))
    spike = off > SPIKE_DEG
    spike[:2] = spike[-2:] = False
    if spike.sum() > limit:
        first = abs(pos[np.argmax(spike)] - pos[0]) * DEG
        raise CalError(f"lượt {name}: số đọc nhảy {int(spike.sum())}/{len(good)} lần, lần đầu ở {first:.0f} độ: dây bị nhiễu hoặc nam châm lắc")
    return [r for r, bad in zip(good, spike) if not bad], len(lost), int(spike.sum())


def unwrap(rows) -> tuple[np.ndarray, np.ndarray]:
    pos = np.array([r[0] for r in rows], float)
    enc = np.degrees(np.unwrap(np.radians([r[1] for r in rows])))
    return pos - pos[0], enc


def build(forward, back) -> tuple[list[int], int, float]:
    """(bang 1/100 do, chieu, sai so con lai) tu hai luot (vi tri, goc encoder). CalError neu so lieu khong tin duoc."""
    forward, back = clean(forward, "đi")[0], clean(back, "về")[0]
    pf, ef = unwrap(forward)
    pb, eb = unwrap(back)
    pb = pb + STEPS
    if pf[-1] != STEPS or pb[-1] != 0:
        raise CalError("động cơ không chạy đủ số xung")
    sign = 1 if ef[-1] > ef[0] else -1
    turn_f, turn_b = sign * (ef[-1] - ef[0]), -sign * (eb[-1] - eb[0])
    for turn in (turn_f, turn_b):
        if abs(turn - 360.0) > 1.0:
            raise CalError(f"một vòng phải là 360 độ nhưng encoder đo được {turn:.1f} độ: động cơ bị trượt hoặc chưa tháo tay máy")
    eb = eb + 360.0 * round((ef[-1] - eb[0]) / 360.0)
    grid = np.arange(0, STEPS, 8.0)

    def curve(p, e):
        keep = np.r_[True, np.diff(p) != 0]
        p, e = p[keep], e[keep]
        order = np.argsort(p)
        return np.interp(grid, p[order], e[order])

    a, b = curve(pf, ef), curve(pb, eb)
    # do tre doc encoder doi dau theo chieu quay: trung binh hai chieu thi het; phan thay doi cua hieu la do tre khong deu / truot
    mid = slice(20, -20)
    gap = (a - b)[mid]
    if np.ptp(gap) > 3.0:
        worst = int(np.argmax(np.abs(gap - np.median(gap)))) + 20
        raise CalError(f"lượt đi và lượt về lệch nhau {np.ptp(gap):.1f} độ, nhiều nhất ở {grid[worst] * DEG:.0f} độ: nam châm hoặc encoder bị lắc, động cơ trượt, hoặc có vật cản")
    enc = (a + b) / 2.0
    if np.any(sign * np.diff(enc) < 0.1 * 8 * DEG):
        raise CalError("góc encoder không tăng đều: nam châm lệch tâm nhiều hoặc quá yếu, cần chỉnh lại nam châm")
    fix = sign * grid * DEG - (enc - enc[0])
    fix -= fix.mean()
    wrapped = enc % 360.0
    order = np.argsort(wrapped)
    centers = np.arange(BINS) * 360.0 / BINS
    table = np.interp(centers, wrapped[order], fix[order], period=360.0)
    table_i = [int(round(v * 100)) for v in table]
    if max(abs(v) for v in table_i) > 4500:
        raise CalError("encoder lệch quá 45 độ: nam châm lắp sai")
    left = fix - np.interp(wrapped, np.r_[centers, 360.0], np.r_[table, table[0]])
    rest = float(np.max(np.abs(left)))
    if rest > 0.7:
        raise CalError(f"sau hiệu chỉnh vẫn còn lệch {rest:.1f} độ")
    return table_i, sign, rest


def main() -> None:
    import serial

    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM3")
    ap.add_argument("--motor", type=int, choices=(1, 2), required=True)
    args = ap.parse_args()
    m = args.motor
    print(f"Động cơ {m} sẽ quay TRỌN MỘT VÒNG rồi quay về, mất khoảng 35 giây.")
    if input("Đã THÁO TAY MÁY và bật nguồn 24V? Gõ  co  rồi Enter: ").strip().lower() not in ("co", "có"):
        raise SystemExit("Chưa chạy.")

    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout, ser.write_timeout = args.port, 115200, 0.2, 1
    ser.dtr = ser.rts = False
    try:
        ser.open()
    except serial.SerialException as exc:
        raise SystemExit(f"Không mở được {args.port}: cắm lại cáp USB và đóng app. ({exc})")

    def line() -> str:
        return ser.readline().decode("ascii", "replace").strip()

    def send(cmd: str, answer: str = "") -> None:
        ser.write((cmd + "\n").encode())
        end = time.monotonic() + 2.0
        while answer and time.monotonic() < end:
            got = line()
            if got.startswith(answer):
                return
            if got.startswith("ERR"):
                raise CalError(f"ESP32 báo {got}")
        if answer:
            raise CalError("ESP32 không trả lời: kiểm tra cáp USB")

    def move(steps: int):
        rows, target, began = [], None, time.monotonic()
        ser.reset_input_buffer()
        still = None
        while time.monotonic() - began < STEPS / SPEED + 10:
            stat = parse_stat(line(), m)
            if stat is None:
                continue
            rows.append((stat[0], stat[2]))
            if target is None:
                target = stat[0] + steps
                send(f"ST {m} MOVE {steps} {SPEED}")
            elif stat[0] == target and stat[1] == 0:
                still = still or time.monotonic()
                if time.monotonic() - still > 0.6:
                    return rows
        raise CalError("động cơ không chạy hết một vòng")

    try:
        time.sleep(1.5)
        send("PING", "PONG")
        for cmd in ("LIMSAFE 0", "STAT 1", f"ST {m} EN 1", f"ST {m} ACC {ACCEL}"):
            send(cmd)
        time.sleep(0.5)
        print("Đang quay đi…", flush=True)
        forward = move(STEPS)
        print("Đang quay về…", flush=True)
        back = move(-STEPS)
        out = DATA / f"hieu_chinh_{m}_{time.strftime('%H%M%S')}.csv"
        with open(out, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["luot", "vi_tri_xung", "encoder_do"])
            w.writerows([("di", *r) for r in forward] + [("ve", *r) for r in back])
        print(f"Đã lưu số liệu: {out}", flush=True)
        for rows, name in ((forward, "đi"), (back, "về")):
            _, lost, spikes = clean(rows, name)
            print(f"Lượt {name}: {len(rows)} dòng, mất tín hiệu {lost}, số đọc nhảy {spikes}", flush=True)
        table, sign, rest = build(forward, back)
        save_table(m, EncoderTable(sign, tuple(table)))
        print(f"XONG: encoder {m} lệch tối đa {max(map(abs, table)) / 100:.1f} độ, sau hiệu chỉnh còn {rest:.2f} độ. Đã lưu trên máy tính.")
    except KeyboardInterrupt:
        print("Đã dừng theo yêu cầu, chưa lưu gì.")
    except (CalError, serial.SerialException, OSError) as exc:
        print(f"KHÔNG hiệu chỉnh được, chưa lưu gì: {exc}")
    finally:
        try:
            ser.write(b"STOP\nLIMSAFE 1\nSTAT 1\n")
            ser.flush()
            ser.close()
        except Exception:  # noqa: BLE001 - cong da mat
            pass


if __name__ == "__main__":
    main()
