"""Do xem dong co buoc co mat buoc / khung khong: so so xung ESP32 da phat voi goc encoder doc duoc.

    python -m tools.do_dong_co --motor 1

CANH BAO: lenh nay lam dong co QUAY (mac dinh 400 xung = 45 do, di roi ve). Dong app truoc (app giu cong COM).
Bam Ctrl+C de dung ngay.
"""

from __future__ import annotations

import argparse
import csv
import time
from pathlib import Path

DEG_PER_STEP = 360.0 / 3200.0  # 16 vi buoc, truyen thang 1:1
LOSS_DEG = 3.0  # lech cuoi hanh trinh qua muc nay = mat buoc (SPEC 13)
SPEEDS = (100, 200, 400, 800)
ACCEL = 400

Row = tuple[float, int, float]  # thoi gian (s), vi tri (xung), goc encoder (do)


def angle_diff(a: float, b: float) -> float:
    return (a - b + 180.0) % 360.0 - 180.0


def parse_stat(line: str, motor: int):
    """(vi tri, toc do, goc encoder) cua motor 1 hoac 2; None neu khong phai dong STAT."""
    p = line.strip().split(",")
    if len(p) != 11 or p[0] != "STAT":
        return None
    try:
        return int(p[2 * motor - 1]), int(p[2 * motor]), float(p[6 + motor])
    except ValueError:
        return None


def analyse(rows: list[Row], steps: int) -> dict:
    """rows bat dau luc dung yen va ket thuc luc dung yen."""
    if any(r[2] < 0 for r in rows):
        return {"ok": False, "text": "Encoder mất tín hiệu trong lúc chạy, không kết luận được."}
    turned = 0.0  # cong don tung doan ngan de khong sai khi qua moc 0/360 do
    track = [0.0]
    for a, b in zip(rows, rows[1:]):
        turned += angle_diff(b[2], a[2])
        track.append(turned)
    sent = rows[-1][1] - rows[0][1]
    want = abs(sent) * DEG_PER_STEP
    got = abs(turned)
    lost = want - got
    stuck = 0  # so lan xung van chay (> 2 do) ma encoder gan nhu dung, o giua hanh trinh
    moving = [k for k in range(1, len(rows)) if rows[k][1] != rows[k - 1][1]]
    for k in moving[4:-2]:
        cmd = abs(rows[k][1] - rows[k - 2][1]) * DEG_PER_STEP
        if cmd > 2.0 and abs(track[k] - track[k - 2]) < 0.2 * cmd:
            stuck += 1
    if sent != steps:
        text = f"ESP32 chỉ phát {sent}/{steps} xung: bị dừng giữa chừng (ESP32 khởi động lại hoặc có lệnh dừng)."
        ok = False
    elif abs(lost) > LOSS_DEG:
        text = f"MẤT BƯỚC: cần {want:.1f} độ, chỉ quay {got:.1f} độ (lệch {lost:.1f} độ)."
        ok = False
    elif stuck:
        text = f"KHỰNG {stuck} lần giữa đường, nhưng cuối cùng vẫn tới đúng chỗ (lệch {lost:.1f} độ)."
        ok = False
    else:
        text = f"TỐT: cần {want:.1f} độ, quay {got:.1f} độ (lệch {lost:.1f} độ)."
        ok = True
    return {"ok": ok, "text": text}


def record(ser, motor: int, steps: int, speed: int) -> list[Row]:
    rows: list[Row] = []

    def read():
        line = ser.readline().decode("ascii", "replace").strip()
        if line.startswith("CL,"):
            print(f"     ESP32 bù góc: {line}", flush=True)
        stat = parse_stat(line, motor)
        if stat is not None:
            rows.append((time.monotonic(), stat[0], stat[2]))
        return stat

    ser.reset_input_buffer()
    deadline = time.monotonic() + 2
    while not rows and time.monotonic() < deadline:
        read()
    if not rows:
        raise RuntimeError("ESP32 không gửi STAT")
    target = rows[0][1] + steps
    ser.write(f"ST {motor} MOVE {steps} {speed}\n".encode())
    began = last_move = time.monotonic()
    limit = abs(steps) / speed + speed / ACCEL + 4 + 25  # 25 s: firmware co the dang bu goc
    while time.monotonic() - began < limit:
        before = rows[-1][1]
        stat = read()
        now = time.monotonic()
        if stat is None:
            continue
        if stat[0] != before or stat[1] > 0:
            last_move = now
        # dung yen them 0.6 s de tay may het rung; cho phep 1.5 s de lenh bat dau co tac dung
        if now - last_move > 0.6 and (stat[0] == target or now - began > 1.5):
            break
    return rows


def main() -> None:
    import serial  # chi can khi do that

    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM3")
    ap.add_argument("--motor", type=int, choices=(1, 2), default=1)
    ap.add_argument("--steps", type=int, default=400)
    args = ap.parse_args()
    if not 1 <= args.steps <= 800:
        raise SystemExit("--steps phải từ 1 đến 800 (800 = 90 độ)")

    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout, ser.write_timeout = args.port, 115200, 0.2, 1
    ser.dtr = ser.rts = False  # khong lam ESP32 khoi dong lai
    try:
        ser.open()
    except serial.SerialException as exc:
        raise SystemExit(f"Không mở được {args.port}: cắm lại cáp USB và đóng app. ({exc})")

    out = Path(__file__).resolve().parent.parent / "data" / f"do_dong_co_{args.motor}_{time.strftime('%H%M%S')}.csv"
    bad: list[int] = []
    try:
        time.sleep(1.5)
        for cmd in ("LIMSAFE 0", "STAT 1", f"ST {args.motor} EN 1", f"ST {args.motor} ACC {ACCEL}"):
            ser.write((cmd + "\n").encode())
        with open(out, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["toc_do", "xung_dat", "t_s", "vi_tri_xung", "encoder_do"])
            for speed in SPEEDS:
                for steps in (args.steps, -args.steps):
                    rows = record(ser, args.motor, steps, speed)
                    for t, pos, enc in rows:
                        w.writerow([speed, steps, f"{t - rows[0][0]:.3f}", pos, f"{enc:.2f}"])
                    f.flush()
                    res = analyse(rows, steps)
                    print(f"{speed:4} xung/s, {'đi ' if steps > 0 else 'về'}: {res['text']}", flush=True)
                    if not res["ok"]:
                        bad.append(speed)
                if speed in bad:
                    print("Dừng đo, không tăng tốc độ nữa.")
                    break
    except KeyboardInterrupt:
        print("Đã dừng theo yêu cầu.")
    except (serial.SerialException, RuntimeError) as exc:
        print(f"MẤT KẾT NỐI ESP32 giữa lúc đo: {exc}")
    finally:
        try:
            ser.write(b"STOP\nLIMSAFE 1\n")
            ser.flush()
            ser.close()
        except Exception:  # noqa: BLE001 - cong da mat
            pass
    print(f"Đã lưu số liệu: {out}")


if __name__ == "__main__":
    main()
