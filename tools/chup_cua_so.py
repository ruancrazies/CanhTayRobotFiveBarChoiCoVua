"""Chup anh mot cua so dang mo theo mot phan tieu de, vi du:  python tools/chup_cua_so.py "Inventor" inventor.png
Anh duoc luu vao docs/hinh_bao_cao/."""
import ctypes, sys, time
from ctypes import wintypes
from pathlib import Path
from PIL import ImageGrab

user32 = ctypes.windll.user32
try:
    ctypes.windll.shcore.SetProcessDpiAwareness(2)
except Exception:
    user32.SetProcessDPIAware()
key, name = sys.argv[1].lower(), sys.argv[2]
found = []
@ctypes.WINFUNCTYPE(wintypes.BOOL, wintypes.HWND, wintypes.LPARAM)
def cb(hwnd, _):
    if user32.IsWindowVisible(hwnd):
        n = user32.GetWindowTextLengthW(hwnd)
        buf = ctypes.create_unicode_buffer(n + 1); user32.GetWindowTextW(hwnd, buf, n + 1)
        if key in buf.value.lower(): found.append((hwnd, buf.value))
    return True
user32.EnumWindows(cb, 0)
if not found:
    print("khong tim thay cua so", key); sys.exit(1)
hwnd, title = found[0]
user32.ShowWindow(hwnd, 3); user32.SetForegroundWindow(hwnd); time.sleep(1.5)
r = wintypes.RECT(); user32.GetWindowRect(hwnd, ctypes.byref(r))
out = Path(__file__).resolve().parent.parent / "docs" / "hinh_bao_cao" / name
out.parent.mkdir(parents=True, exist_ok=True)
ImageGrab.grab(bbox=(max(r.left, 0), max(r.top, 0), r.right, r.bottom), all_screens=True).save(out)
print("saved", out, title)
