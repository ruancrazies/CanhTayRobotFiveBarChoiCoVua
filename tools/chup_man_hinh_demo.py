"""Chup anh cac tab cua phan mem o che do demo de dua vao bao cao.

Chay tu thu muc chessrobot_final:  python -m tools.chup_man_hinh_demo
Anh duoc luu vao docs/hinh_bao_cao/tab_XX.png roi chuong trinh tu thoat.
"""
from __future__ import annotations

import sys
from pathlib import Path

from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QApplication

from desktop_app.core.event_bus import EventBus
from desktop_app.core.fsm import Fsm
from desktop_app.core.game_state import GameState
from desktop_app.utils.settings import DEFAULT_SETTINGS_PATH, REPO_ROOT, load_settings
from desktop_app.utils.settings_editor import SettingsFiles
from fivebar_app.arm_motion import ArmMotionPlanner
from fivebar_app.arm_setup import ArmDimensionEditor
from fivebar_app.session import FiveBarSession
from final_app.gui.app import build_window, ensure_application

OUT = REPO_ROOT / "docs" / "hinh_bao_cao"


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    settings = load_settings(None)
    planner = ArmMotionPlanner.from_settings(settings)
    files = SettingsFiles(DEFAULT_SETTINGS_PATH, regenerate=lambda _p: ())
    bus = EventBus()
    game = GameState(bus=bus)
    fsm = Fsm(game, bus)
    session = FiveBarSession(bus, fsm, game, settings, planner)
    session.start()
    app = ensure_application(sys.argv)
    window = build_window(bus, settings, lambda: session.game, planner, settings_files=files,
                          editor=ArmDimensionEditor(files=files), on_planner=session.set_planner, demo=True)
    window.resize(1500, 950)
    window.show()
    count = window.tabs.count()
    state = {"i": 0}

    def shoot() -> None:
        i = state["i"]
        window.grab().save(str(OUT / f"tab_{i:02d}.png"))
        print("saved", OUT / f"tab_{i:02d}.png", window.tabs.tabText(i))
        state["i"] = i + 1
        if state["i"] >= count:
            QTimer.singleShot(300, app.quit)
            return
        window.tabs.setCurrentIndex(state["i"])
        QTimer.singleShot(2500, shoot)

    window.tabs.setCurrentIndex(0)
    QTimer.singleShot(6000, shoot)
    try:
        return int(app.exec())
    finally:
        session.stop()


if __name__ == "__main__":
    sys.exit(main())
