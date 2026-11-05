"""firmware/BRINGUP.md says what the driver rules look like on the board (phase 4a follow-up)."""

from __future__ import annotations

from pathlib import Path

BRINGUP = (Path(__file__).resolve().parents[1] / "firmware" / "BRINGUP.md").read_text(encoding="utf-8")


def test_the_4a_table_has_the_error_6_rows() -> None:
    assert "`DISABLE`, then `MOVE A=90 B=45 F=20` | `ok`, then `error:6`" in BRINGUP
    assert "(drivers disabled) `HOME`, `HOME AB`, `HOME Z AB` | `error:6` each" in BRINGUP
    assert "(drivers disabled) `HOME Z` | **not** `error:6`" in BRINGUP
    assert "`error:5` comes before `error:6`" in BRINGUP
    assert "MOVE A=90 B=45 F=20` (drivers enabled, no ESTOP) | `error:4`" in BRINGUP


def test_the_4b_section_covers_disable_during_a_pending_wait_and_a_running_home() -> None:
    section = BRINGUP[BRINGUP.index("## 5. What only becomes observable on hardware in stage 4b"):BRINGUP.index("## 6.")]
    assert "while `WAIT` is pending" in section and "**no `done` at all**" in section
    assert "`HOME` running, then `DISABLE`" in section and "**no `done`**" in section
    assert "`HOME Z` running, then `DISABLE`" in section and "then `done`" in section
    assert "`error:3`" in section and "`error:6` (not `error:4`)" in section


def test_the_s1_section_says_what_to_type_what_to_see_and_how_to_stop() -> None:
    section = BRINGUP[BRINGUP.index("## 8. Stage 4b-1, S1: joint motion"):]
    for needle in (
        "FastAccelStepper 0.33.14", "bench_move_without_homing", "Set it back to `false`", "**How to stop safely.**",
        "`POS A=90 B=45 SA=0 SB=0 NA=800 NB=400 Z=TOP`", "`error:3`", "`error:2`", "**no `done`**", "heartbeat",
        "joint1_dir_high_counts_up", "`INFO FW=4b1-s2 PROTO=1`",
    ):
        assert needle in section, needle
    assert "A=1 B=2 F=3" not in BRINGUP  # the old values are outside the joint limits now (error:2)


def test_the_firmware_version_in_the_doc_is_the_one_in_settings() -> None:
    from desktop_app.utils.settings import load_settings

    assert f"FW={load_settings(overlay=False).firmware.version} PROTO=" in BRINGUP


def test_the_s2_section_says_what_to_type_what_to_see_and_how_to_stop() -> None:
    section = BRINGUP[BRINGUP.index("## 9. Stage 4b-1, S2: the Z axis"):]
    for needle in (
        "`INFO FW=4b1-s2 PROTO=1`", "`!alarm:LIMIT_Z`", "`!alarm:Z_TIMEOUT`", "**How to stop safely.**", "`ZSTOP`", "`ZUP`", "`ZDOWN`",
        "D4", "electric brake", "full_travel_ms", "**no** `done`", "`DISABLE` never stops Z", "swap the two motor wires", "heartbeat",
    ):
        assert needle in section, needle
    assert "Z=MID" in section and "Z=TOP" in section and "Z=BOTTOM" in section


def test_the_s3_section_says_what_to_type_what_to_see_and_how_to_stop() -> None:
    from desktop_app.utils.settings import load_settings

    section = BRINGUP[BRINGUP.index("## 10. Stage 4b-2, S3: the gripper"):]
    for needle in (
        f"`INFO FW={load_settings(overlay=False).firmware.version} PROTO=1`", "`GRIP S=90`", "`GRIP S=181`", "`error:2`", "`error:5`",
        "**How to stop safely.**", "D32", "NOT\nconnected to the PWM hardware", "only then connects the pin", "angle_min_deg",
        "pulse_at_0_deg_us", "no twitch", "What to report",
    ):
        assert needle in section, needle


def test_grip_is_no_longer_called_a_stub_in_the_doc() -> None:
    assert "`GRIP S=90` (not in an ESTOP) | `ok`" in BRINGUP
    assert "GRIP S=90` (not in an ESTOP) | `error:1`" not in BRINGUP


def test_the_s4_section_says_what_to_type_what_to_see_and_how_to_stop() -> None:
    from desktop_app.utils.settings import load_settings

    section = BRINGUP[BRINGUP.index("## 11. Stage 4b-3, S4: the sensors"):BRINGUP.index("## 12. ")]
    for needle in (
        "`INFO FW=4b3-s4 PROTO=1`", "`!alarm:SENSOR_FAULT`", "**not** set", "**enabled**", "`RESET`",
        "**How to stop safely.**", "D21", "D22", "0x48", "`error:4`", "`SA`", "`SB`", "joint1_alpha_k", "joint2_beta_b_deg", "python -m tools.gen_all",
        "electrical.ads1115.enabled: false", "What to report", "no_answer_fault_ms", "STEP_LOSS",
    ):
        assert needle in section, needle
    assert "A=0 B=0 SA=... SB=..." in section  # the table row that shows the measured angles


def test_the_s5_section_says_what_to_type_what_to_see_and_how_to_stop() -> None:
    from desktop_app.utils.settings import load_settings

    settings = load_settings(overlay=False)
    section = BRINGUP[BRINGUP.index("## 12. Stage 4b-4, S5"):]
    for needle in (
        f"`INFO FW={settings.firmware.version} PROTO=1`", "`!alarm:HB_TIMEOUT`", "`!alarm:Z_TIMEOUT`", "**How to stop safely.**", "`HOME Z`", "`HOME AB`",
        "reversal rule", "reverse_settle_ms", "home_duty_percent", "home_timeout_factor", "heartbeat_timeout_ms", "full_travel_ms", "`error:4`",
        "`error:6`", "`error:2`", "**not** an ESTOP", "`ZSTOP`", "`ESTOP`", "`RESET`", "What to report", "BENCH_CHECKLIST.md", "step counter",
    ):
        assert needle in section, needle
    assert settings.electrical.z_axis.reverse_settle_ms == 100 and settings.electrical.z_axis.home_duty_percent == 35  # the numbers the text quotes
    assert "(100 ms, assumed)" in section and "35 %" in section and "(3.0)" in section and "(2000 ms)" in section


def test_the_old_sections_no_longer_call_home_a_current_stub() -> None:
    assert "| `HOME`, `HOME Z`, `HOME AB` (drivers enabled) | `error:1` | stub" not in BRINGUP
    assert "superseded by section 12" in BRINGUP
