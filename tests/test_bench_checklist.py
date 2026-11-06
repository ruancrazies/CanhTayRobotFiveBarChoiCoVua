"""firmware/BENCH_CHECKLIST.md is the owner's ordered list for replacing every `assumed:` value (stages S1 to S5)."""

from __future__ import annotations

import re
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[1]
CHECKLIST = (REPO_ROOT / "firmware" / "BENCH_CHECKLIST.md").read_text(encoding="utf-8")
SETTINGS = yaml.safe_load((REPO_ROOT / "config" / "settings.yaml").read_text(encoding="utf-8"))
SECTIONS = ("## 0. Serial link", "## S1. Joints", "## S2. Z axis", "## S3. Gripper servo", "## S4. Sensors", "## S5. Homing, heartbeat, ESTOP")


def _value(dotted: str) -> object:
    node: object = SETTINGS
    for part in dotted.split("."):
        node = node[part]  # type: ignore[index]
    return node


def test_every_assumed_key_is_in_the_checklist() -> None:
    missing = [key for key in SETTINGS["assumed"] if f"`{key}`" not in CHECKLIST]
    assert missing == [], f"BENCH_CHECKLIST.md does not say how to replace: {missing}"


def test_every_settings_key_the_checklist_names_exists() -> None:
    prefixes = ("serial.", "timeouts.", "electrical.", "motion.", "commander.", "link.", "grasp.", "layout.", "drive.", "geometry.")
    named = {token for token in re.findall(r"`([a-z0-9_.]+)`", CHECKLIST) if token.startswith(prefixes)}
    assert named
    for key in sorted(named):
        try:
            _value(key)
        except (KeyError, TypeError):
            raise AssertionError(f"BENCH_CHECKLIST.md names {key!r}, which is not a key of config/settings.yaml") from None


def test_the_sections_come_in_the_order_of_the_stages_and_each_says_how_to_stop() -> None:
    positions = [CHECKLIST.index(title) for title in SECTIONS]
    assert positions == sorted(positions)
    for index, title in enumerate(SECTIONS):
        end = positions[index + 1] if index + 1 < len(positions) else len(CHECKLIST)
        text = CHECKLIST[positions[index]:end]
        assert "Safe stop" in text, title
        assert "| Do this | Expected | Look at / measure | Replace |" in text, title


def test_the_checklist_covers_what_the_owner_asked_to_measure() -> None:
    for topic in (
        "joint1_dir_high_counts_up", "joint2_dir_high_counts_up", "steps per revolution", "max_speed_deg_s", "max_accel_deg_s2", "full_travel_ms",
        "brake", "limit switch", "debounce_ms", "pulse_at_0_deg_us", "angle_min_deg", "joint1_alpha_k", "joint2_beta_b_deg", "step-loss behaviour",
        "heartbeat", "`ESTOP`", "reversal rule", "home_duty_percent", "24 V",
    ):
        assert topic in CHECKLIST, topic


def test_the_checklist_keeps_the_hardware_constants_and_names_the_generator() -> None:
    assert "python -m tools.gen_all" in CHECKLIST and "Do not change the hardware constants" in CHECKLIST
    assert "FW=4b-s5" in CHECKLIST and SETTINGS["firmware"]["version"] == "4b-s5"
    assert str(SETTINGS["drive"]["full_steps_per_rev"] * SETTINGS["drive"]["microstepping"]) == "3200" and "3200" in CHECKLIST  # the steps the text quotes


def test_every_move_the_checklist_asks_for_is_inside_the_soft_limits() -> None:
    """The owner types these lines at the bench: a move outside motion.joint_limits answers error:2 and teaches nothing."""
    limits = SETTINGS["motion"]["joint_limits"]
    moves = re.findall(r"MOVE A=(-?[0-9.]+) B=(-?[0-9.]+)", CHECKLIST)
    assert moves, "the checklist has no MOVE line at all"
    for a, b in moves:
        assert limits["alpha_min_deg"] <= float(a) <= limits["alpha_max_deg"], f"MOVE A={a} is outside the alpha soft limits"
        assert limits["beta_min_deg"] <= float(b) <= limits["beta_max_deg"], f"MOVE B={b} is outside the beta soft limits"
