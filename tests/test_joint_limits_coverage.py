"""The joint soft limits cover every place the arm has to reach (stage 4b-1b).

The soft limits of config/settings.yaml (``motion.joint_limits``) are what the firmware enforces with ``error:2`` on a MOVE.
If one place the planner sends the gripper to needs an angle outside them, that pick would be refused in the middle of a
chain. This test computes the exact alpha and beta of every board square, every capture slot, every reserve slot and the park
position and fails when any of them is outside the limits, so moving a slot or changing a limit cannot break a pick unseen.
"""

from __future__ import annotations

import re
from pathlib import Path

from desktop_app.utils.settings import get_settings
from tests.joint_range_support import MARGIN_DEG, Place, places, required_range, straight_legs

REPO_ROOT = Path(__file__).resolve().parents[1]
LIMITS = get_settings().motion.joint_limits
PLACES = places()


def _outside(place: Place) -> list[str]:
    problems = []
    if not LIMITS.alpha_min_deg <= place.alpha_deg <= LIMITS.alpha_max_deg:
        problems.append(f"alpha {place.alpha_deg:.4f} outside {LIMITS.alpha_min_deg:g}..{LIMITS.alpha_max_deg:g}")
    if not LIMITS.beta_min_deg <= place.beta_deg <= LIMITS.beta_max_deg:
        problems.append(f"beta {place.beta_deg:.4f} outside {LIMITS.beta_min_deg:g}..{LIMITS.beta_max_deg:g}")
    return [f"{place.name} at ({place.xy[0]:g}, {place.xy[1]:g}) mm: " + ", ".join(problems)] if problems else []


def test_the_limits_are_set() -> None:
    assert LIMITS.configured, "motion.joint_limits is null: the firmware would not check MOVE angles at all"


def test_the_firmware_header_carries_the_limits_and_ceilings_exactly_as_doubles() -> None:
    """A float cannot hold -19.3: the firmware would then refuse a MOVE to exactly -19.3, which the PC and the simulator accept.

    The limits and the ceilings are compared with a double read from the wire, so the generated constants are doubles and
    carry exactly the number of settings.yaml.
    """
    motion = get_settings().motion
    wanted = {
        "kJointAlphaMinDeg": LIMITS.alpha_min_deg,
        "kJointAlphaMaxDeg": LIMITS.alpha_max_deg,
        "kJointBetaMinDeg": LIMITS.beta_min_deg,
        "kJointBetaMaxDeg": LIMITS.beta_max_deg,
        "kMaxSpeedDegPerS": motion.max_speed_deg_s,
        "kMaxAccelDegPerS2": motion.max_accel_deg_s2,
    }
    header = (REPO_ROOT / "firmware" / "include" / "config.h").read_text(encoding="utf-8")
    for name, value in wanted.items():
        found = re.search(rf"constexpr (\w+) {name} = ([^;]+);", header)
        assert found, f"{name} is missing from config.h"
        assert found.group(1) == "double", f"{name} is a {found.group(1)}: a float rounds the number of settings.yaml"
        assert float(found.group(2)) == value, f"{name} = {found.group(2)} but settings.yaml says {value!r}"


def test_every_place_is_counted() -> None:
    squares = [p for p in PLACES if p.name.startswith("square ")]
    capture = [p for p in PLACES if p.name.startswith("capture_slot[")]
    reserve = [p for p in PLACES if p.name.startswith("reserve_slot[")]
    settings = get_settings()
    assert len(squares) == settings.geometry.squares_per_side**2 == 64
    assert len(capture) == len(settings.layout.capture_slots.slots()) == 15
    assert len(reserve) == len(settings.layout.reserve_slots.slots()) == 4
    assert [p.name for p in PLACES].count("park") == 1


def test_every_board_square_capture_slot_reserve_slot_and_park_is_inside_the_joint_limits() -> None:
    problems = [line for place in PLACES for line in _outside(place)]
    assert not problems, "these places need an angle the soft limits refuse:\n  " + "\n  ".join(problems)


def test_the_limits_keep_the_owners_margin_around_the_farthest_places() -> None:
    a_min, a_max, b_min, b_max = required_range(PLACES)
    gaps = {
        "alpha low": a_min - LIMITS.alpha_min_deg,
        "alpha high": LIMITS.alpha_max_deg - a_max,
        "beta low": b_min - LIMITS.beta_min_deg,
        "beta high": LIMITS.beta_max_deg - b_max,
    }
    short = {name: round(gap, 4) for name, gap in gaps.items() if gap < MARGIN_DEG}
    assert not short, (
        f"less than {MARGIN_DEG:g} deg between the soft limit and the farthest place: {short}. "
        f"Needed without margin: alpha {a_min:.4f}..{a_max:.4f}, beta {b_min:.4f}..{b_max:.4f}"
    )


def test_every_straight_leg_between_two_places_stays_inside_the_joint_limits() -> None:
    """A straight line in the plane is not a straight line in joint space: it can bulge past both of its end points.

    This sweeps every pair of places (a superset of the legs the planner builds), every point at the trajectory step.
    """
    worst: list[str] = []
    for first, second, joints in straight_legs():
        alphas, betas = joints[:, 0], joints[:, 1]
        if alphas.min() < LIMITS.alpha_min_deg or alphas.max() > LIMITS.alpha_max_deg:
            worst.append(f"{first.name} -> {second.name}: alpha {alphas.min():.3f}..{alphas.max():.3f}")
        if betas.min() < LIMITS.beta_min_deg or betas.max() > LIMITS.beta_max_deg:
            worst.append(f"{first.name} -> {second.name}: beta {betas.min():.3f}..{betas.max():.3f}")
    assert not worst, f"{len(worst)} legs leave the joint limits, for example:\n  " + "\n  ".join(worst[:10])
