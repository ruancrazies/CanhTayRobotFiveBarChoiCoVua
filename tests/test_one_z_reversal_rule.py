"""There is exactly ONE Z reversal rule, and so exactly ONE setting for its settle time.

``electrical.z_axis.reverse_settle_ms`` is the time Z is braked before the motor is driven the other way. It is used by ZUP, ZDOWN and
the Z part of HOME alike. Stage 4b-4 (S5) was first written with a second setting for the same time (``reversal_settle_ms``, 200 ms)
while stage 4b-1b had already added ``reverse_settle_ms`` (100 ms); the two disagreed on the value and on the timeout. This file fails
the moment two settings describe the same reversal settle time again, in any layer: settings.yaml, the ``assumed`` list, the loader,
the generated config.h, the simulator configuration and the documents.
"""

from __future__ import annotations

import dataclasses
import re
from pathlib import Path
from typing import Iterable, List

import yaml

from desktop_app.hardware.esp32_simulator import SimConfig
from desktop_app.utils.settings import ZAxisConfig

ROOT = Path(__file__).resolve().parent.parent
THE_KEY = "reverse_settle_ms"
THE_CONSTANT = "kZReverseSettleMs"
THE_SIM_FIELD = "z_reverse_settle_s"

RAW = yaml.safe_load((ROOT / "config" / "settings.yaml").read_text(encoding="utf-8"))
DOCS = ("docs/SPEC.md", "docs/CONFIG_REFERENCE.md", "firmware/BRINGUP.md", "firmware/BENCH_CHECKLIST.md")


# Settings that contain "settle" but are about something else (the gripper's wait is not a Z reversal).
UNRELATED = {"grip_settle_ms"}


def reversal_settle_names(names: Iterable[str]) -> List[str]:
    """Every name that is about the reversal or the settle time of a Z reversal (in any spelling)."""
    return sorted({name for name in names if name not in UNRELATED and re.search(r"revers|settle", name, re.IGNORECASE)})


def test_the_detector_catches_a_second_setting_for_the_same_time() -> None:
    assert reversal_settle_names(["full_travel_ms", THE_KEY]) == [THE_KEY]
    assert reversal_settle_names([THE_KEY, "reversal_settle_ms"]) == ["reversal_settle_ms", THE_KEY]
    assert reversal_settle_names(["z_reversal_settle_s", "kZReverseSettleMs"]) == ["kZReverseSettleMs", "z_reversal_settle_s"]
    assert reversal_settle_names(["brake_before_reverse_ms"]) == ["brake_before_reverse_ms"]
    assert reversal_settle_names(["grip_settle_ms"]) == []  # the gripper's wait is not a Z reversal


def test_settings_yaml_has_one_reversal_settle_key_under_z_axis() -> None:
    assert reversal_settle_names(RAW["electrical"]["z_axis"]) == [THE_KEY]
    assert RAW["electrical"]["z_axis"][THE_KEY] == 100  # main's value (4b-1b); phase4b2's 200 ms was dropped


def test_no_other_section_of_settings_yaml_describes_a_z_reversal_settle_time() -> None:
    other = []
    for section, body in RAW.items():
        if not isinstance(body, dict):
            continue
        for key, value in body.items():
            if section == "electrical" and key == "z_axis":
                continue
            names = list(value) if isinstance(value, dict) else [key]
            other += [f"{section}.{key}.{n}" if isinstance(value, dict) else f"{section}.{n}" for n in reversal_settle_names(names)]
    assert other == [], f"a second reversal setting outside electrical.z_axis: {other}"


def test_the_assumed_list_names_the_one_key_once() -> None:
    mine = [key for key in RAW["assumed"] if reversal_settle_names([key.rsplit(".", 1)[-1]])]
    assert mine == [f"electrical.z_axis.{THE_KEY}"]


def test_the_loader_has_one_field_for_it() -> None:
    assert reversal_settle_names(f.name for f in dataclasses.fields(ZAxisConfig)) == [THE_KEY]


def test_the_generated_config_h_has_one_constant_for_it() -> None:
    text = (ROOT / "firmware" / "include" / "config.h").read_text(encoding="utf-8")
    constants = re.findall(r"constexpr\s+\w+\s+(k\w+)\s*=", text)
    assert reversal_settle_names(constants) == [THE_CONSTANT]


def test_the_simulator_configuration_has_one_field_for_it() -> None:
    fields = [f.name for f in dataclasses.fields(SimConfig) if f.name.startswith("z_")]
    assert reversal_settle_names(fields) == [THE_SIM_FIELD]


def test_the_firmware_core_has_one_member_for_it() -> None:
    text = (ROOT / "firmware" / "lib" / "chessbot_core" / "src" / "z_axis.h").read_text(encoding="utf-8")
    members = re.findall(r"\b(\w*(?:revers|settle)\w*)\b\s*;", text, re.IGNORECASE)
    assert reversal_settle_names(members) == [THE_KEY]


def test_the_documents_name_only_that_one_setting() -> None:
    found = {}
    for doc in DOCS:
        text = (ROOT / doc).read_text(encoding="utf-8")
        # a backticked identifier (a setting key, possibly with its section path) that is about the reversal or the settle time
        tokens = re.findall(r"`([A-Za-z_][\w.]*)`", text)
        names = [token.rsplit(".", 1)[-1] for token in tokens if re.search(r"revers.*(ms|_s)$|settle.*(ms|_s)$", token)]
        found[doc] = sorted(set(reversal_settle_names(names)))
    for doc, names in found.items():
        assert names in ([], [THE_KEY]), f"{doc} names {names}, but the one reversal setting is {THE_KEY}"
