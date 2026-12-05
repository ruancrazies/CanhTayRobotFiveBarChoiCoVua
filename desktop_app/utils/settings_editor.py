"""Edit config/settings.yaml from the Settings tab without losing its comments (pure logic: no Qt).

The file is the single source of truth (SPEC rule 7) and its comments are documentation, so it is edited as TEXT: only the
value part of a ``key: value`` line is replaced, the comment lines and the trailing comments stay. Every edit is checked twice
before anything is written: the new text must parse to exactly the old data plus the requested changes, and it must pass the
same typed loader the program starts with (``load_settings``), so a value the program would refuse never reaches the disk.

Groups (what the tab shows)
---------------------------
* ``important``: every key of ``commander`` and ``link`` (mostly null: the Robot Commander refuses to be built while they are)
  and ``serial.port`` (per machine, saved in config/local.yaml, the only other key the overlay may hold besides ``engine.path``);
* ``firmware``: every key the firmware headers are generated from (``tools.gen_firmware_config.firmware_constants``). The ESP32
  only learns a new value after ``python -m tools.gen_all`` and a flash, so the tab keeps these locked until the operator opens them;
* ``hardware``: the rest of the geometry (l, m, n, k, square, border, ...), the grasp angles and the capture / reserve / park layout.

A key of none of these groups (engine, vision, gui, logging...) is not shown and is never touched.
"""

from __future__ import annotations

import logging
import os
import re
import sys
import tempfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Iterable, Mapping, Optional

import yaml

from desktop_app.utils.settings import (
    DEFAULT_LOCAL_PATH,
    DEFAULT_SETTINGS_PATH,
    REPO_ROOT,
    ConfigError,
    Settings,
    load_raw,
    load_settings,
)
from tools.settings_doc import leaf_paths, read_comments, unit_of, value_at

logger = logging.getLogger(__name__)

GROUP_IMPORTANT = "important"
GROUP_HARDWARE = "hardware"
GROUP_FIRMWARE = "firmware"
GROUPS = (GROUP_IMPORTANT, GROUP_HARDWARE, GROUP_FIRMWARE)

IMPORTANT_PREFIXES = ("commander.", "link.")
HARDWARE_PREFIXES = ("geometry.", "drive.", "grasp.", "layout.", "electrical.z_axis.")  # Z: speeds and raise_dir_high are PC-side
LOCAL_KEYS = ("serial.port",)  # saved in config/local.yaml, never in settings.yaml (per machine)
FIRMWARE_VERSION_KEY = "firmware.version"
BACKUP_SUFFIX = ".bak"

_KEY_LINE = re.compile(r"^(?P<indent> *)(?P<key>[A-Za-z0-9_]+):(?P<gap>[ \t]+)?(?P<rest>.*)$")
_ASSUMED_ITEM = re.compile(r"^(?P<indent> *)- +(?P<key>[A-Za-z0-9_.]+) *(#.*)?$")


class EditError(ValueError):
    """A change cannot be made (unknown key, a value the loader refuses, a line the editor cannot rewrite safely)."""


def firmware_keys() -> frozenset[str]:
    """Every settings key a firmware header is generated from: a new value reaches the ESP32 only after gen_all and a flash."""
    from tools.gen_firmware_config import firmware_constants

    return frozenset(firmware_constants()) | {FIRMWARE_VERSION_KEY}


def group_of(dotted: str, firmware: Optional[frozenset[str]] = None) -> Optional[str]:
    """The group of a key, or ``None`` when the Settings tab does not show it."""
    if dotted in LOCAL_KEYS or dotted.startswith(IMPORTANT_PREFIXES):
        return GROUP_IMPORTANT
    if dotted in (firmware if firmware is not None else firmware_keys()):
        return GROUP_FIRMWARE
    if dotted.startswith(HARDWARE_PREFIXES):
        return GROUP_HARDWARE
    return None


# --------------------------------------------------------------------------- #
# Reading values as text
# --------------------------------------------------------------------------- #


def format_value(value: Any) -> str:
    """A value as the one-line YAML the file holds (``null``, ``true``, ``12.5``, ``[1.0, 2.0]``, ``text``)."""
    if isinstance(value, (list, tuple)):
        return "[" + ", ".join(format_value(item) for item in value) + "]"
    return yaml.safe_dump(value, default_flow_style=True, width=sys.maxsize).strip().removesuffix("...").strip()


def parse_text(text: str) -> Any:
    """What a literal typed in the tab means (``null``, ``0.5``, ``[1, 2]``, ``HIGH``), as the YAML loader reads it."""
    if "\n" in text or "\r" in text:
        raise EditError("a value is written on one line")
    try:
        return yaml.safe_load(text)
    except yaml.YAMLError as exc:
        raise EditError(f"not a valid YAML value: {text!r} ({exc})") from exc


def _split_comment(rest: str) -> tuple[str, str]:
    """``'100.0  # note'`` -> (``'100.0'``, ``'  # note'``); a ``#`` inside quotes is not a comment."""
    quote = ""
    for index, char in enumerate(rest):
        if quote:
            if char == quote:
                quote = ""
        elif char in "\"'":
            quote = char
        elif char == "#" and (index == 0 or rest[index - 1] in " \t"):
            end = len(rest[:index].rstrip())
            return rest[:end], rest[end:]
    return rest.rstrip(), ""


@dataclass(frozen=True)
class _Line:
    index: int
    value: str  # the value text as written
    trailing: str  # the trailing comment with its leading spaces ('' when none)


def scan(text: str) -> dict[str, _Line]:
    """Dotted path of every ``key: value`` line (a one-line value) -> where it is in ``text``. Section lines are not listed."""
    found: dict[str, _Line] = {}
    stack: list[tuple[int, str]] = []
    for number, line in enumerate(text.splitlines()):
        stripped = line.strip()
        if not stripped or stripped.startswith(("#", "-")):
            continue
        match = _KEY_LINE.match(line)
        if not match:
            continue
        indent = len(match["indent"])
        while stack and stack[-1][0] >= indent:
            stack.pop()
        value, trailing = _split_comment(match["rest"])
        if not value:
            stack.append((indent, match["key"]))
        else:
            found[".".join([k for _, k in stack] + [match["key"]])] = _Line(number, value, trailing)
    return found


# --------------------------------------------------------------------------- #
# Editing text
# --------------------------------------------------------------------------- #


def replace_values(text: str, changes: Mapping[str, str]) -> str:
    """``text`` with the value of every key of ``changes`` (dotted key -> YAML literal) replaced; comments are kept.

    Raises:
        EditError: a key has no one-line value in ``text``, or the result does not read back as the old data plus the changes.
    """
    lines = text.splitlines(keepends=True)
    where = scan(text)
    for key in changes:
        if key not in where:
            raise EditError(f"{key}: there is no one-line value with this key to replace")
    for key, literal in changes.items():
        info = where[key]
        original = lines[info.index]
        newline = original[len(original.rstrip("\r\n")):]
        match = _KEY_LINE.match(original.rstrip("\r\n"))
        assert match is not None
        gap = match["gap"] or " "
        lines[info.index] = f"{match['indent']}{match['key']}:{gap}{literal.strip()}{info.trailing}{newline}"
    result = "".join(lines)
    _check_edit(text, result, {key: parse_text(literal) for key, literal in changes.items()})
    return result


def _check_edit(before: str, after: str, expected: Mapping[str, Any]) -> None:
    """The edit changed exactly the requested keys: nothing else moved, and each requested value reads back."""
    try:
        old, new = yaml.safe_load(before), yaml.safe_load(after)
    except yaml.YAMLError as exc:
        raise EditError(f"the edited file is not valid YAML: {exc}") from exc
    for key in set(leaf_paths(old)) | set(leaf_paths(new)):
        if key in expected:
            if value_at(new, key) != expected[key] or type(value_at(new, key)) is not type(expected[key]):
                raise EditError(f"{key}: the value did not read back as {expected[key]!r}")
        elif _get(old, key) != _get(new, key):
            raise EditError(f"{key}: an edit changed a value that was not asked for")
    if (old or {}).get("assumed") != (new or {}).get("assumed"):
        raise EditError("an edit changed the assumed list")


def _get(raw: Mapping[str, Any], dotted: str) -> Any:
    try:
        return value_at(raw, dotted)
    except (KeyError, TypeError):
        return _MISSING


_MISSING = object()


def set_confirmed(text: str, confirmed: Iterable[str], assumed: Iterable[str] = ()) -> str:
    """Take the keys of ``confirmed`` out of the ``assumed:`` list and append those of ``assumed`` that are not in it yet."""
    drop, add = set(confirmed), list(assumed)
    lines = text.splitlines(keepends=True)
    start = next((i for i, line in enumerate(lines) if line.rstrip().startswith("assumed:")), None)
    if start is None:
        raise EditError("settings.yaml has no assumed: list")
    end, kept, present = start + 1, [], set()
    while end < len(lines) and (not lines[end].strip() or _ASSUMED_ITEM.match(lines[end].rstrip("\r\n"))):
        match = _ASSUMED_ITEM.match(lines[end].rstrip("\r\n"))
        if match is None:
            break
        present.add(match["key"])
        if match["key"] not in drop:
            kept.append(lines[end])
        end += 1
    indent = " " * 2
    newline = "\n" if not lines[start].endswith("\r\n") else "\r\n"
    kept += [f"{indent}- {key}{newline}" for key in add if key not in present]
    result = "".join(lines[: start + 1] + kept + lines[end:])
    return result


def set_local_value(text: str, dotted: str, literal: str) -> str:
    """The overlay text with ``dotted`` (``section.key``) set to ``literal``: replaces the line, or adds it to its section."""
    section, _, name = dotted.partition(".")
    if "." in name or not name:
        raise EditError(f"{dotted}: the local overlay editor handles section.key only")
    if dotted in scan(text):
        return replace_values(text, {dotted: literal})
    lines = text.splitlines(keepends=True)
    header = next((i for i, line in enumerate(lines) if _split_comment(line.rstrip("\r\n"))[0] == f"{section}:"), None)
    if header is None:
        body = text if text.endswith("\n") or not text else text + "\n"
        return f"{body}\n{section}:\n  {name}: {literal.strip()}\n"
    lines.insert(header + 1, f"  {name}: {literal.strip()}\n")
    return "".join(lines)


# --------------------------------------------------------------------------- #
# The entries of the tab
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class SettingEntry:
    """One row of the Settings tab."""

    key: str
    group: str
    text: str  # the value as the file writes it
    value: Any
    comment: str
    unit: str
    assumed: bool  # listed in ``assumed:`` (a null value always is)
    local: bool  # lives in config/local.yaml, not settings.yaml


@dataclass(frozen=True)
class SaveResult:
    """What ``SettingsFiles.save`` did."""

    settings: Settings
    changed: tuple[str, ...]
    confirmed: tuple[str, ...]
    firmware_changed: tuple[str, ...]  # changed keys the ESP32 only learns after gen_all and a flash
    firmware_version_bumped: bool
    generated: tuple[str, ...] = ()  # files regenerated (names)
    generate_error: str = ""  # why they could not be (the settings are saved anyway)
    backups: tuple[Path, ...] = field(default=())


Regenerator = Callable[[Path], tuple[str, ...]]


def regenerate_generated_files(settings_path: Path) -> tuple[str, ...]:
    """``python -m tools.gen_all`` for the real settings.yaml; a copy elsewhere (tests, experiments) generates nothing."""
    if settings_path.resolve() != DEFAULT_SETTINGS_PATH.resolve():
        return ()
    from tools import gen_config_reference, gen_firmware_config

    written: list[str] = []
    files = dict(gen_firmware_config.generated_files(settings_path))
    files[gen_config_reference.REFERENCE_PATH] = gen_config_reference.render_reference(settings_path)
    for path, generated in files.items():
        if not path.exists() or path.read_text(encoding="utf-8") != generated:
            _write_atomic(path, generated)
            written.append(str(path.relative_to(REPO_ROOT)))
    return tuple(written)


def _write_atomic(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    handle, temporary = tempfile.mkstemp(dir=path.parent, prefix=path.name + ".", suffix=".tmp")
    try:
        with os.fdopen(handle, "w", encoding="utf-8", newline="\n") as stream:
            stream.write(text)
        os.replace(temporary, path)
    except BaseException:
        Path(temporary).unlink(missing_ok=True)
        raise


class SettingsFiles:
    """settings.yaml (and the per-machine config/local.yaml): read the rows, check a draft, save it."""

    def __init__(
        self,
        settings_path: Path = DEFAULT_SETTINGS_PATH,
        local_path: Path = DEFAULT_LOCAL_PATH,
        *,
        regenerate: Optional[Regenerator] = None,
        environ: Optional[Mapping[str, str]] = None,
    ) -> None:
        self.settings_path = Path(settings_path)
        self.local_path = Path(local_path)
        self._regenerate = regenerate if regenerate is not None else regenerate_generated_files
        self._environ = environ
        self._firmware = firmware_keys()

    # -- reading -------------------------------------------------------------------------------------------------

    def _texts(self) -> tuple[str, str]:
        local = self.local_path.read_text(encoding="utf-8") if self.local_path.exists() else ""
        return self.settings_path.read_text(encoding="utf-8"), local

    def entries(self) -> list[SettingEntry]:
        """Every row of the three groups, in file order (``serial.port`` last)."""
        text, local_text = self._texts()
        raw = load_raw(self.settings_path)
        comments, where, local_where = read_comments(text), scan(text), scan(local_text)
        assumed = set(raw.get("assumed") or [])
        rows: list[SettingEntry] = []
        for key in [*leaf_paths(raw), *[k for k in LOCAL_KEYS if k not in leaf_paths(raw)]]:
            group = group_of(key, self._firmware)
            if group is None:
                continue
            local = key in LOCAL_KEYS
            source = local_where.get(key) if local and key in local_where else where.get(key)
            if source is None:  # a value the file writes on several lines: not editable here
                continue
            value = parse_text(source.value)
            rows.append(
                SettingEntry(
                    key=key,
                    group=group,
                    text=source.value,
                    value=value,
                    comment=comments.get(key, ""),
                    unit=unit_of(key),
                    assumed=key in assumed or value is None,
                    local=local,
                )
            )
        return rows

    # -- checking and saving -------------------------------------------------------------------------------------

    def _edited(self, edits: Mapping[str, str], confirmed: Iterable[str]) -> tuple[str, str, dict[str, str], dict[str, str]]:
        text, local_text = self._texts()
        where = scan(text)
        shown = {entry.key: entry for entry in self.entries()}
        settings_edits: dict[str, str] = {}
        local_edits: dict[str, str] = {}
        for key, literal in edits.items():
            entry = shown.get(key)
            if entry is None:
                raise EditError(f"{key}: not a key of the Settings tab")
            current = (parse_text(entry.text), entry.text)
            if parse_text(literal) == current[0] and type(parse_text(literal)) is type(current[0]):
                continue  # unchanged: the file keeps its own spelling (0x48 stays 0x48)
            (local_edits if entry.local else settings_edits)[key] = literal.strip()
            if not entry.local and key not in where:
                raise EditError(f"{key}: not an editable one-line value")
        if settings_edits:
            text = replace_values(text, settings_edits)
        for key, literal in local_edits.items():
            local_text = set_local_value(local_text, key, literal)
        confirm = [key for key in confirmed if key in shown and shown[key].assumed]
        if confirm:
            for key in confirm:
                value = parse_text(edits[key]) if key in edits else shown[key].value
                if value is None:
                    raise EditError(f"{key}: a value that is null cannot be confirmed on the hardware")
            text = set_confirmed(text, confirm)
        return text, local_text, settings_edits, local_edits

    def preview(self, edits: Mapping[str, str], confirmed: Iterable[str] = ()) -> Settings:
        """The Settings the draft would give, validated exactly as at start-up. Writes nothing.

        Raises:
            EditError / ConfigError: the draft is refused (the message says which key and why).
        """
        text, local_text, _settings_edits, _local_edits = self._edited(edits, confirmed)
        return self._load(text, local_text)

    def _load(self, text: str, local_text: str) -> Settings:
        with tempfile.TemporaryDirectory(prefix="settings-check-") as folder:
            settings_copy, local_copy = Path(folder, self.settings_path.name), Path(folder, self.local_path.name)
            settings_copy.write_text(text, encoding="utf-8")
            if local_text:
                local_copy.write_text(local_text, encoding="utf-8")
            return load_settings(settings_copy, local_path=local_copy, environ=self._environ if self._environ is not None else os.environ)

    def save(self, edits: Mapping[str, str], confirmed: Iterable[str] = ()) -> SaveResult:
        """Check the draft, back up and write the files, regenerate the generated files, return the new Settings.

        The files are written only when the whole draft passed ``load_settings``. A failing regeneration does not undo the save:
        it is reported in ``generate_error`` and ``python -m tools.gen_all`` fixes it.
        """
        confirmed = tuple(confirmed)
        text, local_text, settings_edits, local_edits = self._edited(edits, confirmed)
        new = self._load(text, local_text)
        old_text, old_local = self._texts()
        backups: list[Path] = []
        if text != old_text:
            backups.append(self._backup(self.settings_path))
            _write_atomic(self.settings_path, text)
        if local_text != old_local:
            if self.local_path.exists():
                backups.append(self._backup(self.local_path))
            _write_atomic(self.local_path, local_text)
        generated: tuple[str, ...] = ()
        generate_error = ""
        if text != old_text:
            try:
                generated = self._regenerate(self.settings_path)
            except Exception as exc:  # noqa: BLE001 - any generator failure is reported, the saved settings stay
                generate_error = str(exc)
                logger.error("settings saved, but the generated files could not be written: %s", exc)
        changed = tuple([*settings_edits, *local_edits])
        firmware_changed = tuple(key for key in settings_edits if key in self._firmware)
        logger.info("settings saved: %s", ", ".join(changed) or "only the confirmed list")
        return SaveResult(
            settings=new,
            changed=changed,
            confirmed=confirmed,
            firmware_changed=firmware_changed,
            firmware_version_bumped=FIRMWARE_VERSION_KEY in settings_edits,
            generated=generated,
            generate_error=generate_error,
            backups=tuple(backups),
        )

    @staticmethod
    def _backup(path: Path) -> Path:
        backup = path.with_name(path.name + BACKUP_SUFFIX)
        backup.write_bytes(path.read_bytes())
        return backup


__all__ = [
    "GROUPS",
    "GROUP_FIRMWARE",
    "GROUP_HARDWARE",
    "GROUP_IMPORTANT",
    "ConfigError",
    "EditError",
    "SaveResult",
    "SettingEntry",
    "SettingsFiles",
    "firmware_keys",
    "format_value",
    "group_of",
    "parse_text",
    "regenerate_generated_files",
    "replace_values",
    "scan",
    "set_confirmed",
    "set_local_value",
]
