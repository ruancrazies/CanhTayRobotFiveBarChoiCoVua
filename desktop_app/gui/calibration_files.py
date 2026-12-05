"""Backing up and restoring the board calibration file (SPEC 11.1 Maintenance). Pure file handling: no Qt.

A restore is validated first: a file that is not a usable calibration is refused and the current one stays.
"""

from __future__ import annotations

import json
import logging
import shutil
from pathlib import Path

from desktop_app.vision.calibration import BoardCalibration, CalibrationError, write_document
from desktop_app.vision.intrinsics import intrinsics_in_document

logger = logging.getLogger(__name__)


class CalibrationFileError(RuntimeError):
    """The backup or restore could not be done; the message says why (English, for the log)."""


def backup_calibration(source: Path, destination: Path) -> Path:
    """Copy the calibration file to ``destination`` (a file path). Returns it."""
    if not source.is_file():
        raise CalibrationFileError(f"there is no calibration file at {source}")
    destination.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(source, destination)
    logger.info("calibration backed up: %s -> %s", source, destination)
    return destination


def restore_calibration(backup: Path, target: Path, margin_squares: float) -> BoardCalibration:
    """Replace the calibration file at ``target`` with ``backup`` once ``backup`` proves to be a usable calibration.

    The whole file is restored: the board corners and, when the backup has them, the camera intrinsics (which must be usable too).
    """
    try:
        text = backup.read_text(encoding="utf-8")
    except OSError as exc:
        raise CalibrationFileError(f"cannot read {backup}: {exc}") from exc
    try:
        calibration = BoardCalibration.from_json(text, margin_squares)
        document = json.loads(text)
        intrinsics_in_document(document)  # a damaged intrinsics part refuses the whole backup, not just that part
    except (CalibrationError, ValueError) as exc:
        raise CalibrationFileError(f"{backup} is not a usable calibration: {exc}") from exc
    write_document(target, document)  # atomic write
    logger.info("calibration restored: %s -> %s", backup, target)
    return calibration
