"""CorrectionMap: measured offsets of the square centres (SPEC 6.5).

The geometry says where the centre of a square is (``BoardGeometry.square_center``); the real board and the real arm never agree
with it exactly. After the mechanical calibration (phase 5) the operator measures, square by square, how far the gripper lands
from the centre, and records the opposite as the offset of that square. The Move Planner adds the offset to the target of every
pick and place on that square, so the straight-line trajectory, the workspace check, the singularity check and the joint-limit
check all see the corrected point.

Rules
-----
* Pure Python: no Qt, no gui/core/hardware imports (a ``kinematics`` module). The set of valid square names is given by the
  caller (``BoardGeometry.all_square_centers()``), not written here.
* Every offset is bounded by ``correction_map.max_offset_mm`` of settings.yaml (below half a square). A value over the bound is
  refused, never clipped: a clipped number would silently differ from what the operator measured.
* An empty map changes nothing: every offset is (0, 0), so a planner without measurements plans exactly the geometry.
* The file is JSON (``correction_map.file``). It is rewritten atomically (temporary file, then replace), so a crash while saving
  leaves either the old map or the new one. A file that cannot be read or does not fit the board is an error that names the
  problem; it is never replaced by an empty map behind the operator's back.
* Nothing here learns by itself. The operator fills the map in the Maintenance tab (one square at a time: ``set_offset``) and in
  the Calibration tab (four reference squares fitted to all of them: ``set_offsets``, ``board_mapping.py``). Updating the map from
  what the camera sees at VERIFY (``learn``) is open (SPEC 12, phase 8): the vision side does not measure where a piece sits
  inside its square yet.
"""

from __future__ import annotations

import json
import logging
import math
import os
import tempfile
import threading
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional

from desktop_app.kinematics.five_bar import KinematicsError, Point
from desktop_app.utils.settings import Settings, get_settings

logger = logging.getLogger(__name__)

NO_OFFSET: Point = (0.0, 0.0)
FORMAT_VERSION = 1  # of the JSON file; a file with another version is refused, not guessed at


class CorrectionMapError(KinematicsError):
    """A bad offset (unknown square, not finite, over the bound) or a map file that cannot be used."""


class CorrectionMap:
    """Per-square (dx, dy) offsets in millimetres, in the robot frame, added to the centre of the square.

    Thread safe: the GUI thread may reset it while the worker plans.
    """

    def __init__(
        self,
        valid_squares: Iterable[str],
        max_offset_mm: float,
        learn_gain: float,
        offsets: Optional[Mapping[str, Point]] = None,
    ) -> None:
        squares = frozenset(valid_squares)
        if not squares:
            raise CorrectionMapError("a CorrectionMap needs the set of squares it applies to")
        if not (math.isfinite(max_offset_mm) and max_offset_mm > 0):
            raise CorrectionMapError(f"max_offset_mm must be a finite number > 0, got {max_offset_mm!r}")
        if not 0 < learn_gain <= 1:
            raise CorrectionMapError(f"learn_gain must be within (0, 1], got {learn_gain!r}")
        self._squares = squares
        self._max = float(max_offset_mm)
        self._gain = float(learn_gain)
        self._lock = threading.RLock()
        self._offsets: dict[str, Point] = {}
        for square, (dx, dy) in (offsets or {}).items():
            self.set_offset(square, dx, dy)

    @classmethod
    def from_settings(cls, valid_squares: Iterable[str], config: Optional[Settings] = None) -> "CorrectionMap":
        """An empty map with the bound of ``correction_map.max_offset_mm``."""
        cfg = config if config is not None else get_settings()
        return cls(valid_squares, cfg.correction_map.max_offset_mm, learn_gain=cfg.correction_map.learn_gain)

    # ------------------------------------------------------------------ #
    # Reading
    # ------------------------------------------------------------------ #

    @property
    def max_offset_mm(self) -> float:
        return self._max

    @property
    def is_empty(self) -> bool:
        with self._lock:
            return not self._offsets

    def offsets(self) -> dict[str, Point]:
        """A copy of the non-zero offsets, keyed by square name, sorted by name."""
        with self._lock:
            return {square: self._offsets[square] for square in sorted(self._offsets)}

    def offset(self, square: str) -> Point:
        """The offset of ``square``; (0, 0) when none is recorded."""
        self._check_square(square)
        with self._lock:
            return self._offsets.get(square, NO_OFFSET)

    def apply(self, square: str, point: Point) -> Point:
        """``point`` (normally the centre of ``square``) moved by the offset of that square."""
        dx, dy = self.offset(square)
        return (point[0] + dx, point[1] + dy)

    # ------------------------------------------------------------------ #
    # Changing
    # ------------------------------------------------------------------ #

    def set_offset(self, square: str, dx: float, dy: float) -> None:
        """Record the offset of ``square`` (an offset of exactly (0, 0) removes it).

        Raises:
            CorrectionMapError: unknown square, a value that is not a finite number, or a value over the bound (nothing changes).
        """
        self._check_square(square)
        for axis, value in (("dx", dx), ("dy", dy)):
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise CorrectionMapError(f"{square}: {axis} must be a finite number, got {value!r}")
            if abs(value) > self._max:
                raise CorrectionMapError(
                    f"{square}: {axis}={value:g} mm is over the limit of {self._max:g} mm (correction_map.max_offset_mm)"
                )
        with self._lock:
            if dx == 0 and dy == 0:
                self._offsets.pop(square, None)
            else:
                self._offsets[square] = (float(dx), float(dy))

    def set_offsets(self, offsets: Mapping[str, Point], *, replace: bool = False) -> None:
        """Record the offsets of several squares at once, all or nothing.

        With ``replace`` the map becomes exactly ``offsets`` (a square that is not named loses its offset); without it the named
        squares are changed and the others stay. A square given as (0, 0) has no offset afterwards.

        Raises:
            CorrectionMapError: an unknown square, a value that is not a finite number, or one over the bound (nothing changes).
        """
        staged = CorrectionMap(self._squares, self._max, learn_gain=self._gain, offsets=None if replace else self.offsets())
        for square, pair in offsets.items():
            if not (isinstance(pair, (tuple, list)) and len(pair) == len(NO_OFFSET)):
                raise CorrectionMapError(f"{square!r}: an offset is a pair (dx, dy), got {pair!r}")
            staged.set_offset(square, pair[0], pair[1])
        with self._lock:
            self._offsets = staged.offsets()

    def adjust(self, square: str, ddx: float, ddy: float) -> Point:
        """Add (ddx, ddy) to the offset of ``square`` and return the new offset (refused, unchanged, over the bound)."""
        with self._lock:
            dx, dy = self.offset(square)
            self.set_offset(square, dx + ddx, dy + ddy)
            return self.offset(square)

    def learn(self, square: str, error_x_mm: float, error_y_mm: float) -> Point:
        """Take back ``learn_gain`` of a measured landing error and return the new offset of ``square``.

        ``error`` is where the gripper really landed minus where it was aimed (the corrected centre, so the offset already in force is
        included): the new offset is ``old - learn_gain * error``. A result over the bound is refused and the old offset stays.
        Nothing calls this by itself yet: no part of the vision measures where inside a square a piece sits (SPEC 6.5).
        """
        self._check_square(square)
        for value in (error_x_mm, error_y_mm):
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise CorrectionMapError(f"{square}: the landing error must be a finite number, got {value!r}")
        with self._lock:
            dx, dy = self.offset(square)
            self.set_offset(square, dx - self._gain * error_x_mm, dy - self._gain * error_y_mm)
            return self.offset(square)

    def clear(self, square: str) -> None:
        self._check_square(square)
        with self._lock:
            self._offsets.pop(square, None)

    def reset(self) -> None:
        """Forget every offset (Maintenance tab)."""
        with self._lock:
            self._offsets.clear()

    def _check_square(self, square: str) -> None:
        if square not in self._squares:
            raise CorrectionMapError(f"unknown square {square!r}")

    # ------------------------------------------------------------------ #
    # File
    # ------------------------------------------------------------------ #

    def to_dict(self) -> dict[str, Any]:
        with self._lock:
            return {
                "version": FORMAT_VERSION,
                "offsets": {square: [dx, dy] for square, (dx, dy) in self.offsets().items()},
            }

    def load_dict(self, data: object) -> None:
        """Replace the offsets with those of ``data`` (the shape of :meth:`to_dict`). All or nothing.

        Raises:
            CorrectionMapError: a wrong shape or version, an unknown square, or an offset over the bound (nothing changes).
        """
        if not isinstance(data, dict) or data.get("version") != FORMAT_VERSION or not isinstance(data.get("offsets"), dict):
            raise CorrectionMapError(f"not a CorrectionMap (version {FORMAT_VERSION}) with an 'offsets' object")
        staged = CorrectionMap(self._squares, self._max, learn_gain=self._gain)
        for square, pair in data["offsets"].items():
            if not (isinstance(pair, list) and len(pair) == len(NO_OFFSET)):
                raise CorrectionMapError(f"{square!r}: an offset is a list [dx, dy], got {pair!r}")
            staged.set_offset(square, pair[0], pair[1])
        with self._lock:
            self._offsets = staged.offsets()

    def save(self, path: Path) -> None:
        """Write the map to ``path`` atomically (creates the folder)."""
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        text = json.dumps(self.to_dict(), indent=2, sort_keys=True) + "\n"
        handle, temporary = tempfile.mkstemp(dir=path.parent, prefix=path.name + ".", suffix=".tmp")
        try:
            with os.fdopen(handle, "w", encoding="utf-8") as stream:
                stream.write(text)
                stream.flush()
                os.fsync(stream.fileno())  # the bytes are on disk before the rename: a crash leaves the old map or the new one
            os.replace(temporary, path)
        except BaseException:
            Path(temporary).unlink(missing_ok=True)
            raise
        logger.info("CorrectionMap saved to %s (%d offset(s))", path, len(self.offsets()))

    def load(self, path: Path) -> bool:
        """Load ``path`` into this map. Returns False (map left empty) when the file does not exist: no measurements yet.

        Raises:
            CorrectionMapError: the file cannot be read, is not JSON, or does not fit this board (the map is left unchanged).
        """
        path = Path(path)
        try:
            text = path.read_text(encoding="utf-8")
        except FileNotFoundError:
            logger.info("no CorrectionMap file at %s: every offset is zero", path)
            return False
        except OSError as exc:
            raise CorrectionMapError(f"cannot read the CorrectionMap {path}: {exc}") from exc
        try:
            data = json.loads(text)
        except json.JSONDecodeError as exc:
            raise CorrectionMapError(f"the CorrectionMap {path} is not valid JSON: {exc}") from exc
        try:
            self.load_dict(data)
        except CorrectionMapError as exc:
            raise CorrectionMapError(f"the CorrectionMap {path} cannot be used: {exc}") from exc
        logger.info("CorrectionMap loaded from %s (%d offset(s))", path, len(self.offsets()))
        return True
