"""The physical dimensions of the five-bar arm: which values the "Kích thước cánh tay" tab edits, what a draft would reach, and how
it is checked and saved (pure logic: no Qt, no chess, no serial).

The values live in ``config/settings.yaml`` (``geometry.*`` and ``drive.*``), the one place the whole project reads them from. A draft
is never trusted: ``ArmDimensionEditor.preview`` runs it through the same typed loader the program starts with, and ``save`` writes
it with the comment-preserving editor of ``desktop_app.utils.settings_editor`` (a ``settings.yaml.bak`` backup is made first).

``check_reach`` answers the question the operator really has after changing a length: can the arm still reach every square, the
rest point and the bin of captured pieces, with the singularity margin ``motion.singularity_margin_deg`` and inside the soft joint
limits ``motion.joint_limits``?
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Mapping, Optional

from desktop_app.kinematics.dimension import BoardGeometry
from desktop_app.kinematics.five_bar import FiveBarKinematics, KinematicsError, Point
from desktop_app.utils.settings import DEFAULT_LOCAL_PATH, DEFAULT_SETTINGS_PATH, Settings

BIN_MARGIN_MM = 45.0  # the bin of captured pieces lies this far beside the board
REST_BEFORE_BOARD_MM = 30.0  # the rest point lies this far in front of the near board edge (toward the motors)
BIN_SEARCH_STEP_MM = 5.0

# Timing of the simulated arm (the chess motion planner and the manual control share them).
DEFAULT_FRAME_S = 1.0 / 30.0
DEFAULT_Z_S = 0.45  # Z travel time, TOP to BOTTOM or back
DEFAULT_GRIP_S = 0.35  # gripper closing or opening
MIN_TRAVEL_S = 0.25

# Names of the two special points in a reach report (the squares use their algebraic names).
REST_NAME = "rest"
BIN_NAME = "bin"

# Point status in a reach report.
REACH_OK = "ok"
REACH_OUT = "out_of_reach"
REACH_SINGULAR = "singular"
REACH_LIMIT = "joint_limit"


@dataclass(frozen=True)
class DimensionField:
    """One editable value: its settings key, label id, spin box range and whether the firmware is generated from it."""

    key: str
    label_id: str
    minimum: float
    maximum: float
    step: float
    decimals: int
    group: str  # "arm", "board", "z" or "drive"
    firmware: bool = False  # a new value reaches the ESP32 only after `python -m tools.gen_all` and a flash
    integer: bool = False


FIELDS: tuple[DimensionField, ...] = (
    DimensionField("geometry.motor_axis_distance_mm", "dim.l", 1.0, 400.0, 0.5, 1, "arm"),
    DimensionField("geometry.driving_link_mm", "dim.m", 10.0, 600.0, 0.5, 1, "arm"),
    DimensionField("geometry.driven_link_mm", "dim.n", 10.0, 800.0, 0.5, 1, "arm"),
    DimensionField("geometry.motor_to_board_edge_mm", "dim.k", 0.0, 600.0, 0.5, 1, "board"),
    DimensionField("geometry.square_size_mm", "dim.s", 5.0, 100.0, 0.5, 1, "board"),
    DimensionField("geometry.board_border_mm", "dim.border", 0.0, 100.0, 0.5, 1, "board"),
    DimensionField("geometry.z_travel_mm", "dim.h", 1.0, 400.0, 0.5, 1, "z"),
    # The bench-test firmware only counts steps: the PC turns them into degrees with drive.*, which must match the TB6600 DIP switches.
    DimensionField("drive.full_steps_per_rev", "dim.full_steps", 1, 1000, 1, 0, "drive", integer=True),
    DimensionField("drive.microstepping", "dim.microstepping", 1, 256, 1, 0, "drive", integer=True),
    DimensionField("drive.gear_ratio", "dim.gear_ratio", 0.01, 100.0, 0.01, 2, "drive"),
    # Final application: the hardware values of the bench-test GUI (thuphancung/hw_tester_gui.py) that the game uses.
    DimensionField("commander.move_speed_deg_s", "dim.move_speed", 1.0, 360.0, 1.0, 1, "motion"),
    DimensionField("commander.acceleration_deg_s2", "dim.acceleration", 5.0, 5000.0, 5.0, 1, "motion"),
    # Z: Nema17 + A4988 (firmware stepper 3). The PC sends the speeds with every Z move: no reflash after a change.
    DimensionField("electrical.z_axis.speed_steps_s", "dim.z_speed", 50, 8000, 50, 0, "zmotor", integer=True),
    DimensionField("electrical.z_axis.eased_speed_steps_s", "dim.z_speed_eased", 50, 8000, 50, 0, "zmotor", integer=True),
    DimensionField("electrical.z_axis.home_speed_steps_s", "dim.z_speed_home", 50, 8000, 50, 0, "zmotor", integer=True),
    DimensionField("electrical.z_axis.accel_steps_s2", "dim.z_accel", 100, 100000, 100, 0, "zmotor", integer=True),
    DimensionField("electrical.z_axis.ease_after_travel_percent", "dim.z_ease_after", 1, 100, 1, 0, "zmotor", integer=True),
    DimensionField("electrical.z_axis.full_travel_ms", "dim.z_full_travel", 100, 60000, 100, 0, "zmotor", integer=True),
    DimensionField("electrical.z_axis.timeout_factor", "dim.z_timeout_factor", 1.0, 10.0, 0.1, 2, "zmotor"),
    DimensionField("electrical.z_axis.reverse_settle_ms", "dim.z_settle", 0, 2000, 10, 0, "zmotor", integer=True),
    DimensionField("grasp.open_deg", "dim.grip_open", 0.0, 180.0, 1.0, 1, "grip"),
    *(DimensionField(f"grasp.close_deg.{p}", f"dim.grip_close_{p}", 0.0, 180.0, 1.0, 1, "grip") for p in "PNBRQK"),
    DimensionField("commander.grip_settle_ms", "dim.grip_settle", 0.0, 5000.0, 50.0, 0, "grip"),
)
FIELD_BY_KEY = {f.key: f for f in FIELDS}
GROUPS = ("arm", "board", "z", "drive", "motion", "zmotor", "grip")


def _get(settings: Settings, dotted: str) -> float:
    value: object = settings
    for name in dotted.split("."):
        value = getattr(value, name)
    return value  # type: ignore[return-value]


def values_of(settings: Settings) -> dict[str, float]:
    """The value of every field in ``settings``."""
    return {f.key: _get(settings, f.key) for f in FIELDS}


def literal(field_: DimensionField, value: float) -> str:
    """The YAML text written for a value: ``200.0`` for a length, ``16`` for a count."""
    if field_.integer:
        return str(int(round(value)))
    return repr(float(round(value, max(field_.decimals, 3))))


# --------------------------------------------------------------------------- #
# Special points (the motion planner uses the same rules)
# --------------------------------------------------------------------------- #


def rest_point_for(geometry: BoardGeometry) -> Point:
    """Where the arm waits: on the Y axis, ``REST_BEFORE_BOARD_MM`` in front of the near board edge."""
    return (0.0, geometry.extent.y_min - REST_BEFORE_BOARD_MM)


def bin_point_for(kinematics: FiveBarKinematics, geometry: BoardGeometry) -> Point:
    """The bin of captured pieces: beside the board (right side), moved toward the board until the arm reaches it."""
    extent = geometry.extent
    y = (extent.y_min + extent.y_max) / 2.0
    x = extent.x_max + BIN_MARGIN_MM
    while x > 0 and not kinematics.is_reachable(x, y):
        x -= BIN_SEARCH_STEP_MM
    return (x, y)


def special_points(settings: Settings, kinematics: FiveBarKinematics, geometry: BoardGeometry) -> tuple[Point, Point]:
    """(rest point, bin point) of the final application: the park position of ``layout.park`` (where every chain of the chess
    game starts and ends) and the first capture slot of ``layout.capture_slots`` (where captured pieces go). Falls back to the
    computed points of the simulation when the layout has none."""
    layout = getattr(settings, "layout", None)
    rest = rest_point_for(geometry)
    bin_point = bin_point_for(kinematics, geometry)
    if layout is not None:
        rest = (float(layout.park.x_mm), float(layout.park.y_mm))
        slots = layout.capture_slots.slots()
        if slots:
            bin_point = (float(slots[0][0]), float(slots[0][1]))
    return rest, bin_point


# --------------------------------------------------------------------------- #
# Reach report
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class PointReach:
    name: str
    x: float
    y: float
    status: str
    alpha_deg: float = math.nan
    beta_deg: float = math.nan
    margin_deg: float = math.nan


@dataclass(frozen=True)
class ReachReport:
    points: tuple[PointReach, ...]
    margin_required_deg: float
    joint_limits: Optional[tuple[float, float, float, float]]  # alpha min, alpha max, beta min, beta max
    rest_point: Point
    bin_point: Point
    problems: tuple[PointReach, ...] = field(default=())

    @property
    def ok(self) -> bool:
        return not self.problems

    @property
    def unreachable(self) -> tuple[PointReach, ...]:
        """Points the arm cannot reach at all: the motion planner refuses such a geometry."""
        return tuple(p for p in self.points if p.status == REACH_OUT)

    def _reached(self) -> list[PointReach]:
        return [p for p in self.points if p.status != REACH_OUT]

    @property
    def alpha_range(self) -> Optional[tuple[float, float]]:
        values = [p.alpha_deg for p in self._reached()]
        return (min(values), max(values)) if values else None

    @property
    def beta_range(self) -> Optional[tuple[float, float]]:
        values = [p.beta_deg for p in self._reached()]
        return (min(values), max(values)) if values else None

    @property
    def min_margin_deg(self) -> Optional[float]:
        values = [p.margin_deg for p in self._reached()]
        return min(values) if values else None

    def squares_with(self, status: str) -> tuple[str, ...]:
        return tuple(p.name for p in self.points if p.status == status)


def classify(
    kinematics: FiveBarKinematics,
    x: float,
    y: float,
    margin_required_deg: float,
    joint_limits: Optional[tuple[float, float, float, float]],
    name: str = "",
) -> PointReach:
    """Can the arm stand at (x, y)? Out of reach first, then the singularity margin, then the soft joint limits."""
    try:
        alpha, beta = kinematics.ik(x, y)
        margin = kinematics.margin_at_point(x, y)
    except KinematicsError:
        return PointReach(name, x, y, REACH_OUT)
    status = REACH_OK
    if margin < margin_required_deg:
        status = REACH_SINGULAR
    elif joint_limits is not None and not within_limits(alpha, beta, joint_limits):
        status = REACH_LIMIT
    return PointReach(name, x, y, status, alpha, beta, margin)


def within_limits(alpha: float, beta: float, limits: tuple[float, float, float, float]) -> bool:
    a_min, a_max, b_min, b_max = limits
    return a_min <= alpha <= a_max and b_min <= beta <= b_max


def joint_limits_of(settings: Settings) -> Optional[tuple[float, float, float, float]]:
    limits = settings.motion.joint_limits
    if not limits.configured:
        return None
    return (limits.alpha_min_deg, limits.alpha_max_deg, limits.beta_min_deg, limits.beta_max_deg)  # type: ignore[return-value]


def check_reach(settings: Settings) -> ReachReport:
    """Reach of the 64 squares, the rest point and the bin for the geometry of ``settings``."""
    kinematics = FiveBarKinematics.from_config(settings)
    geometry = BoardGeometry.from_config(settings)
    margin = settings.motion.singularity_margin_deg
    limits = joint_limits_of(settings)
    rest, bin_point = special_points(settings, kinematics, geometry)
    targets: list[tuple[str, Point]] = [(REST_NAME, rest), (BIN_NAME, bin_point), *geometry.all_square_centers().items()]
    points = tuple(classify(kinematics, x, y, margin, limits, name) for name, (x, y) in targets)
    return ReachReport(
        points=points,
        margin_required_deg=margin,
        joint_limits=limits,
        rest_point=rest,
        bin_point=bin_point,
        problems=tuple(p for p in points if p.status != REACH_OK),
    )


# --------------------------------------------------------------------------- #
# Checking and saving a draft
# --------------------------------------------------------------------------- #


class ArmDimensionEditor:
    """Check a draft of the dimensions against the real loader, and save it into settings.yaml."""

    def __init__(self, settings_path: Optional[Path] = None, local_path: Optional[Path] = None, *, files: object = None) -> None:
        if files is None:
            from desktop_app.utils.settings_editor import SettingsFiles  # imports tools/, only needed here

            files = SettingsFiles(
                Path(settings_path) if settings_path is not None else DEFAULT_SETTINGS_PATH,
                Path(local_path) if local_path is not None else DEFAULT_LOCAL_PATH,
            )
        self._files = files

    @property
    def settings_path(self) -> Path:
        return Path(self._files.settings_path)  # type: ignore[attr-defined]

    def edits(self, values: Mapping[str, float]) -> dict[str, str]:
        unknown = set(values) - set(FIELD_BY_KEY)
        if unknown:
            raise KeyError(f"not an arm dimension: {', '.join(sorted(unknown))}")
        return {key: literal(FIELD_BY_KEY[key], value) for key, value in values.items()}

    def _changed(self, values: Mapping[str, float]) -> dict[str, float]:
        """Only the values that differ from settings.yaml: an unchanged line keeps its own spelling (``60`` stays ``60``)."""
        current = values_of(self._files.preview({}))  # type: ignore[attr-defined]
        return {key: value for key, value in values.items() if key not in current or abs(float(value) - float(current[key])) > 1e-9}

    def preview(self, values: Mapping[str, float]) -> Settings:
        """The Settings the draft gives, validated as at start-up; nothing is written. Raises ConfigError / EditError."""
        return self._files.preview(self.edits(self._changed(values)))  # type: ignore[attr-defined]

    def save(self, values: Mapping[str, float]):  # -> desktop_app.utils.settings_editor.SaveResult
        """Back up and write settings.yaml (only the changed values), regenerate the generated files, return the SaveResult."""
        return self._files.save(self.edits(self._changed(values)))  # type: ignore[attr-defined]

    def file_values(self) -> dict[str, float]:
        """The values settings.yaml holds right now (it may have changed since the program started)."""
        return values_of(self._files.preview({}))  # type: ignore[attr-defined]
