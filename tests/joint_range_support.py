"""The exact joint angles every place the arm has to reach needs (stage 4b-1b, "joint soft limits").

The places are the ones the planner can send the gripper to: the 64 square centres, the capture slots, the reserve slots and
the park position. Each one goes through the same code the planner uses (``BoardGeometry``, ``Zones.from_settings`` and the
closed-form inverse kinematics), so the numbers cannot drift from what is really commanded.

``python -m tests.joint_range_support`` prints the table and the limits the 5 degree margin asks for.
"""

from __future__ import annotations

import itertools
import logging
from dataclasses import dataclass
from typing import Iterator, Optional

import numpy as np

from desktop_app.kinematics.dimension import BoardGeometry, Workspace, Zones
from desktop_app.kinematics.five_bar import FiveBarKinematics, Point
from desktop_app.kinematics.trajectory import straight_line_points
from desktop_app.utils.settings import Settings, get_settings

# The owner's margin: the soft limits sit this far outside the angle of the farthest point (stage 4b-1b).
MARGIN_DEG = 5.0


@dataclass(frozen=True)
class Place:
    name: str  # "square a1", "capture_slot[3]", "reserve_slot[0]", "park"
    xy: Point  # mm, robot frame
    alpha_deg: float
    beta_deg: float


def places(config: Optional[Settings] = None) -> list[Place]:
    """Every square, capture slot, reserve slot and the park position, with its exact joint angles."""
    cfg = config if config is not None else get_settings()
    model = FiveBarKinematics.from_config(cfg)
    board = BoardGeometry.from_config(cfg)
    previous = logging.getLogger("desktop_app.kinematics.dimension").disabled  # the "still assumed" warning is not news here
    logging.getLogger("desktop_app.kinematics.dimension").disabled = True
    try:
        zones = Zones.from_settings(board, Workspace(model), cfg)
    finally:
        logging.getLogger("desktop_app.kinematics.dimension").disabled = previous
    named: list[tuple[str, Point]] = [(f"square {name}", xy) for name, xy in board.all_square_centers().items()]
    named += [(f"capture_slot[{i}]", xy) for i, xy in enumerate(zones.capture_zone)]
    named += [(f"reserve_slot[{i}]", xy) for i, xy in enumerate(zones.reserve_zone)]
    named.append(("park", zones.park_position))
    return [Place(name, xy, *model.ik(*xy)) for name, xy in named]


def straight_legs(config: Optional[Settings] = None) -> Iterator[tuple[Place, Place, np.ndarray]]:
    """Every straight line between two places, as the (N, 2) joint angles of its points (a superset of what the planner builds)."""
    cfg = config if config is not None else get_settings()
    model = FiveBarKinematics.from_config(cfg)
    step = cfg.motion.trajectory_step_mm
    for first, second in itertools.combinations(places(cfg), 2):
        points = straight_line_points(first.xy, second.xy, step)
        yield first, second, np.array([model.ik(float(x), float(y)) for x, y in points], dtype=float)


def required_range(found: list[Place]) -> tuple[float, float, float, float]:
    """(alpha_min, alpha_max, beta_min, beta_max) the places need, without any margin."""
    return (
        min(p.alpha_deg for p in found),
        max(p.alpha_deg for p in found),
        min(p.beta_deg for p in found),
        max(p.beta_deg for p in found),
    )


if __name__ == "__main__":  # pragma: no cover - a helper for the person editing settings.yaml
    found = places()
    for place in found:
        print(f"{place.name:18} x={place.xy[0]:8.2f} y={place.xy[1]:8.2f}  alpha={place.alpha_deg:9.4f}  beta={place.beta_deg:9.4f}")
    a_min, a_max, b_min, b_max = required_range(found)
    print(f"\nneeded: alpha {a_min:.4f} .. {a_max:.4f}   beta {b_min:.4f} .. {b_max:.4f}")
    print(
        f"with {MARGIN_DEG:g} deg margin: alpha {a_min - MARGIN_DEG:.4f} .. {a_max + MARGIN_DEG:.4f}   "
        f"beta {b_min - MARGIN_DEG:.4f} .. {b_max + MARGIN_DEG:.4f}"
    )
