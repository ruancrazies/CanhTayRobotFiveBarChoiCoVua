"""Board-to-robot mapping (SPEC 8.1, 6.5): from a few squares measured with the gripper to an offset for every square.

The geometry says where the centre of each square is in the robot frame (``BoardGeometry.square_center``). The real board sits a
little elsewhere: shifted, turned, or a bit larger or smaller than the printed size. The operator measures it by taking the
gripper to the true centre of a few reference squares (normally the four corners a1, h1, h8, a8); every measurement is a pair
"geometric centre -> where the gripper really had to be".

This module fits one affine map (a 2 x 3 matrix: rotation, scale, shear and shift, in the robot frame) through those pairs by
least squares and applies it to the centre of every square. The difference (fitted point minus geometric centre) is the offset
that the CorrectionMap (``correction_map.py``) stores for that square, so the map can be filled for all squares from a handful
of measurements and then refined square by square.

Rules
-----
* Pure NumPy: no Qt, no gui/core/hardware/vision imports (a ``kinematics`` module). The squares and their centres are given by the
  caller (``BoardGeometry``), not written here.
* At least three reference points that are not on one line (an affine map has three unknowns per axis). With more points the
  fit is a least squares one and the residual of every point is reported, so a bad measurement shows.
* Nothing is clipped. The bound on an offset (``correction_map.max_offset_mm``) is the CorrectionMap's to enforce: a fit that
  needs a larger offset is refused there, as a measurement the operator has to look at.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Mapping, Sequence

import numpy as np

from desktop_app.kinematics.five_bar import KinematicsError, Point

AFFINE_UNKNOWNS = 3  # mathematics: an affine map of the plane has three unknowns per axis (x, y, 1)
MIN_REFERENCE_POINTS = AFFINE_UNKNOWNS


class BoardMappingError(KinematicsError):
    """The measurements cannot give a board-to-robot map (too few, collinear, not finite, an unknown square)."""


@dataclass(frozen=True)
class BoardMapping:
    """An affine map from geometric square centres to measured positions, with the quality of the fit.

    Attributes:
        matrix: 2 x 3, ``measured ~ matrix @ (x, y, 1)``.
        residuals_mm: per reference square, the distance between its measured position and where the map puts it.
        rms_mm: root mean square of the residuals (0 with exactly three points).
    """

    matrix: np.ndarray
    residuals_mm: Mapping[str, float]
    rms_mm: float

    def apply(self, point: Point) -> Point:
        x, y = self.matrix @ np.array([point[0], point[1], 1.0])
        return float(x), float(y)

    def offsets(self, centres: Mapping[str, Point]) -> dict[str, Point]:
        """For every square of ``centres``: where the map puts its centre, minus the centre (the offset to store)."""
        found: dict[str, Point] = {}
        for square, centre in centres.items():
            x, y = self.apply(centre)
            found[square] = (x - centre[0], y - centre[1])
        return found


def _finite_point(square: str, point: Point) -> None:
    if len(point) != 2 or not all(
        isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in point
    ):
        raise BoardMappingError(f"{square}: a point is two finite numbers, got {point!r}")


def fit_board_mapping(centres: Mapping[str, Point], measured: Mapping[str, Point]) -> BoardMapping:
    """Fit the affine map from the geometric ``centres`` to the ``measured`` positions of the reference squares.

    Args:
        centres: geometric centre (robot frame, mm) of every reference square, by square name.
        measured: where the gripper really had to be to stand over the true centre of the same squares.

    Raises:
        BoardMappingError: fewer than three squares, a square without a centre, a point that is not finite, or reference squares
            on one line (no map is determined).
    """
    if len(measured) < MIN_REFERENCE_POINTS:
        raise BoardMappingError(f"at least {MIN_REFERENCE_POINTS} reference squares are needed, got {len(measured)}")
    names = sorted(measured)
    for name in names:
        if name not in centres:
            raise BoardMappingError(f"unknown reference square {name!r}")
        _finite_point(name, centres[name])
        _finite_point(name, measured[name])
    source = np.array([[*centres[n], 1.0] for n in names])  # N x 3
    target = np.array([measured[n] for n in names], dtype=float)  # N x 2
    singular = np.linalg.svd(source, compute_uv=False)
    if singular[-1] <= np.finfo(float).eps * singular[0] * len(names):
        raise BoardMappingError("the reference squares lie on one line: they do not determine a map")
    solution, *_ = np.linalg.lstsq(source, target, rcond=None)  # 3 x 2
    matrix = solution.T
    fitted = source @ solution
    distances = np.hypot(*(fitted - target).T)
    residuals = {n: float(d) for n, d in zip(names, distances)}
    rms = float(math.sqrt(float(np.mean(distances**2))))
    return BoardMapping(matrix=matrix, residuals_mm=residuals, rms_mm=rms)
