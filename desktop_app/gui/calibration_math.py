"""Arithmetic of the Calibration tab (SPEC 4 and phase 5). Pure functions: no Qt.

An AS5600 reports a ratio ``r`` of its supply; the joint angle is ``theta = k * r * 360 + b`` (``electrical.as5600`` of
settings.yaml). Move a joint to two known angles, read ``r`` at each, and ``k`` and ``b`` follow. The result is shown for the
owner to write into settings.yaml: the running program never edits that file (a safety limit must not change unseen).
"""

from __future__ import annotations

_DEGREES_PER_TURN = 360.0  # mathematics: one turn of the sensor spans a ratio of 1


class CalibrationMathError(ValueError):
    """The two readings cannot give a line."""


def fit_as5600(r1: float, angle1_deg: float, r2: float, angle2_deg: float) -> tuple[float, float]:
    """``(k, b)`` of ``theta = k * r * 360 + b`` through the readings ``(r1, angle1)`` and ``(r2, angle2)``."""
    if r1 == r2:
        raise CalibrationMathError("the two readings have the same ratio r: move the joint between them")
    if angle1_deg == angle2_deg:
        raise CalibrationMathError("the two known angles are equal: they must differ")
    k = (angle2_deg - angle1_deg) / ((r2 - r1) * _DEGREES_PER_TURN)
    b = angle1_deg - k * r1 * _DEGREES_PER_TURN
    return k, b
