"""OpenCV fallback (SPEC 8.4): occupied / white / black per square, no piece types.

Used when no YOLO model can be loaded. The frame is rectified with the board homography (``calibration.rectify``), the centre
of every square (the border of the square is skipped) is compared with an image of the empty board to decide whether it is
occupied, and the brightness of the same patch tells a white piece from a black one.

What it cannot do, and what that means downstream:
* it cannot tell piece types, so every observation is ``color_only``: the Move Detector compares colours only, promotion
  defaults to a queen and asks the operator, and VERIFY cannot check piece types;
* it does not see a hand or the gripper, so ``hand_on_board`` is never set: the operator must keep their hand off the board
  until the move is made, and the N-frame stability rule is the only protection against a hand in the way.

The functions work on the rectified image as a NumPy array (grayscale or colour), so they need no OpenCV themselves.
"""

from __future__ import annotations

import chess
import numpy as np

from desktop_app.utils.settings import FallbackConfig
from desktop_app.vision.observation import ObservedGrid, SquareObservation

_FULL_SCALE = 255.0  # an 8 bit image channel runs from 0 to 255


def _gray(image: np.ndarray) -> np.ndarray:
    """A float image in 0..1: the mean of the colour channels, or the image itself when it is grayscale."""
    array = np.asarray(image, dtype=float)
    if array.ndim == 3:
        array = array.mean(axis=2)
    return array / _FULL_SCALE


class FallbackDetector:
    """Rectified frame + empty-board reference -> ``ObservedGrid`` of colour-only observations."""

    def __init__(self, config: FallbackConfig, empty_reference: np.ndarray, squares_per_side: int) -> None:
        side = config.warp_square_px * squares_per_side
        if empty_reference.shape[0] != side or empty_reference.shape[1] != side:
            raise ValueError(f"the empty-board reference must be {side}x{side} pixels (the rectified board), got {empty_reference.shape[:2]}")
        self._cfg = config
        self._side = squares_per_side
        self._reference = _gray(empty_reference)

    def _patch(self, gray: np.ndarray, square: int) -> np.ndarray:
        size = self._cfg.warp_square_px
        file, rank = chess.square_file(square), chess.square_rank(square)
        row = (self._side - 1 - rank) * size  # rectified y points down: rank 8 is the top row
        col = file * size
        keep = max(1, int(round(size * self._cfg.center_crop_percent / 100.0)))
        offset = (size - keep) // 2
        return gray[row + offset: row + offset + keep, col + offset: col + offset + keep]

    def observe(self, rectified: np.ndarray) -> ObservedGrid:
        gray = _gray(rectified)
        if gray.shape != self._reference.shape:
            raise ValueError(f"expected a rectified image of shape {self._reference.shape}, got {gray.shape}")
        squares: dict[int, SquareObservation] = {}
        threshold = self._cfg.occupied_min_difference
        split = self._cfg.white_min_brightness
        for square in chess.SQUARES:
            patch = self._patch(gray, square)
            difference = float(np.abs(patch - self._patch(self._reference, square)).mean())
            occupied = difference > threshold
            # confidence grows with the distance from the decision threshold: a square right at the threshold is untrusted
            confidence = min(1.0, abs(difference - threshold) / threshold)
            if not occupied:
                squares[square] = SquareObservation(None, confidence)
                continue
            brightness = float(patch.mean())
            color = chess.WHITE if brightness > split else chess.BLACK
            confidence = min(confidence, min(1.0, abs(brightness - split) / split))
            squares[square] = SquareObservation(chess.Piece(chess.PAWN, color), confidence, color_only=True)
        return ObservedGrid(squares)
