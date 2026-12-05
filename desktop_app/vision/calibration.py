"""Board calibration (SPEC 8.1): the homography from the camera image to the 8x8 grid.

The operator clicks the four corners of the playing area (the border is not part of it) in the camera image. From them this
module computes the homography with the direct linear transform (plain NumPy, no OpenCV), maps a point of the image to a
square, and saves the result next to the other calibration data (``vision.calibration`` in settings.yaml).

Board coordinates: ``u`` runs along the files (0 at the left edge of file a, 8 at the right edge of file h) and ``v`` along the
ranks (0 at the near edge of rank 1, 8 at the far edge of rank 8). The four corners are given in the order a1, h1, h8, a8
(the corner of the playing area nearest to each of those squares' outer edge).

The corners are clicked on the image the camera view shows, which is the UNDISTORTED image when camera intrinsics exist
(``undistort.py``); ``intrinsics_id`` records which one, so that a homography is never used on a different image than the one it was
picked on.

One file holds the whole camera calibration (``vision.calibration.file``): the board corners written here and, next to them, the
camera intrinsics of ``intrinsics.py`` (checkerboard, at least 20 poses). Each writer changes only its own keys and keeps the
rest, so saving the corners never loses the intrinsics and the other way round. The board-to-robot mapping (the gripper touching
reference squares) is not a vision matter: it ends up in the CorrectionMap (``kinematics/board_mapping.py``).
"""

from __future__ import annotations

import json
import logging
import os
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Sequence

import numpy as np

logger = logging.getLogger(__name__)

CORNER_ORDER = ("a1", "h1", "h8", "a8")
Point = tuple[float, float]


class CalibrationError(ValueError):
    """The corners cannot give a usable homography, or the calibration file is unusable."""


BOARD_KEYS = ("corner_order", "image_corners", "squares_per_side")  # the keys of the board part of the calibration file
INTRINSICS_KEY = "intrinsics"  # the key of the camera intrinsics part (``intrinsics.py``)
INTRINSICS_ID_KEY = "intrinsics_id"  # board part: the fingerprint of the undistorted image the corners were clicked on (absent = raw)


def read_document(path: Path) -> dict:
    """The calibration file as a JSON object; ``{}`` when there is no file yet.

    Raises:
        CalibrationError: the file cannot be read, is not JSON, or is not a JSON object.
    """
    try:
        text = path.read_text(encoding="utf-8")
    except FileNotFoundError:
        return {}
    except OSError as exc:
        raise CalibrationError(f"cannot read the calibration file {path}: {exc}") from exc
    try:
        data = json.loads(text)
    except json.JSONDecodeError as exc:
        raise CalibrationError(f"the calibration file {path} is not valid JSON: {exc}") from exc
    if not isinstance(data, dict):
        raise CalibrationError(f"the calibration file {path} is not a JSON object")
    return data


def write_document(path: Path, document: dict) -> None:
    """Write the calibration file atomically (a crash leaves the old file, never half of a new one)."""
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=path.parent, prefix=path.name, suffix=".tmp")
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            handle.write(json.dumps(document, indent=2))
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp, path)
    except BaseException:
        Path(tmp).unlink(missing_ok=True)
        raise


def read_document_or_empty(path: Path) -> dict:
    """Like :func:`read_document`, but a damaged file counts as empty (it is about to be replaced by a good write)."""
    try:
        return read_document(path)
    except CalibrationError as exc:
        kept = path.with_name(path.name + ".bad")
        try:
            os.replace(path, kept)  # the damaged file may still hold an intrinsics measurement worth saving by hand
        except OSError as move_exc:
            logger.warning("%s: the damaged file is replaced (it could not be kept as %s: %s)", exc, kept, move_exc)
        else:
            logger.warning("%s: the damaged file is replaced; the old one is kept as %s", exc, kept)
        return {}


def homography_from_points(source: Sequence[Point], target: Sequence[Point]) -> np.ndarray:
    """The 3x3 matrix H with ``target ~ H @ source`` (homogeneous), from four or more point pairs (DLT)."""
    if len(source) != len(target) or len(source) < 4:
        raise CalibrationError("a homography needs at least four point pairs")
    rows: list[list[float]] = []
    for (x, y), (u, v) in zip(source, target):
        rows.append([-x, -y, -1.0, 0.0, 0.0, 0.0, u * x, u * y, u])
        rows.append([0.0, 0.0, 0.0, -x, -y, -1.0, v * x, v * y, v])
    _, singular, vt = np.linalg.svd(np.asarray(rows, dtype=float))
    matrix = vt[-1].reshape(3, 3)
    if abs(matrix[2, 2]) < np.finfo(float).eps or singular[-2] < np.finfo(float).eps:
        raise CalibrationError("the corners are degenerate (collinear or repeated): no homography exists")
    return matrix / matrix[2, 2]


def apply_homography(matrix: np.ndarray, point: Point) -> Point:
    x, y, w = matrix @ np.array([point[0], point[1], 1.0])
    if abs(w) < np.finfo(float).eps:
        raise CalibrationError("the point maps to infinity")
    return float(x / w), float(y / w)


@dataclass(frozen=True)
class BoardCalibration:
    """Image corners of the playing area and the homography derived from them."""

    image_corners: tuple[Point, Point, Point, Point]  # a1, h1, h8, a8 in image pixels
    squares_per_side: int
    margin_squares: float
    image_to_board: np.ndarray  # 3x3, image px -> (u, v) in squares
    board_to_image: np.ndarray  # its inverse
    # fingerprint of the camera intrinsics whose undistorted image the corners were clicked on; None = the raw image (no undistortion,
    # and every file written before undistortion existed)
    intrinsics_id: Optional[str] = None

    @classmethod
    def from_corners(
        cls, corners: Sequence[Point], squares_per_side: int, margin_squares: float, intrinsics_id: Optional[str] = None
    ) -> "BoardCalibration":
        if len(corners) != len(CORNER_ORDER):
            raise CalibrationError(f"expected the four corners {CORNER_ORDER}, got {len(corners)}")
        side = float(squares_per_side)
        board = [(0.0, 0.0), (side, 0.0), (side, side), (0.0, side)]
        image_to_board = homography_from_points(corners, board)
        try:
            board_to_image = np.linalg.inv(image_to_board)
        except np.linalg.LinAlgError as exc:
            raise CalibrationError("the homography cannot be inverted") from exc
        pts = tuple((float(x), float(y)) for x, y in corners)
        return cls(pts, squares_per_side, margin_squares, image_to_board, board_to_image, intrinsics_id)  # type: ignore[arg-type]

    # ------------------------------------------------------------------ mapping

    def to_board(self, point: Point) -> Point:
        """Image pixel -> (u, v) in squares."""
        return apply_homography(self.image_to_board, point)

    def to_image(self, board_point: Point) -> Point:
        """(u, v) in squares -> image pixel."""
        return apply_homography(self.board_to_image, board_point)

    def square_of(self, point: Point) -> Optional[int]:
        """The square (python-chess index: file + 8 * rank) under an image point, or ``None`` when it is off the board.

        A point up to ``margin_squares`` outside the grid still counts and is assigned to the nearest edge square, so a piece
        foot that lies just outside the grid line is not lost.
        """
        u, v = self.to_board(point)
        side = float(self.squares_per_side)
        low, high = -self.margin_squares, side + self.margin_squares
        if not (low <= u < high and low <= v < high):
            return None
        file = min(max(int(np.floor(u)), 0), self.squares_per_side - 1)
        rank = min(max(int(np.floor(v)), 0), self.squares_per_side - 1)
        return file + self.squares_per_side * rank

    def squares_under_box(self, box: tuple[float, float, float, float]) -> frozenset[int]:
        """Every square that the image box (x1, y1, x2, y2) overlaps, judged in board coordinates."""
        x1, y1, x2, y2 = box
        pts = [self.to_board(p) for p in ((x1, y1), (x2, y1), (x2, y2), (x1, y2))]
        us, vs = [p[0] for p in pts], [p[1] for p in pts]
        side = self.squares_per_side
        first_file, last_file = int(np.floor(min(us))), int(np.floor(max(us)))
        first_rank, last_rank = int(np.floor(min(vs))), int(np.floor(max(vs)))
        return frozenset(
            file + side * rank
            for file in range(max(first_file, 0), min(last_file, side - 1) + 1)
            for rank in range(max(first_rank, 0), min(last_rank, side - 1) + 1)
        )

    def in_board_area(self, point: Point) -> bool:
        """True when an image point is over the playing area (the margin included)."""
        return self.square_of(point) is not None

    # ------------------------------------------------------------------ persistence

    def to_dict(self) -> dict:
        data = {
            "corner_order": list(CORNER_ORDER),
            "image_corners": [list(p) for p in self.image_corners],
            "squares_per_side": self.squares_per_side,
        }
        if self.intrinsics_id is not None:  # absent = clicked on the raw image
            data[INTRINSICS_ID_KEY] = self.intrinsics_id
        return data

    def to_json(self) -> str:
        return json.dumps(self.to_dict(), indent=2)

    @classmethod
    def from_json(cls, text: str, margin_squares: float) -> "BoardCalibration":
        try:
            data = json.loads(text)
            if data["corner_order"] != list(CORNER_ORDER):
                raise CalibrationError(f"the file lists the corners as {data['corner_order']}, expected {list(CORNER_ORDER)}")
            corners = [(float(x), float(y)) for x, y in data["image_corners"]]
            intrinsics_id = data.get(INTRINSICS_ID_KEY)
            if intrinsics_id is not None and not isinstance(intrinsics_id, str):
                raise CalibrationError(f"the calibration file has an unusable {INTRINSICS_ID_KEY}")
            return cls.from_corners(corners, int(data["squares_per_side"]), margin_squares, intrinsics_id)
        except (KeyError, TypeError, ValueError) as exc:
            if isinstance(exc, CalibrationError):
                raise
            raise CalibrationError(f"the calibration file is unusable: {exc}") from exc

    def save(self, path: Path) -> None:
        """Write the corners into the calibration file, keeping every other key (the intrinsics) as it is. Atomic."""
        document = read_document_or_empty(path)
        document.pop(INTRINSICS_ID_KEY, None)  # the new corners say for themselves which image they were clicked on
        document.update(self.to_dict())
        write_document(path, document)
        logger.info("board calibration saved to %s", path)

    @classmethod
    def load(cls, path: Path, margin_squares: float) -> Optional["BoardCalibration"]:
        """The saved calibration, or ``None`` when there is none yet (INIT then sends the operator to CALIBRATE).

        A file that holds only the camera intrinsics (the corners are not picked yet) counts as no calibration; any other file
        without the corners (an empty object, say) is damaged.
        """
        if not path.exists():
            return None
        text = path.read_text(encoding="utf-8")
        try:
            document = json.loads(text)
        except json.JSONDecodeError as exc:
            raise CalibrationError(f"the calibration file is unusable: {exc}") from exc
        if isinstance(document, dict) and INTRINSICS_KEY in document and not any(key in document for key in BOARD_KEYS):
            return None
        return cls.from_json(text, margin_squares)


def rectify(image: np.ndarray, calibration: BoardCalibration, square_px: int) -> np.ndarray:
    """A top-down view of the playing area: ``squares_per_side * square_px`` pixels on a side (``cv2.warpPerspective``).

    OpenCV is imported here and only here, so the rest of the vision package works without it.
    """
    import cv2  # local: the pure-logic modules and their tests must not need OpenCV

    side = calibration.squares_per_side * square_px
    scale = np.diag([float(square_px), float(square_px), 1.0])
    # image -> board (squares) -> rectified pixels; the rectified y axis points down, so rank 8 is the top row
    flip = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, float(side)], [0.0, 0.0, 1.0]])
    matrix = flip @ scale @ calibration.image_to_board
    return cv2.warpPerspective(image, matrix, (side, side))
