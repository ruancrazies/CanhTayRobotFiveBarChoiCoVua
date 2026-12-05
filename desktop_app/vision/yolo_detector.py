"""YOLO detector (SPEC 8.2): turn detections into an ``ObservedGrid``.

The neural network sits behind the small ``DetectorBackend`` protocol, so everything that matters for correctness (the class
contract, the square assignment, the hand and gripper vetoes, the per-square confidence) is plain code that tests drive with
fake detections. ``UltralyticsBackend`` is the real backend; it imports ``ultralytics`` only when a model is loaded.

Class contract: 14 classes in this exact order (the order of classes.yaml and of the trained model): the six white piece
types ``P N B R Q K``, the six black ones ``p n b r q k`` (python-chess symbols), then ``hand`` and ``robot_gripper``. A model
whose class list differs is refused and the old model stays loaded (``ModelError``).

Square assignment: the bottom-centre of the box (the foot of the piece) goes through the homography, never the box centre,
because a tall piece would drift into the neighbouring square. A square with several detections keeps the most confident.

Per-square confidence for the Move Detector:
* a square with a piece detection carries that detection's confidence (a lifted or half hidden piece scores low and is left
  out of the score);
* a square with no detection is empty with full confidence, unless a ``hand`` or ``robot_gripper`` box overlaps it, in which
  case it is untrusted (confidence 0): something may be hiding a piece.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Optional, Protocol, Sequence

import chess
import yaml

from desktop_app.utils.settings import YoloConfig
from desktop_app.vision.calibration import BoardCalibration
from desktop_app.vision.observation import ObservedGrid, SquareObservation

logger = logging.getLogger(__name__)

HAND_CLASS = "hand"
GRIPPER_CLASS = "robot_gripper"
_PIECE_ORDER = (chess.PAWN, chess.KNIGHT, chess.BISHOP, chess.ROOK, chess.QUEEN, chess.KING)
PIECE_CLASSES: tuple[str, ...] = tuple(
    chess.Piece(piece_type, color).symbol() for color in (chess.WHITE, chess.BLACK) for piece_type in _PIECE_ORDER
)
CLASS_NAMES: tuple[str, ...] = PIECE_CLASSES + (HAND_CLASS, GRIPPER_CLASS)


class ModelError(ValueError):
    """The model or its classes file cannot be used; the previous model (if any) stays loaded."""


@dataclass(frozen=True)
class Detection:
    """One box found by the network, in image pixels."""

    class_name: str
    confidence: float
    box: tuple[float, float, float, float]  # x1, y1, x2, y2

    @property
    def foot(self) -> tuple[float, float]:
        """Bottom-centre of the box: where the piece stands."""
        x1, _, x2, y2 = self.box
        return (x1 + x2) / 2.0, y2


class DetectorBackend(Protocol):
    def detect(self, frame: Any) -> Sequence[Detection]:
        """Run the network on one frame (a NumPy image) and return every box it found."""
        ...


def load_class_names(path: Path) -> tuple[str, ...]:
    """Read classes.yaml (a list of names, or a mapping index -> name) and check it against ``CLASS_NAMES``."""
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise ModelError(f"cannot read the classes file {path}: {exc}") from exc
    if isinstance(data, dict) and "names" in data:
        data = data["names"]
    if isinstance(data, dict):
        try:
            data = [data[index] for index in sorted(data)]
        except TypeError as exc:
            raise ModelError(f"{path}: class indexes must be comparable numbers") from exc
    if not isinstance(data, list):
        raise ModelError(f"{path}: expected a list of class names")
    names = tuple(str(name) for name in data)
    check_class_names(names)
    return names


def check_class_names(names: Sequence[str]) -> None:
    """The 14 classes of SPEC 8.2, in that exact order, or ``ModelError`` saying what differs."""
    if tuple(names) == CLASS_NAMES:
        return
    missing = [name for name in CLASS_NAMES if name not in names]
    extra = [name for name in names if name not in CLASS_NAMES]
    detail = f"missing {missing}" if missing else f"unexpected {extra}" if extra else "same classes in a different order"
    raise ModelError(f"the model must have the {len(CLASS_NAMES)} classes in the order {list(CLASS_NAMES)}: {detail}")


class UltralyticsBackend:
    """The real network: an Ultralytics YOLO model (.pt or .onnx). ``ultralytics`` is imported here, when a model is loaded."""

    def __init__(self, model_file: Path, min_confidence: float) -> None:
        if not model_file.exists():
            raise ModelError(f"model file {model_file} does not exist")
        try:
            from ultralytics import YOLO  # local: optional heavy dependency, absent on a machine that only plays with the fallback
        except ImportError as exc:
            raise ModelError("the 'ultralytics' package is not installed") from exc
        try:
            self._model = YOLO(str(model_file))
        except Exception as exc:  # noqa: BLE001 - whatever the library raises for a bad file is a model error
            raise ModelError(f"cannot load {model_file}: {exc}") from exc
        names = self._model.names
        check_class_names([names[index] for index in sorted(names)])
        self._min_confidence = min_confidence

    def detect(self, frame: Any) -> Sequence[Detection]:
        result = self._model.predict(frame, conf=self._min_confidence, verbose=False)[0]
        names = self._model.names
        found: list[Detection] = []
        for box in result.boxes:
            x1, y1, x2, y2 = (float(v) for v in box.xyxy[0].tolist())
            found.append(Detection(str(names[int(box.cls[0])]), float(box.conf[0]), (x1, y1, x2, y2)))
        return found


class YoloDetector:
    """Frame -> ``ObservedGrid``, through a backend and the board calibration."""

    def __init__(self, backend: DetectorBackend, calibration: BoardCalibration, config: YoloConfig) -> None:
        self._backend = backend
        self._calibration = calibration
        self._cfg = config

    def observe(self, frame: Any) -> ObservedGrid:
        return self.grid_from_detections(self._backend.detect(frame))

    def grid_from_detections(self, detections: Sequence[Detection]) -> ObservedGrid:
        best: dict[int, Detection] = {}
        covered: set[int] = set()
        hand = gripper = False
        for det in detections:
            if det.confidence < self._cfg.min_confidence:
                continue
            if det.class_name in (HAND_CLASS, GRIPPER_CLASS):
                squares = self._calibration.squares_under_box(det.box)
                if squares:  # a box that overlaps no square is not over the board
                    covered |= squares
                    hand = hand or det.class_name == HAND_CLASS
                    gripper = gripper or det.class_name == GRIPPER_CLASS
                continue
            if det.class_name not in PIECE_CLASSES:
                logger.warning("ignoring a detection of the unknown class %r", det.class_name)
                continue
            square = self._calibration.square_of(det.foot)
            if square is None:
                continue  # a piece in the capture zone or beside the board
            if square not in best or det.confidence > best[square].confidence:
                best[square] = det

        squares: dict[int, SquareObservation] = {}
        for square in chess.SQUARES:
            det = best.get(square)
            if det is not None:
                squares[square] = SquareObservation(chess.Piece.from_symbol(det.class_name), det.confidence)
            elif square in covered:
                squares[square] = SquareObservation(None, 0.0)  # hidden by a hand or the gripper: unknown, not empty
            else:
                squares[square] = SquareObservation(None, 1.0)
        return ObservedGrid(squares, hand_on_board=hand, gripper_on_board=gripper)


def load_backend(model_file: Optional[Path], config: YoloConfig) -> DetectorBackend:
    """Load the configured model. ``None`` / a bad model raises ``ModelError`` (msg.model_load_error; offer the fallback)."""
    if model_file is None:
        raise ModelError("no model file is configured (vision.yolo.model_file is null)")
    return UltralyticsBackend(model_file, config.min_confidence)
