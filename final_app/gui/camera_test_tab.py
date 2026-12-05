"""The "Kiểm tra camera & YOLO" tab: is the camera giving a picture, and what does the YOLO model see on it?

* the live picture of the camera the program uses (undistorted when camera intrinsics exist, like the detector sees it, or the raw
  picture), its size, frame rate and frame counter;
* any Ultralytics model (``.pt`` / ``.onnx``) of ``data/models/yolo`` or chosen by hand, loaded for the test only: its classes are
  shown and compared with the 14 classes the game needs (12 pieces + ``hand`` + ``robot_gripper``, SPEC 8.2); a model with other
  classes can still be tested here, the game refuses it;
* detection of one picture or continuous detection: boxes, class, confidence, time per picture, count per class;
* with the board calibration of the Calibration tab: the 8x8 grid drawn on the picture, the piece the model sees on every square
  (as the game reads it: the bottom-centre of the box), compared with the starting position;
* the annotated picture can be saved.

Detection here runs only while the program is off, so it never competes with the Move Detector of a game.
"""

from __future__ import annotations

import logging
import threading
import time
from pathlib import Path
from typing import Any, Optional

import chess
from PySide6.QtCore import QPointF, QRectF, Qt, QTimer, Signal
from PySide6.QtGui import QColor, QFont, QImage, QPainter, QPen
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QScrollArea,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from desktop_app.core.fsm import StateChanged
from desktop_app.gui.button_policy import jog_enabled
from desktop_app.gui.camera_view import FrameProvider, image_to_qimage
from desktop_app.utils import theme
from desktop_app.utils.settings import Settings
from desktop_app.vision.calibration import BoardCalibration, CalibrationError
from desktop_app.vision.yolo_detector import CLASS_NAMES, Detection, ModelError, check_class_names
from final_app.gui.bridge import FinalBridge

logger = logging.getLogger(__name__)

REFRESH_MS = 60
BOX_COLORS = {"white": "#ffd54a", "black": "#4cc9ff", "hand": "#ff5b5b", "robot_gripper": "#c77dff", "other": "#9aff8a"}


_PIECE_WORDS = {"pawn": "p", "knight": "n", "bishop": "b", "rook": "r", "queen": "q", "king": "k"}


def piece_symbol(name: str) -> Optional[str]:
    """The python-chess symbol of a class name: ``P`` / ``p`` as the game names them, or ``white_pawn`` / ``black-king`` and the
    like (the shipped weights.pt); None for anything else (hand, gripper, unknown)."""
    if len(name) == 1 and name in "PNBRQKpnbrqk":
        return name
    words = name.lower().replace("-", "_").replace(" ", "_").split("_")
    if len(words) == 2 and words[0] in ("white", "black", "w", "b") and words[1] in _PIECE_WORDS:
        letter = _PIECE_WORDS[words[1]]
        return letter.upper() if words[0] in ("white", "w") else letter
    return None


def _box_color(name: str) -> str:
    if name in ("hand", "robot_gripper"):
        return BOX_COLORS[name]
    symbol = piece_symbol(name)
    if symbol is not None:
        return BOX_COLORS["white"] if symbol.isupper() else BOX_COLORS["black"]
    return BOX_COLORS["other"]


class TestModel:
    """An Ultralytics model loaded for the test (no class check: any model can be looked at)."""

    def __init__(self, path: Path) -> None:
        try:
            from ultralytics import YOLO
        except ImportError as exc:
            raise ModelError("chưa cài gói ultralytics (pip install \"ultralytics>=8.4,<8.5\")") from exc
        if not path.exists():
            raise ModelError(f"không có file {path}")
        try:
            self._model = YOLO(str(path))
        except Exception as exc:  # noqa: BLE001
            raise ModelError(f"không nạp được {path.name}: {exc}") from exc
        names = self._model.names
        self.class_names = tuple(str(names[i]) for i in sorted(names))
        self.path = path
        try:
            check_class_names(self.class_names)
            self.compatible, self.problem = True, ""
        except ModelError as exc:
            self.compatible, self.problem = False, str(exc)

    def detect(self, image: Any, confidence: float) -> list[Detection]:
        result = self._model.predict(image, conf=confidence, verbose=False)[0]
        names = self._model.names
        found = []
        for box in result.boxes:
            x1, y1, x2, y2 = (float(v) for v in box.xyxy[0].tolist())
            found.append(Detection(str(names[int(box.cls[0])]), float(box.conf[0]), (x1, y1, x2, y2)))
        return found


class DetectionView(QWidget):
    """The camera picture with the detection boxes and the board grid on top."""

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setMinimumSize(480, 320)
        self._image: Optional[QImage] = None
        self._size: Optional[tuple[int, int]] = None
        self._detections: list[Detection] = []
        self._calibration: Optional[BoardCalibration] = None
        self.show_grid = True

    def set_frame(self, image: Any) -> None:
        self._image = image_to_qimage(image)
        self._size = (int(image.shape[1]), int(image.shape[0]))
        self.update()

    def set_detections(self, detections: list[Detection]) -> None:
        self._detections = list(detections)
        self.update()

    def set_calibration(self, calibration: Optional[BoardCalibration]) -> None:
        self._calibration = calibration
        self.update()

    def _fit(self) -> tuple[float, QPointF]:
        assert self._size is not None
        w, h = self._size
        scale = min(self.width() / w, self.height() / h)
        return scale, QPointF((self.width() - w * scale) / 2, (self.height() - h * scale) / 2)

    def render_image(self) -> Optional[QImage]:
        """The picture at its own size with everything drawn on it (for saving)."""
        if self._image is None or self._size is None:
            return None
        out = self._image.convertToFormat(QImage.Format.Format_RGB32)
        painter = QPainter(out)
        self._draw_overlay(painter, 1.0, QPointF(0, 0))
        painter.end()
        return out

    def paintEvent(self, _event) -> None:  # noqa: N802
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor(theme.SURFACE))
        if self._image is None or self._size is None:
            painter.setPen(QColor(theme.TEXT_MUTED))
            painter.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, "Không có hình từ camera")
            return
        scale, offset = self._fit()
        w, h = self._size
        painter.drawImage(QRectF(offset.x(), offset.y(), w * scale, h * scale), self._image)
        self._draw_overlay(painter, scale, offset)

    def _draw_overlay(self, painter: QPainter, scale: float, offset: QPointF) -> None:
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)

        def to_screen(x: float, y: float) -> QPointF:
            return QPointF(offset.x() + x * scale, offset.y() + y * scale)

        calibration = self._calibration
        if calibration is not None and self.show_grid:
            side = calibration.squares_per_side
            painter.setPen(QPen(QColor(0, 255, 120, 150), 1))
            for i in range(side + 1):
                for a, b in (((i, 0), (i, side)), ((0, i), (side, i))):
                    pa, pb = calibration.to_image(a), calibration.to_image(b)
                    painter.drawLine(to_screen(*pa), to_screen(*pb))
            painter.setFont(QFont("Sans", max(7, int(9 * max(scale, 0.6)))))
            for square in (chess.A1, chess.H1, chess.H8, chess.A8):
                f, r = chess.square_file(square), chess.square_rank(square)
                px, py = calibration.to_image((f + 0.5, r + 0.5))
                painter.drawText(to_screen(px, py), chess.square_name(square))
        font = QFont("Sans", max(8, int(10 * max(scale, 0.6))))
        font.setBold(True)
        painter.setFont(font)
        for det in self._detections:
            color = QColor(_box_color(det.class_name))
            x1, y1, x2, y2 = det.box
            painter.setPen(QPen(color, 2))
            painter.setBrush(Qt.BrushStyle.NoBrush)
            painter.drawRect(QRectF(to_screen(x1, y1), to_screen(x2, y2)))
            fx, fy = det.foot
            painter.drawEllipse(to_screen(fx, fy), 3, 3)
            label = f"{det.class_name} {det.confidence:.2f}"
            anchor = to_screen(x1, y1)
            metrics = painter.fontMetrics()
            rect = QRectF(anchor.x(), anchor.y() - metrics.height(), metrics.horizontalAdvance(label) + 6, metrics.height())
            painter.fillRect(rect, color)
            painter.setPen(QColor("#000000"))
            painter.drawText(rect.adjusted(3, 0, 0, 0), Qt.AlignmentFlag.AlignVCenter, label)


class CameraTestTab(QWidget):
    modelLoaded = Signal(object, str)  # TestModel or None, error text
    detected = Signal(object, float, object)  # detections, seconds, frame image

    def __init__(
        self,
        bridge: FinalBridge,
        settings: Settings,
        *,
        frame_provider: Optional[FrameProvider] = None,
        raw_frame_provider: Optional[FrameProvider] = None,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._bridge = bridge
        self._settings = settings
        self._frames = frame_provider
        self._raw_frames = raw_frame_provider
        self._model: Optional[TestModel] = None
        self._busy = False
        self._last_seq = -1
        self._fps_times: list[float] = []
        self._last_image: Any = None
        self._last_detections: list[Detection] = []
        self._calibration: Optional[BoardCalibration] = None
        self._frozen = False  # a single detection keeps its picture on screen until "Xem trực tiếp"

        self.view = DetectionView()
        self.raw_check = QCheckBox("Ảnh gốc (chưa chỉnh méo)")
        self.grid_check = QCheckBox("Vẽ lưới bàn cờ (cần hiệu chỉnh 4 góc)")
        self.grid_check.setChecked(True)
        self.camera_info = QLabel("—")
        self.camera_info.setWordWrap(True)
        self.camera_info.setStyleSheet("font-family: monospace;")

        self.model_combo = QComboBox()
        self.model_combo.setMinimumWidth(220)
        self.browse_button = QPushButton("Chọn file…")
        self.load_button = QPushButton("Nạp model để thử")
        self.model_info = QLabel("Chưa nạp model.")
        self.model_info.setWordWrap(True)
        self.conf_spin = QDoubleSpinBox()
        self.conf_spin.setRange(0.01, 0.99)
        self.conf_spin.setSingleStep(0.05)
        self.conf_spin.setValue(float(settings.vision.yolo.min_confidence))
        self.once_button = QPushButton("Nhận diện 1 ảnh")
        self.live_check = QCheckBox("Nhận diện liên tục")
        self.save_button = QPushButton("Lưu ảnh kết quả…")
        self.live_view_button = QPushButton("Xem trực tiếp")
        self.result_label = QLabel("")
        self.result_label.setWordWrap(True)
        self.table = QTableWidget(0, 3)
        self.table.setHorizontalHeaderLabels(["Lớp", "Số lượng", "Độ tin cậy cao nhất"])
        self.table.verticalHeader().setVisible(False)
        self.table.setMinimumHeight(160)
        self.board_label = QLabel("")
        self.board_label.setStyleSheet("font-family: monospace; font-size: 15px;")
        self.board_label.setTextFormat(Qt.TextFormat.PlainText)
        self.compare_label = QLabel("")
        self.compare_label.setWordWrap(True)
        self.lock_label = QLabel("")
        self.lock_label.setWordWrap(True)
        self.lock_label.setStyleSheet(f"color: {theme.STATUS_WARN};")

        cam_box = QGroupBox("Camera")
        cam_layout = QVBoxLayout(cam_box)
        cam_layout.addWidget(self.camera_info)
        cam_layout.addWidget(self.raw_check)
        cam_layout.addWidget(self.grid_check)
        note = QLabel("Chọn camera ở tab Chơi cờ (khung Nguồn). Ảnh ở đây là ảnh detector dùng khi chơi.")
        note.setWordWrap(True)
        note.setStyleSheet(f"color: {theme.TEXT_MUTED};")
        cam_layout.addWidget(note)
        model_box = QGroupBox("Model YOLO")
        model_form = QFormLayout(model_box)
        row = QHBoxLayout()
        row.addWidget(self.model_combo, 1)
        row.addWidget(self.browse_button)
        model_form.addRow(row)
        model_form.addRow(self.load_button)
        model_form.addRow(self.model_info)
        model_form.addRow("Ngưỡng tin cậy", self.conf_spin)
        detect_box = QGroupBox("Nhận diện thử")
        detect_layout = QVBoxLayout(detect_box)
        buttons = QHBoxLayout()
        buttons.addWidget(self.once_button)
        buttons.addWidget(self.live_check)
        detect_layout.addLayout(buttons)
        row2 = QHBoxLayout()
        row2.addWidget(self.save_button)
        row2.addWidget(self.live_view_button)
        detect_layout.addLayout(row2)
        detect_layout.addWidget(self.result_label)
        detect_layout.addWidget(self.table)
        board_box = QGroupBox("Quân trên từng ô (theo hiệu chỉnh 4 góc)")
        board_layout = QVBoxLayout(board_box)
        board_layout.addWidget(self.board_label)
        board_layout.addWidget(self.compare_label)

        panel = QWidget()
        column = QVBoxLayout(panel)
        for widget in (self.lock_label, cam_box, model_box, detect_box, board_box):
            column.addWidget(widget)
        column.addStretch(1)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(panel)
        scroll.setFixedWidth(settings.gui.panel.width_px + 60)
        layout = QHBoxLayout(self)
        layout.addWidget(self.view, 1)
        layout.addWidget(scroll)

        self.browse_button.clicked.connect(self._browse)
        self.load_button.clicked.connect(self._load_model)
        self.once_button.clicked.connect(lambda: self._detect_now(manual=True))
        self.live_check.toggled.connect(self._on_live)
        self.save_button.clicked.connect(self._save)
        self.live_view_button.clicked.connect(self._unfreeze)
        self.grid_check.toggled.connect(self._on_grid)
        self.modelLoaded.connect(self._on_model_loaded)
        self.detected.connect(self._on_detected)
        bridge.stateChanged.connect(self._on_state_changed)

        self._timer = QTimer(self)
        self._timer.setInterval(REFRESH_MS)
        self._timer.timeout.connect(self._poll)
        self.refresh_models()
        self.reload_calibration()
        self.refresh_controls()

    # ------------------------------------------------------------------ #

    def start(self) -> None:
        self._timer.start()

    def stop(self) -> None:
        self._timer.stop()
        self.live_check.setChecked(False)

    def model_folder(self) -> Path:
        model = self._settings.vision.yolo.model_file
        if model is not None:
            return Path(self._settings.resolve_path(model)).parent
        return Path("data/models/yolo")

    def refresh_models(self, select: Optional[str] = None) -> None:
        folder = self.model_folder()
        paths = sorted([*folder.glob("*.pt"), *folder.glob("*.onnx")]) if folder.exists() else []
        current = select or self.model_combo.currentData()
        self.model_combo.clear()
        for path in paths:
            self.model_combo.addItem(path.name, str(path))
        if current is not None and self.model_combo.findData(current) < 0:
            self.model_combo.addItem(Path(current).name, current)
        if current is not None:
            self.model_combo.setCurrentIndex(self.model_combo.findData(current))

    def reload_calibration(self) -> None:
        try:
            self._calibration = BoardCalibration.load(self._settings.calibration_path, self._settings.vision.calibration.corner_margin_squares)
        except (CalibrationError, OSError) as exc:
            logger.warning("camera test: the board calibration is unusable: %s", exc)
            self._calibration = None
        self.view.set_calibration(self._calibration if self.grid_check.isChecked() else None)

    def set_calibration(self, calibration: Optional[BoardCalibration]) -> None:
        """The Calibration tab saved new corners."""
        self._calibration = calibration
        self.view.set_calibration(calibration if self.grid_check.isChecked() else None)

    @property
    def allowed(self) -> bool:
        return jog_enabled(self._bridge.state)

    def refresh_controls(self) -> None:
        ready = self._model is not None and self.allowed
        self.once_button.setEnabled(ready and not self._busy)
        self.live_check.setEnabled(ready)
        self.load_button.setEnabled(not self._busy)
        self.save_button.setEnabled(self._last_image is not None)
        self.lock_label.setText("" if self.allowed else "Chương trình đang bật: tắt chương trình để nhận diện thử (camera vẫn hiển thị).")

    def _on_state_changed(self, _event: StateChanged) -> None:
        if not self.allowed:
            self.live_check.setChecked(False)
        self.refresh_controls()

    def _on_grid(self, on: bool) -> None:
        self.view.set_calibration(self._calibration if on else None)

    # ------------------------------------------------------------------ #
    # Frames
    # ------------------------------------------------------------------ #

    def _provider(self) -> Optional[FrameProvider]:
        return self._raw_frames if self.raw_check.isChecked() and self._raw_frames is not None else self._frames

    def _poll(self) -> None:
        provider = self._provider()
        frame = provider() if provider is not None else None
        if frame is None:
            self.camera_info.setText("Không có hình (chưa mở camera, hoặc camera bị mất).")
            return
        if frame.sequence == self._last_seq:
            return
        self._last_seq = frame.sequence
        now = time.monotonic()
        self._fps_times = [t for t in self._fps_times if now - t < 2.0] + [now]
        fps = (len(self._fps_times) - 1) / (self._fps_times[-1] - self._fps_times[0]) if len(self._fps_times) > 1 else 0.0
        h, w = frame.image.shape[:2]
        self.camera_info.setText(
            f"Kích thước: {w} × {h}\nTốc độ hiển thị: {fps:.1f} hình/s\nKhung số: {frame.sequence}\n"
            f"Chỉnh méo: {'có (' + frame.undistort_id[:8] + ')' if frame.undistort_id else 'không (ảnh gốc)'}"
        )
        if self._frozen:
            return
        self.view.set_frame(frame.image)
        if self.live_check.isChecked() and not self._busy and self.allowed:
            self._detect(frame.image)

    # ------------------------------------------------------------------ #
    # Model
    # ------------------------------------------------------------------ #

    def _browse(self) -> None:
        path, _ = QFileDialog.getOpenFileName(self, "Chọn model YOLO", str(self.model_folder()), "Mô hình YOLO (*.pt *.onnx)")
        if path:
            self.refresh_models(select=path)

    def _load_model(self) -> None:
        path = self.model_combo.currentData()
        if not path:
            self.model_info.setText("Không có file model trong " + str(self.model_folder()))
            return
        self._busy = True
        self.model_info.setText(f"Đang nạp {Path(path).name}… (lần đầu có thể mất vài chục giây)")
        self.refresh_controls()

        def job() -> None:
            try:
                model = TestModel(Path(path))
                self.modelLoaded.emit(model, "")
            except ModelError as exc:
                self.modelLoaded.emit(None, str(exc))

        threading.Thread(target=job, name="yolo-test-load", daemon=True).start()

    def _on_model_loaded(self, model: Optional[TestModel], error: str) -> None:
        self._busy = False
        if model is None:
            self._model = None
            self.model_info.setText("Lỗi: " + error)
            self.model_info.setStyleSheet(f"color: {theme.STATUS_ERROR};")
        else:
            self._model = model
            names = ", ".join(model.class_names)
            if model.compatible:
                text = f"Đã nạp {model.path.name}: {len(model.class_names)} lớp, KHỚP với hợp đồng 14 lớp của chương trình chơi."
                color = theme.STATUS_OK
            else:
                text = (
                    f"Đã nạp {model.path.name}: {len(model.class_names)} lớp ({names}). KHÔNG khớp 14 lớp chương trình chơi cần "
                    f"({', '.join(CLASS_NAMES)}): thử nhận diện được, nhưng khi chơi model này bị từ chối (dùng OpenCV dự phòng)."
                )
                color = theme.STATUS_WARN
            self.model_info.setText(text)
            self.model_info.setStyleSheet(f"color: {color};")
            logger.info("camera test: model %s loaded (%d classes, compatible: %s)", model.path, len(model.class_names), model.compatible)
        self.refresh_controls()

    # ------------------------------------------------------------------ #
    # Detection
    # ------------------------------------------------------------------ #

    def _on_live(self, on: bool) -> None:
        if on and (self._model is None or not self.allowed):
            self.live_check.setChecked(False)
            return
        if on:
            self._frozen = False
        else:
            self.view.set_detections([])

    def _unfreeze(self) -> None:
        self._frozen = False
        self.view.set_detections([])

    def _detect_now(self, manual: bool = False) -> None:
        provider = self._provider()
        frame = provider() if provider is not None else None
        if frame is None:
            self.result_label.setText("Không có hình từ camera để nhận diện.")
            return
        self._detect(frame.image)

    def _detect(self, image: Any) -> None:
        model = self._model
        if model is None or self._busy:
            return
        self._busy = True
        self.refresh_controls()
        confidence = float(self.conf_spin.value())
        copy = image.copy()

        def job() -> None:
            t0 = time.perf_counter()
            try:
                found = model.detect(copy, confidence)
            except Exception as exc:  # noqa: BLE001
                logger.error("camera test: detection failed: %s", exc)
                found = []
            self.detected.emit(found, time.perf_counter() - t0, copy)

        threading.Thread(target=job, name="yolo-test", daemon=True).start()

    def _on_detected(self, detections: list[Detection], seconds: float, image: Any) -> None:
        self._busy = False
        self._last_detections = detections
        self._last_image = image
        if not self.live_check.isChecked():
            self._frozen = True
            self.view.set_frame(image)  # the picture the boxes belong to, kept until "Xem trực tiếp"
        self.view.set_detections(detections)
        counts: dict[str, tuple[int, float]] = {}
        for det in detections:
            n, best = counts.get(det.class_name, (0, 0.0))
            counts[det.class_name] = (n + 1, max(best, det.confidence))
        self.table.setRowCount(len(counts))
        for row, (name, (n, best)) in enumerate(sorted(counts.items())):
            for column, value in enumerate((name, str(n), f"{best:.2f}")):
                self.table.setItem(row, column, QTableWidgetItem(value))
        self.result_label.setText(f"{len(detections)} vật thể, {seconds * 1000:.0f} ms/ảnh ({1 / seconds if seconds > 0 else 0:.1f} ảnh/s).")
        self._show_board(detections)
        self.refresh_controls()

    def _show_board(self, detections: list[Detection]) -> None:
        calibration = self._calibration
        if calibration is None:
            self.board_label.setText("")
            self.compare_label.setText("Chưa có hiệu chỉnh 4 góc bàn cờ (tab Hiệu chỉnh camera): không chia được theo ô.")
            return
        best: dict[int, Detection] = {}
        hand = gripper = False
        for det in detections:
            if det.class_name in ("hand", "robot_gripper"):
                if calibration.squares_under_box(det.box):
                    hand = hand or det.class_name == "hand"
                    gripper = gripper or det.class_name == "robot_gripper"
                continue
            symbol = piece_symbol(det.class_name)
            if symbol is None:
                continue
            square = calibration.square_of(det.foot)
            if square is None:
                continue
            if square not in best or det.confidence > best[square].confidence:
                best[square] = Detection(symbol, det.confidence, det.box)
        lines = []
        for rank in range(7, -1, -1):
            cells = []
            for file in range(8):
                det = best.get(chess.square(file, rank))
                cells.append(det.class_name if det is not None else ".")
            lines.append(f"{rank + 1} " + " ".join(cells))
        lines.append("  a b c d e f g h")
        self.board_label.setText("\n".join(lines))
        start = chess.Board()
        match = sum(
            1 for sq in chess.SQUARES
            if (best[sq].class_name if sq in best else None) == (start.piece_at(sq).symbol() if start.piece_at(sq) else None)
        )
        extra = []
        if hand:
            extra.append("có TAY trên bàn")
        if gripper:
            extra.append("có TAY KẸP trên bàn")
        self.compare_label.setText(
            f"Thấy {len(best)} quân trên bàn. So với thế cờ ban đầu: {match}/64 ô khớp." + (f" ({', '.join(extra)})" if extra else "")
        )

    def _save(self) -> None:
        image = self.view.render_image()
        if image is None:
            return
        path, _ = QFileDialog.getSaveFileName(self, "Lưu ảnh kết quả", time.strftime("yolo_test_%Y%m%d_%H%M%S.png"), "Ảnh PNG (*.png)")
        if path:
            image.save(path)
            self.result_label.setText("Đã lưu " + path)
