"""The camera view (SPEC 11.1): the newest frame with diagnostic overlays.

The view only ever draws the newest frame: every ``gui.camera_view.refresh_ms`` it asks ``frame_provider`` for the latest
one (the Camera Manager keeps just that), so a slow GUI drops frames instead of falling behind. Overlays: the projected
8 x 8 grid of a calibration, the corner dots while the corners are being picked, suspect squares and the move candidate.
Without a frame it says so. No camera or vision code runs here; frames are NumPy images.
"""

from __future__ import annotations

from typing import Any, Callable, Optional, Sequence

import chess
import numpy as np
from PySide6.QtCore import QPointF, QRectF, QTimer, Qt, Signal
from PySide6.QtGui import QColor, QImage, QMouseEvent, QPainter, QPaintEvent, QPen, QPolygonF
from PySide6.QtWidgets import QSizePolicy, QWidget

from desktop_app.gui.strings_vi import tr
from desktop_app.utils import theme
from desktop_app.utils.settings import GuiConfig
from desktop_app.vision.calibration import BoardCalibration

Point = tuple[float, float]
FrameProvider = Callable[[], Optional[Any]]  # returns an object with ``.image`` (NumPy) and ``.sequence``, or None


def image_to_qimage(image: np.ndarray) -> QImage:
    """A BGR (3 channel) or grey NumPy image as an independent QImage."""
    array = np.ascontiguousarray(image)
    height, width = array.shape[0], array.shape[1]
    if array.ndim == 2:
        return QImage(array.data, width, height, array.strides[0], QImage.Format.Format_Grayscale8).copy()
    rgb = np.ascontiguousarray(array[..., ::-1])  # OpenCV frames are BGR
    return QImage(rgb.data, width, height, rgb.strides[0], QImage.Format.Format_RGB888).copy()


class CameraView(QWidget):
    """Newest frame plus overlays; in pick mode a click reports an image point."""

    imageClicked = Signal(float, float)  # image pixel coordinates, only while ``picking``

    def __init__(self, gui: GuiConfig, frame_provider: Optional[FrameProvider] = None, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._cfg = gui
        self._provider = frame_provider
        self._image: Optional[QImage] = None
        self._sequence = -1
        self._tag: Optional[str] = None
        self._calibration: Optional[BoardCalibration] = None
        self._corners: tuple[Point, ...] = ()
        self._suspects: frozenset[int] = frozenset()
        self._candidate: Optional[chess.Move] = None
        self._picking = False
        self.setMinimumWidth(gui.camera_view.min_width_px)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self._timer = QTimer(self)
        self._timer.setInterval(int(gui.camera_view.refresh_ms))
        self._timer.timeout.connect(self.poll)

    # ------------------------------------------------------------------ #
    # Frames
    # ------------------------------------------------------------------ #

    def start(self) -> None:
        self._timer.start()

    def stop(self) -> None:
        self._timer.stop()

    def poll(self) -> bool:
        """Take the newest frame from the provider; True when it was a new one."""
        if self._provider is None:
            return False
        frame = self._provider()
        if frame is None:
            if self._image is not None:  # the camera is gone: stop showing a frozen picture as if it were live
                self._image = None
                self._sequence = -1
                self.update()
            return False
        if frame.sequence == self._sequence:
            return False
        self.set_image(frame.image, getattr(frame, "undistort_id", None))
        self._sequence = frame.sequence
        return True

    def set_image(self, image: Optional[np.ndarray], tag: Optional[str] = None) -> None:
        self._image = image_to_qimage(image) if image is not None else None
        self._tag = tag if image is not None else None
        self.update()

    @property
    def image_tag(self) -> Optional[str]:
        """Fingerprint of the camera intrinsics the frame on screen was undistorted with; ``None`` = a raw image.

        A board calibration picked on this view belongs to exactly that image (``BoardCalibration.intrinsics_id``).
        """
        return self._tag

    @property
    def has_image(self) -> bool:
        return self._image is not None

    @property
    def image_size(self) -> Optional[tuple[int, int]]:
        return (self._image.width(), self._image.height()) if self._image is not None else None

    def current_image(self) -> Optional[QImage]:
        """The frame on screen (a copy), or ``None`` before the first one."""
        return None if self._image is None else self._image.copy()

    # ------------------------------------------------------------------ #
    # Overlays
    # ------------------------------------------------------------------ #

    def set_calibration(self, calibration: Optional[BoardCalibration]) -> None:
        self._calibration = calibration
        self.update()

    def set_corners(self, corners: Sequence[Point]) -> None:
        self._corners = tuple(corners)
        self.update()

    def set_suspect_squares(self, squares: Sequence[int]) -> None:
        self._suspects = frozenset(squares)
        self.update()

    def set_candidate(self, move: Optional[chess.Move]) -> None:
        self._candidate = move
        self.update()

    def set_picking(self, picking: bool) -> None:
        self._picking = picking
        self.setCursor(Qt.CursorShape.CrossCursor if picking else Qt.CursorShape.ArrowCursor)

    @property
    def picking(self) -> bool:
        return self._picking

    # ------------------------------------------------------------------ #
    # Geometry: the image is scaled to fit and centred
    # ------------------------------------------------------------------ #

    def _fit(self) -> tuple[float, QPointF]:
        """(scale, top-left) that fit the image inside the widget."""
        assert self._image is not None
        scale = min(self.width() / self._image.width(), self.height() / self._image.height())
        left = (self.width() - self._image.width() * scale) / 2
        top = (self.height() - self._image.height() * scale) / 2
        return scale, QPointF(left, top)

    def image_to_widget(self, point: Point) -> QPointF:
        scale, origin = self._fit()
        return QPointF(origin.x() + point[0] * scale, origin.y() + point[1] * scale)

    def widget_to_image(self, point: QPointF) -> Optional[Point]:
        """Image pixel under a widget point, or ``None`` outside the picture."""
        if self._image is None:
            return None
        scale, origin = self._fit()
        x, y = (point.x() - origin.x()) / scale, (point.y() - origin.y()) / scale
        if not (0 <= x < self._image.width() and 0 <= y < self._image.height()):
            return None
        return (x, y)

    def mousePressEvent(self, event: QMouseEvent) -> None:  # noqa: N802 (Qt name)
        if self._picking and event.button() == Qt.MouseButton.LeftButton:
            point = self.widget_to_image(event.position())
            if point is not None:
                self.imageClicked.emit(point[0], point[1])
        super().mousePressEvent(event)

    # ------------------------------------------------------------------ #
    # Painting
    # ------------------------------------------------------------------ #

    def paintEvent(self, event: QPaintEvent) -> None:  # noqa: N802 (Qt name)
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.fillRect(self.rect(), QColor(theme.SURFACE))
        if self._image is None:
            painter.setPen(QColor(theme.TEXT_MUTED))
            painter.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, tr("camera.no_signal"))
            painter.end()
            return
        scale, origin = self._fit()
        target = QRectF(origin.x(), origin.y(), self._image.width() * scale, self._image.height() * scale)
        painter.drawImage(target, self._image)
        if self._calibration is not None:
            self._paint_grid(painter, self._calibration)
            for square in self._suspects:
                self._paint_square_outline(painter, self._calibration, square, theme.OVERLAY_SUSPECT)
            if self._candidate is not None:
                for square in (self._candidate.from_square, self._candidate.to_square):
                    self._paint_square_outline(painter, self._calibration, square, theme.OVERLAY_CANDIDATE)
        self._paint_corners(painter)
        painter.end()

    def _pen(self, color: str) -> QPen:
        pen = QPen(QColor(color))
        pen.setWidth(self._cfg.camera_view.overlay_pen_px)
        return pen

    def _paint_grid(self, painter: QPainter, calibration: BoardCalibration) -> None:
        painter.setPen(self._pen(theme.OVERLAY_GRID))
        n = calibration.squares_per_side
        for i in range(n + 1):
            painter.drawLine(
                self.image_to_widget(calibration.to_image((i, 0))), self.image_to_widget(calibration.to_image((i, n)))
            )
            painter.drawLine(
                self.image_to_widget(calibration.to_image((0, i))), self.image_to_widget(calibration.to_image((n, i)))
            )

    def _paint_square_outline(self, painter: QPainter, calibration: BoardCalibration, square: int, color: str) -> None:
        file, rank = chess.square_file(square), chess.square_rank(square)
        corners = ((file, rank), (file + 1, rank), (file + 1, rank + 1), (file, rank + 1))
        polygon = QPolygonF([self.image_to_widget(calibration.to_image((float(u), float(v)))) for u, v in corners])
        painter.setPen(self._pen(color))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawPolygon(polygon)

    def _paint_corners(self, painter: QPainter) -> None:
        radius = self._cfg.camera_view.corner_marker_px
        painter.setPen(self._pen(theme.OVERLAY_CORNER))
        painter.setBrush(QColor(theme.OVERLAY_CORNER))
        for index, corner in enumerate(self._corners):
            center = self.image_to_widget(corner)
            painter.drawEllipse(center, radius, radius)
            painter.drawText(center + QPointF(radius, -radius), str(index + 1))
