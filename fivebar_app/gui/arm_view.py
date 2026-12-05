"""The five-bar arm, drawn live: board, motors, the two driving and two driven links, the gripper, its trail and the Z position.

The widget draws in millimetres of the robot frame (origin at the middle of the two motor axes, +Y toward the board) and scales
to fit. It knows nothing about the game or the bus: it is given ``ArmPose`` frames and a FEN.

``set_model`` swaps the dimensions (the "Kích thước cánh tay" tab), ``set_marks`` outlines squares in a colour (its reach check),
``set_target`` draws a cross where the manual control is sending the gripper, and a click on the drawing emits
``pointClicked(x_mm, y_mm)`` while ``clickable`` is on.
"""

from __future__ import annotations

from collections import deque
from typing import Optional

import chess
from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import QColor, QFont, QMouseEvent, QPainter, QPaintEvent, QPen
from PySide6.QtWidgets import QSizePolicy, QWidget

from desktop_app.gui.piece_glyphs import SOLID
from desktop_app.kinematics.dimension import BoardGeometry
from desktop_app.kinematics.five_bar import FiveBarKinematics, Point
from desktop_app.utils import theme
from desktop_app.utils.settings import GuiConfig
from fivebar_app.arm_events import ACTION_REST, MANUAL_TAG, ArmPose
from fivebar_app.gui.strings import tr

TRAIL_POINTS = 120
WORLD_MARGIN_MM = 25.0
MOTOR_RADIUS_MM = 9.0
ELBOW_RADIUS_MM = 5.0
GRIPPER_RADIUS_MM = 8.0
SHADOW_BASE_MM = 11.0
SHADOW_PER_Z_MM = 6.0
BIN_RADIUS_MM = 20.0
INFO_LINE_PX = 18
INFO_LINES = 4
Z_BAR_WIDTH_PX = 18
PIECE_FONT_SCALE = 0.72
DRIVING_COLOR = theme.ACCENT
DRIVEN_COLOR = "#9bbcff"
TRAIL_ALPHA = "99"
MARK_PEN_PX = 3
TARGET_MM = 9.0
REST_MARK_MM = 5.0


def _color(name: str) -> QColor:
    return QColor(name)


class ArmView(QWidget):
    pointClicked = Signal(float, float)  # a click on the drawing, in mm of the robot frame (only while ``clickable``)

    def __init__(
        self,
        kinematics: FiveBarKinematics,
        geometry: BoardGeometry,
        gui: GuiConfig,
        rest_pose: ArmPose,
        bin_point: Point,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._trail: deque[Point] = deque(maxlen=TRAIL_POINTS)
        self._pieces: dict[int, chess.Piece] = {}
        self._marks: dict[str, str] = {}
        self._target: Optional[Point] = None
        self.clickable = False
        self._scale = 1.0
        self._origin = QPointF(0.0, 0.0)
        self.set_model(kinematics, geometry, rest_pose, bin_point)
        self.setMinimumSize(gui.camera_view.min_width_px, gui.camera_view.min_width_px)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)

    def set_model(self, kinematics: FiveBarKinematics, geometry: BoardGeometry, rest_pose: ArmPose, bin_point: Point) -> None:
        """Draw another set of dimensions; the arm is shown at the new rest pose."""
        self._kin = kinematics
        self._geometry = geometry
        self._bin = bin_point
        self._rest = rest_pose
        self._pose = rest_pose
        self._trail.clear()
        extent = geometry.extent
        self._x_half = max(extent.x_max, bin_point[0] + BIN_RADIUS_MM, kinematics.l / 2.0 + MOTOR_RADIUS_MM) + WORLD_MARGIN_MM
        self._y_min = -MOTOR_RADIUS_MM - WORLD_MARGIN_MM / 2.0
        self._y_max = extent.y_max + WORLD_MARGIN_MM
        self.update()

    @property
    def geometry_model(self) -> BoardGeometry:
        return self._geometry

    def set_marks(self, marks: dict[str, str]) -> None:
        """Outline squares (``{"e4": "#d93025"}``); an empty dict clears them."""
        self._marks = dict(marks)
        self.update()

    def set_target(self, point: Optional[Point]) -> None:
        self._target = point
        self.update()

    def to_world(self, sx: float, sy: float) -> Point:
        """The robot-frame point (mm) under a widget pixel (the inverse of ``to_screen``)."""
        return ((sx - self._origin.x()) / self._scale, (self._origin.y() - sy) / self._scale)

    def mousePressEvent(self, event: QMouseEvent) -> None:  # noqa: N802 (Qt name)
        if self.clickable and event.button() == Qt.MouseButton.LeftButton:
            self._layout()
            x, y = self.to_world(event.position().x(), event.position().y())
            self.pointClicked.emit(float(x), float(y))
            event.accept()
            return
        super().mousePressEvent(event)

    # ------------------------------------------------------------------ #
    # What is drawn
    # ------------------------------------------------------------------ #

    @property
    def pose(self) -> ArmPose:
        return self._pose

    @property
    def trail(self) -> tuple[Point, ...]:
        return tuple(self._trail)

    def set_pose(self, pose: ArmPose) -> None:
        if pose.action == ACTION_REST and not pose.move_uci:
            self._trail.clear()
        elif pose.z_frac == 0.0 and (not self._trail or self._trail[-1] != (pose.x_mm, pose.y_mm)):
            self._trail.append((pose.x_mm, pose.y_mm))
        self._pose = pose
        self.update()

    def set_fen(self, fen: str) -> None:
        self._pieces = dict(chess.Board(fen).piece_map())
        self.update()

    # ------------------------------------------------------------------ #
    # Geometry of the drawing
    # ------------------------------------------------------------------ #

    def _layout(self) -> QRectF:
        info_height = INFO_LINE_PX * INFO_LINES + 8
        area = QRectF(8.0, info_height, self.width() - 16.0 - Z_BAR_WIDTH_PX - 8.0, self.height() - info_height - 8.0)
        world_w, world_h = 2.0 * self._x_half, self._y_max - self._y_min
        self._scale = max(0.1, min(area.width() / world_w, area.height() / world_h))
        self._origin = QPointF(area.center().x(), area.bottom() - (-self._y_min) * self._scale - (area.height() - world_h * self._scale) / 2.0)
        return area

    def to_screen(self, x: float, y: float) -> QPointF:
        return QPointF(self._origin.x() + x * self._scale, self._origin.y() - y * self._scale)

    def _length(self, mm: float) -> float:
        return mm * self._scale

    # ------------------------------------------------------------------ #
    # Painting
    # ------------------------------------------------------------------ #

    def paintEvent(self, _event: QPaintEvent) -> None:  # noqa: N802 (Qt name)
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.fillRect(self.rect(), _color(theme.SURFACE))
        area = self._layout()
        self._draw_board(painter)
        self._draw_markers(painter)
        self._draw_marks(painter)
        self._draw_trail(painter)
        self._draw_target(painter)
        self._draw_arm(painter)
        self._draw_info(painter)
        self._draw_z_bar(painter, area)
        painter.end()

    def _draw_board(self, painter: QPainter) -> None:
        geometry, size = self._geometry, self._geometry.square_size_mm
        extent = geometry.extent
        top_left, bottom_right = self.to_screen(extent.x_min, extent.y_max), self.to_screen(extent.x_max, extent.y_min)
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(_color(theme.BOARD_FRAME))
        painter.drawRect(QRectF(top_left, bottom_right))
        font = QFont(painter.font())
        font.setPixelSize(max(6, int(self._length(size) * PIECE_FONT_SCALE)))
        for file in range(geometry.squares_per_side):
            for rank in range(geometry.squares_per_side):
                cx, cy = geometry.square_center(file, rank)
                rect = QRectF(self.to_screen(cx - size / 2, cy + size / 2), self.to_screen(cx + size / 2, cy - size / 2))
                painter.setBrush(_color(theme.BOARD_DARK if (file + rank) % 2 == 0 else theme.BOARD_LIGHT))
                painter.drawRect(rect)
                piece = self._pieces.get(chess.square(file, rank))
                if piece is not None:
                    self._draw_piece(painter, rect, piece, font)
        self._draw_coordinates(painter)

    def _draw_piece(self, painter: QPainter, rect: QRectF, piece: chess.Piece, font: QFont) -> None:
        painter.setFont(font)
        glyph = SOLID[piece.piece_type]
        white = piece.color == chess.WHITE
        painter.setPen(_color(theme.WHITE_PIECE_OUTLINE if white else theme.BLACK_PIECE_OUTLINE))
        for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            painter.drawText(rect.translated(dx, dy), Qt.AlignmentFlag.AlignCenter, glyph)
        painter.setPen(_color(theme.WHITE_PIECE if white else theme.BLACK_PIECE))
        painter.drawText(rect, Qt.AlignmentFlag.AlignCenter, glyph)

    def _draw_coordinates(self, painter: QPainter) -> None:
        geometry, size = self._geometry, self._geometry.square_size_mm
        font = QFont(painter.font())
        font.setPixelSize(max(6, int(self._length(geometry.board_border_mm) * 0.5)))
        painter.setFont(font)
        painter.setPen(_color(theme.BOARD_COORDINATE))
        x0, y0 = geometry.first_square_center
        for index in range(geometry.squares_per_side):
            fx, fy = geometry.square_center(index, 0)
            below = QRectF(self.to_screen(fx - size / 2, y0 - size / 2), self.to_screen(fx + size / 2, y0 - size / 2 - geometry.board_border_mm))
            painter.drawText(below, Qt.AlignmentFlag.AlignCenter, chess.FILE_NAMES[index])
            rx, ry = geometry.square_center(0, index)
            side = QRectF(self.to_screen(x0 - size / 2 - geometry.board_border_mm, ry + size / 2), self.to_screen(x0 - size / 2, ry - size / 2))
            painter.drawText(side, Qt.AlignmentFlag.AlignCenter, chess.RANK_NAMES[index])

    def _draw_markers(self, painter: QPainter) -> None:
        pen = QPen(_color(theme.TEXT_MUTED), 1.5, Qt.PenStyle.DashLine)
        painter.setPen(pen)
        painter.setBrush(Qt.BrushStyle.NoBrush)
        bin_center, radius = self.to_screen(*self._bin), self._length(BIN_RADIUS_MM)
        painter.drawEllipse(bin_center, radius, radius)
        painter.drawText(QRectF(bin_center.x() - 60, bin_center.y() + radius, 120, 16), Qt.AlignmentFlag.AlignCenter, tr("arm.bin"))

    def _draw_marks(self, painter: QPainter) -> None:
        if not self._marks:
            return
        size = self._geometry.square_size_mm
        painter.setBrush(Qt.BrushStyle.NoBrush)
        for name, color in self._marks.items():
            try:
                cx, cy = self._geometry.square_center_by_name(name)
            except ValueError:
                continue
            painter.setPen(QPen(_color(color), MARK_PEN_PX))
            inset = size * 0.08
            painter.drawRect(QRectF(self.to_screen(cx - size / 2 + inset, cy + size / 2 - inset), self.to_screen(cx + size / 2 - inset, cy - size / 2 + inset)))

    def _draw_target(self, painter: QPainter) -> None:
        rest = self.to_screen(self._rest.x_mm, self._rest.y_mm)
        painter.setPen(QPen(_color(theme.TEXT_MUTED), 1.5, Qt.PenStyle.DotLine))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawEllipse(rest, self._length(REST_MARK_MM), self._length(REST_MARK_MM))
        if self._target is None:
            return
        center, half = self.to_screen(*self._target), self._length(TARGET_MM)
        painter.setPen(QPen(_color(theme.HIGHLIGHT_LAST_MOVE), 2))
        painter.drawLine(QPointF(center.x() - half, center.y()), QPointF(center.x() + half, center.y()))
        painter.drawLine(QPointF(center.x(), center.y() - half), QPointF(center.x(), center.y() + half))
        painter.drawEllipse(center, half * 0.6, half * 0.6)

    def _draw_trail(self, painter: QPainter) -> None:
        if len(self._trail) < 2:
            return
        painter.setPen(QPen(_color(theme.with_alpha(theme.ACCENT, TRAIL_ALPHA)), 2))
        points = [self.to_screen(x, y) for x, y in self._trail]
        for start, end in zip(points, points[1:]):
            painter.drawLine(start, end)

    def _draw_arm(self, painter: QPainter) -> None:
        pose = self._pose
        motor1, motor2 = self._kin.motor1_xy, self._kin.motor2_xy
        elbow_a, elbow_b = self._kin.elbows(pose.alpha_deg, pose.beta_deg)
        m1, m2 = self.to_screen(*motor1), self.to_screen(*motor2)
        ea, eb = self.to_screen(*elbow_a), self.to_screen(*elbow_b)
        gripper = self.to_screen(pose.x_mm, pose.y_mm)
        painter.setPen(QPen(_color(DRIVEN_COLOR), 4, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        painter.drawLine(ea, gripper)
        painter.drawLine(eb, gripper)
        painter.setPen(QPen(_color(DRIVING_COLOR), 6, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        painter.drawLine(m1, ea)
        painter.drawLine(m2, eb)
        painter.setPen(QPen(_color(theme.TEXT), 1.5))
        painter.setBrush(_color(theme.SURFACE_RAISED))
        for motor in (m1, m2):
            painter.drawEllipse(motor, self._length(MOTOR_RADIUS_MM), self._length(MOTOR_RADIUS_MM))
        for elbow in (ea, eb):
            painter.drawEllipse(elbow, self._length(ELBOW_RADIUS_MM), self._length(ELBOW_RADIUS_MM))
        shadow = self._length(SHADOW_BASE_MM + SHADOW_PER_Z_MM * pose.z_frac)
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(_color(theme.with_alpha(theme.HIGHLIGHT_LAST_MOVE, theme.ALPHA_LAST_MOVE)))
        painter.drawEllipse(gripper, shadow, shadow)
        painter.setPen(QPen(_color(theme.TEXT), 2))
        painter.setBrush(_color(theme.HIGHLIGHT_TARGET) if pose.gripping else _color(theme.SURFACE))
        painter.drawEllipse(gripper, self._length(GRIPPER_RADIUS_MM), self._length(GRIPPER_RADIUS_MM))
        painter.setPen(_color(theme.TEXT_MUTED))
        painter.drawText(QRectF(m1.x() - 70, m1.y() + self._length(MOTOR_RADIUS_MM), 140, 16), Qt.AlignmentFlag.AlignCenter, tr("arm.motor1"))
        painter.drawText(QRectF(m2.x() - 70, m2.y() + self._length(MOTOR_RADIUS_MM), 140, 16), Qt.AlignmentFlag.AlignCenter, tr("arm.motor2"))

    def info_lines(self) -> list[str]:
        pose = self._pose
        if pose.z_frac <= 0.0:
            z_text = tr("arm.z.top")
        elif pose.z_frac >= 1.0:
            z_text = tr("arm.z.bottom")
        else:
            z_text = tr("arm.z.moving", percent=round(pose.z_frac * 100))
        grip_text = tr("arm.grip.closed" if pose.gripping else "arm.grip.open")
        if pose.move_uci == MANUAL_TAG:
            move = tr("arm.move_manual")
        else:
            move = tr("arm.move", move=pose.move_uci) if pose.move_uci else tr("arm.move_none")
        return [
            f"{move}  -  {tr('arm.action.' + pose.action)}",
            tr("arm.angles", alpha=f"{pose.alpha_deg:.1f}", beta=f"{pose.beta_deg:.1f}"),
            tr("arm.xy", x=f"{pose.x_mm:.1f}", y=f"{pose.y_mm:.1f}"),
            f"{z_text}    {grip_text}",
        ]

    def _draw_info(self, painter: QPainter) -> None:
        painter.setPen(_color(theme.TEXT))
        for index, line in enumerate(self.info_lines()):
            painter.drawText(QRectF(10, 4 + index * INFO_LINE_PX, self.width() - 20, INFO_LINE_PX), Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignLeft, line)

    def _draw_z_bar(self, painter: QPainter, area: QRectF) -> None:
        bar = QRectF(self.width() - Z_BAR_WIDTH_PX - 6.0, area.top() + 16.0, Z_BAR_WIDTH_PX - 6.0, area.height() - 32.0)
        painter.setPen(QPen(_color(theme.BORDER), 1))
        painter.setBrush(_color(theme.BACKGROUND))
        painter.drawRect(bar)
        marker_y = bar.top() + self._pose.z_frac * bar.height()
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(_color(theme.ACCENT_HOVER))
        painter.drawRect(QRectF(bar.left(), marker_y - 3, bar.width(), 6))
        painter.setPen(_color(theme.TEXT_MUTED))
        painter.drawText(QRectF(bar.left() - 16, area.top() - 2, bar.width() + 24, 16), Qt.AlignmentFlag.AlignCenter, "Z")
