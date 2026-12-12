"""BEV canvas: pure Qt drawing, no ROS work."""

from __future__ import annotations

import math

from PySide6.QtCore import QPointF, Qt, Signal
from PySide6.QtGui import QBrush, QColor, QFont, QMouseEvent, QPainter, QPen, QWheelEvent
from PySide6.QtWidgets import QWidget

from .core import COLOR_HEX, color_name

BG = QColor("#101720")
GRID = QColor("#263241")
GRID_MAJOR = QColor("#3a4a5e")
AXIS = QColor("#6c7f96")
TEXT = QColor("#dce6f2")
MUTED = QColor("#8ea0b5")
TRUTH = QColor("#7ee787")
PATH = QColor("#64d2ff")
WARN = QColor("#ff5c5c")


class BevWidget(QWidget):
    truthClicked = Signal(float, float)
    coneSelected = Signal(object)

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setMinimumSize(480, 420)
        self.setMouseTracking(True)
        self.view: dict = {}
        self.pan = QPointF(0.0, 0.0)
        self.zoom = 1.0
        self.view_span = 12.0
        self.add_truth_mode = False
        self._dragging = False
        self._drag_origin = QPointF()
        self._pan_origin = QPointF()
        self._mapped_screen = []
        self._hover_id = None
        self.setToolTip("滚轮缩放，拖拽平移；启用“图上加真值”后单击添加")

    def set_view(self, view: dict) -> None:
        self.view = view
        self.update()

    def set_truth_mode(self, enabled: bool) -> None:
        self.add_truth_mode = enabled
        self.setCursor(Qt.CrossCursor if enabled else Qt.ArrowCursor)
        self.update()

    def clear_transform(self) -> None:
        self.pan = QPointF(0.0, 0.0)
        self.zoom = 1.0
        self.update()

    @property
    def scale(self) -> float:
        return min(self.width(), self.height()) / self.view_span * self.zoom

    def _center(self) -> QPointF:
        return QPointF(self.width() / 2.0 + self.pan.x(),
                       self.height() / 2.0 + self.pan.y())

    def world_to_screen(self, x: float, y: float) -> QPointF:
        c = self._center()
        s = self.scale
        return QPointF(c.x() - y * s, c.y() - x * s)

    def screen_to_world(self, point: QPointF) -> QPointF:
        c = self._center()
        s = self.scale
        return QPointF((c.y() - point.y()) / s, (c.x() - point.x()) / s)

    def wheelEvent(self, event: QWheelEvent) -> None:
        pos = QPointF(event.position())
        before = self.screen_to_world(pos)
        delta = event.angleDelta().y()
        factor = 1.15 if delta > 0 else 1.0 / 1.15
        self.zoom = max(0.2, min(25.0, self.zoom * factor))
        after = self.world_to_screen(before.x(), before.y())
        self.pan += pos - after
        self.update()
        event.accept()

    def mousePressEvent(self, event: QMouseEvent) -> None:
        pos = QPointF(event.position())
        pan_requested = (event.button() == Qt.RightButton or
                         (event.button() == Qt.LeftButton and
                          event.modifiers() & Qt.ShiftModifier))
        if pan_requested:
            self._dragging = True
            self._drag_origin = pos
            self._pan_origin = QPointF(self.pan)
            event.accept()
            return
        if event.button() == Qt.LeftButton and self.add_truth_mode:
            world = self.screen_to_world(pos)
            self.truthClicked.emit(world.x(), world.y())
            event.accept()
            return
        if event.button() == Qt.LeftButton:
            nearest = self._hit_cone(pos)
            if nearest is not None:
                self.coneSelected.emit(nearest)
            event.accept()
            return
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event: QMouseEvent) -> None:
        pos = QPointF(event.position())
        if self._dragging:
            self.pan = self._pan_origin + (pos - self._drag_origin)
            self.update()
            return
        cone = self._hit_cone(pos)
        cid = cone["id"] if cone else None
        if cid != self._hover_id:
            self._hover_id = cid
            self.update()
        if cone:
            self.setToolTip(
                "%s  (%.2f, %.2f) m  距离 %.2f m  %s  σ=%.3f m" %
                (cone["name"], cone["x"], cone["y"], cone["distance"],
                 color_name(cone["color"]), cone["sigma"]))
        else:
            self.setToolTip("滚轮缩放，拖拽平移；启用“图上加真值”后单击添加")
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event: QMouseEvent) -> None:
        if self._dragging:
            self._dragging = False
            event.accept()
            return
        super().mouseReleaseEvent(event)

    def _hit_cone(self, pos: QPointF):
        best, best_d = None, 12.0
        for screen, cone in self._mapped_screen:
            d = math.hypot(screen.x() - pos.x(), screen.y() - pos.y())
            if d < best_d:
                best, best_d = cone, d
        return best

    def _draw_grid(self, painter: QPainter) -> None:
        s = self.scale
        step = 1.0
        while step * s < 35:
            step *= 2
        tl = self.screen_to_world(QPointF(0, 0))
        br = self.screen_to_world(QPointF(self.width(), self.height()))
        x0 = math.floor(tl.x() / step) * step
        x1 = math.ceil(br.x() / step) * step
        y0 = math.floor(br.y() / step) * step
        y1 = math.ceil(tl.y() / step) * step
        font = QFont()
        font.setPointSize(8)
        painter.setFont(font)

        x = x0
        while x <= x1:
            p0 = self.world_to_screen(x, y0)
            p1 = self.world_to_screen(x, y1)
            painter.setPen(QPen(GRID_MAJOR if abs(x) < 1e-9 else GRID, 1))
            painter.drawLine(p0, p1)
            if abs(x) > 1e-9:
                painter.setPen(TEXT if abs(x) < 1e-9 else MUTED)
                painter.drawText(p1.x() + 3, min(self.height() - 4, p1.y() - 3), f"{x:g}")
            x += step

        y = y0
        while y <= y1:
            p0 = self.world_to_screen(x0, y)
            p1 = self.world_to_screen(x1, y)
            painter.setPen(QPen(GRID_MAJOR if abs(y) < 1e-9 else GRID, 1))
            painter.drawLine(p0, p1)
            if abs(y) > 1e-9:
                painter.setPen(MUTED)
                painter.drawText(min(self.width() - 24, p1.x() + 4), p1.y() - 3, f"{y:g}")
            y += step

        origin = self.world_to_screen(0, 0)
        painter.setPen(QPen(AXIS, 2))
        painter.drawLine(QPointF(0, origin.y()), QPointF(self.width(), origin.y()))
        painter.drawLine(QPointF(origin.x(), 0), QPointF(origin.x(), self.height()))
        painter.setBrush(TEXT)
        painter.setPen(Qt.NoPen)
        painter.drawEllipse(origin, 3, 3)
        painter.setPen(MUTED)
        painter.drawText(origin.x() + 7, origin.y() - 7, "base_link (0,0)")

    def _draw_fov(self, painter: QPainter) -> None:
        fov = float(self.view.get("fov_deg", 110.0))
        radius = max(self.width(), self.height()) * 1.5
        origin = self.world_to_screen(0, 0)
        points = [origin]
        steps = 32
        for i in range(steps + 1):
            angle = math.radians(-fov / 2.0 + fov * i / steps)
            points.append(QPointF(origin.x() - math.sin(angle) * radius,
                                  origin.y() - math.cos(angle) * radius))
        painter.setPen(Qt.NoPen)
        painter.setBrush(QColor(100, 210, 255, 26))
        painter.drawPolygon(points)

    def _draw_path(self, painter: QPainter) -> None:
        path = self.view.get("path")
        points = path.get("points", []) if path else []
        if not points:
            painter.setPen(QPen(WARN, 2))
            painter.drawText(16, 30, "无路径")
            return
        pens = QPen(PATH if path.get("valid") else WARN, 2,
                    Qt.SolidLine if path.get("valid") else Qt.DashLine)
        painter.setPen(pens)
        painter.setBrush(Qt.NoBrush)
        screens = [self.world_to_screen(x, y) for x, y in points]
        for p0, p1 in zip(screens, screens[1:]):
            painter.drawLine(p0, p1)
        for p in screens:
            painter.drawEllipse(p, 2.5, 2.5)
        painter.drawText(16, 30,
                         "路径%s  %d 点  %.2f m" %
                         ("有效" if path.get("valid") else "无效",
                          len(points), path.get("length", 0.0)))

    def _draw_cones(self, painter: QPainter) -> None:
        self._mapped_screen = []
        opt = self.view.get("options", {})
        if opt.get("show_raw", True):
            painter.setPen(QPen(QColor("#e0e8f2"), 1.5))
            painter.setBrush(Qt.NoBrush)
            for cone in self.view.get("raw", []):
                p = self.world_to_screen(cone["x"], cone["y"])
                painter.setPen(QPen(QColor(COLOR_HEX.get(cone.get("color", 1), "#b0b0b0")), 1.5))
                painter.drawEllipse(p, 4.5, 4.5)

        if opt.get("show_map", True):
            threshold = float(opt.get("sigma_threshold", 0.15))
            for cone in self.view.get("mapped", []):
                p = self.world_to_screen(cone["x"], cone["y"])
                self._mapped_screen.append((p, cone))
                color = QColor(COLOR_HEX.get(cone.get("color", 1), "#b0b0b0"))
                if cone.get("sigma", 0.0) > threshold:
                    painter.setPen(QPen(WARN, 1.5, Qt.DashLine))
                    painter.setBrush(Qt.NoBrush)
                    painter.drawEllipse(p, 10, 10)
                painter.setPen(QPen(QColor("#0b1018"), 1))
                painter.setBrush(QBrush(color))
                painter.drawEllipse(p, 6, 6)
                painter.setPen(TEXT if cone["id"] != self._hover_id else QColor("#ffffff"))
                painter.drawText(p.x() + 8, p.y() - 8, cone["name"])

        if opt.get("show_truth", True):
            painter.setPen(QPen(TRUTH, 2))
            for t in self.view.get("truth", []):
                p = self.world_to_screen(t.x, t.y)
                painter.drawLine(QPointF(p.x() - 6, p.y()), QPointF(p.x() + 6, p.y()))
                painter.drawLine(QPointF(p.x(), p.y() - 6), QPointF(p.x(), p.y() + 6))
                painter.drawText(p.x() + 8, p.y() + 12, t.tid)

        if opt.get("show_errors", True):
            painter.setPen(QPen(WARN, 1.5, Qt.DashLine))
            for err in self.view.get("error_vectors", []):
                a = self.world_to_screen(err["truth_x"], err["truth_y"])
                b = self.world_to_screen(err["meas_x"], err["meas_y"])
                painter.drawLine(a, b)
                painter.drawEllipse(b, 3, 3)

    def _draw_scale(self, painter: QPainter) -> None:
        candidates = [0.2, 0.5, 1.0, 2.0, 5.0, 10.0, 20.0]
        meters = next((m for m in candidates if m * self.scale >= 70), candidates[-1])
        x0, y0 = 18.0, self.height() - 22.0
        x1 = x0 + meters * self.scale
        painter.setPen(QPen(TEXT, 2))
        painter.drawLine(QPointF(x0, y0), QPointF(x1, y0))
        painter.drawLine(QPointF(x0, y0 - 5), QPointF(x0, y0 + 5))
        painter.drawLine(QPointF(x1, y0 - 5), QPointF(x1, y0 + 5))
        painter.drawText(QPointF(x0, y0 - 8), f"{meters:g} m")

    def _draw_legend(self, painter: QPainter) -> None:
        entries = [
            ("原始检测(空心)", "#e0e8f2"), ("建图(实心)", "#4b9cff"),
            ("真值(十字)", TRUTH.name()), ("误差矢量", WARN.name()),
        ]
        x, y = 14.0, 50.0
        font = QFont()
        font.setPointSize(8)
        painter.setFont(font)
        for label, color in entries:
            painter.setPen(QPen(QColor(color), 2))
            painter.drawLine(QPointF(x, y - 4), QPointF(x + 14, y - 4))
            painter.setPen(TEXT)
            painter.drawText(QPointF(x + 20, y), label)
            y += 16

    def paintEvent(self, event) -> None:
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing, True)
        painter.fillRect(self.rect(), BG)
        self._draw_grid(painter)
        if self.view.get("options", {}).get("show_fov", True):
            self._draw_fov(painter)
        if self.view.get("options", {}).get("show_path", True):
            self._draw_path(painter)
        self._draw_cones(painter)
        self._draw_legend(painter)
        self._draw_scale(painter)
        painter.end()
