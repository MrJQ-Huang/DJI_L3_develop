"""Bounded 3D preview; NumPy/Qt only, no ROS or vendor SDK."""
import math
import numpy as np
from PyQt5.QtCore import QPointF, Qt
from PyQt5.QtGui import QColor, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QWidget


class PointCloudView(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(400, 300)
        self.points = np.empty((0, 3), dtype=float)
        self.intensity = np.empty((0,), dtype=float)
        self.center = np.zeros(3, dtype=float)
        self.last_mouse = None
        self._fit_on_next_frame = True
        self.reset_view()
        self.setToolTip("左键旋转；右键/中键平移；滚轮缩放。红 X、绿 Y、蓝 Z 的交点为雷达原点。")

    def reset_view(self):
        self.yaw = 0.8
        self.pitch = 0.6
        self.span = 25.0
        self.pan = QPointF()
        self._fit_on_next_frame = True
        if len(self.points):
            self._fit_to_points()
        self.update()

    def set_points(self, points):
        had_points = bool(len(self.points))
        try:
            array = np.asarray(points, dtype=float)
            if array.ndim != 2 or array.shape[1] < 3:
                raise ValueError("point preview must have at least x/y/z")
            array = array[:, :4]
            valid = np.isfinite(array[:, :3]).all(axis=1)
            self.points = array[valid, :3]
            self.intensity = (array[valid, 3] if array.shape[1] >= 4
                              else np.full(len(self.points), np.nan))
        except (ValueError, TypeError):
            self.points = np.empty((0, 3), dtype=float)
            self.intensity = np.empty((0,), dtype=float)
        if len(self.points) and (not had_points or self._fit_on_next_frame):
            self._fit_to_points()
        self.update()

    def _camera_coordinates(self, points):
        relative = points - self.center
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        right = relative[:, 0] * cy - relative[:, 1] * sy
        depth = relative[:, 0] * sy + relative[:, 1] * cy
        up = depth * sp + relative[:, 2] * cp
        return right, up

    def _fit_to_points(self):
        if not len(self.points):
            return
        # Ignore a few isolated returns when choosing the initial camera, but
        # always include the LiDAR origin so the axes remain useful.
        low = np.percentile(self.points, 1, axis=0)
        high = np.percentile(self.points, 99, axis=0)
        low = np.minimum(low, 0.0)
        high = np.maximum(high, 0.0)
        inlier = np.logical_and((self.points >= low).all(axis=1),
                                (self.points <= high).all(axis=1))
        fit_points = self.points[inlier]
        fit_points = np.vstack((fit_points, np.zeros((1, 3), dtype=float)))
        self.center = (low + high) / 2.0
        right, up = self._camera_coordinates(fit_points)
        extent = max(float(np.ptp(right)), float(np.ptp(up)), 1.0)
        self.span = max(4.0, extent * 1.18)
        self._fit_on_next_frame = False

    def project(self, points):
        right, up = self._camera_coordinates(points)
        scale = min(self.width(), self.height()) / self.span
        return np.column_stack((self.width()/2 + self.pan.x() + right * scale,
                                self.height()*0.72 + self.pan.y() - up * scale))

    def _grid_step(self):
        target = max(self.span / 10.0, 1.0)
        exponent = math.floor(math.log10(target))
        base = 10.0 ** exponent
        for factor in (1.0, 2.0, 5.0, 10.0):
            step = factor * base
            if step >= target:
                return step
        return 10.0 * base

    def _draw_points(self, painter, visible_pixels, visible_intensity):
        if not len(visible_pixels):
            return
        finite_intensity = np.isfinite(visible_intensity)
        if not finite_intensity.any():
            painter.setPen(QPen(QColor("#59d8ff"), 2))
            painter.drawPoints(QPolygonF([QPointF(*p) for p in visible_pixels]))
            return

        values = visible_intensity.copy()
        fallback = float(np.nanmedian(values[finite_intensity]))
        values[~finite_intensity] = fallback
        low, high = np.percentile(values, (2, 98))
        if not np.isfinite(low) or not np.isfinite(high) or high <= low:
            normalized = np.full(len(values), 0.55)
        else:
            normalized = np.clip((values - low) / (high - low), 0.0, 1.0)
        buckets = np.minimum((normalized * 31).astype(int), 31)
        for bucket in range(32):
            selected = buckets == bucket
            if not selected.any():
                continue
            hue = 0.66 - 0.66 * bucket / 31.0
            painter.setPen(QPen(QColor.fromHsvF(hue, 0.86, 1.0), 2))
            painter.drawPoints(QPolygonF([QPointF(*p) for p in visible_pixels[selected]]))

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor("#101923"))
        painter.setPen(QPen(QColor("#283745"), 1))
        grid_extent = max(20.0, self.span * 1.1)
        step = self._grid_step()
        grid_values = np.arange(-grid_extent, grid_extent + step * 0.5, step)
        for v in grid_values:
            for segment in ([[v, -grid_extent, 0], [v, grid_extent, 0]],
                            [[-grid_extent, v, 0], [grid_extent, v, 0]]):
                p = self.project(np.asarray(segment))
                painter.drawLine(QPointF(*p[0]), QPointF(*p[1]))
        painter.setPen(QPen(QColor("#59d8ff"), 2))
        if len(self.points):
            pixels = self.project(self.points)
            visible_mask = ((pixels[:, 0] >= 0) & (pixels[:, 0] < self.width()) &
                            (pixels[:, 1] >= 0) & (pixels[:, 1] < self.height()))
            self._draw_points(painter, pixels[visible_mask], self.intensity[visible_mask])
        else:
            painter.setPen(QColor("#c4cfd8"))
            painter.drawText(self.rect(), Qt.AlignCenter, "等待激光雷达点云")
        origin = self.project(np.zeros((1, 3)))[0]
        for label, vector, color in (("X", [2, 0, 0], "#ff6565"),
                                     ("Y", [0, 2, 0], "#66e68a"),
                                     ("Z", [0, 0, 2], "#719aff")):
            tip = self.project(np.asarray([vector]))[0]
            painter.setPen(QPen(QColor(color), 2))
            painter.drawLine(QPointF(*origin), QPointF(*tip))
            painter.drawText(QPointF(*tip), label)
        painter.setPen(QColor("#c4cfd8"))
        painter.drawText(12, 22, f"原点 (0, 0, 0) · 网格 {step:g} m · 左键旋转 / 右键平移 / 滚轮缩放")

    def mousePressEvent(self, event):
        self.last_mouse = event.pos()

    def mouseMoveEvent(self, event):
        if self.last_mouse is None:
            return
        delta = event.pos() - self.last_mouse
        self.last_mouse = event.pos()
        if event.buttons() & Qt.LeftButton:
            self.yaw += delta.x() * 0.008
            self.pitch = max(-1.55, min(1.55, self.pitch + delta.y() * 0.008))
        elif event.buttons() & (Qt.RightButton | Qt.MiddleButton):
            self.pan += QPointF(delta)
        self.update()

    def wheelEvent(self, event):
        self.span = max(2.0, min(500.0, self.span * math.exp(-event.angleDelta().y()/1000)))
        self.update()
        event.accept()
