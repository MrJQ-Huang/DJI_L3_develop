"""Bounded 3D point-cloud preview; NumPy/Qt only, no ROS or vendor SDK."""
import math
import os

import numpy as np
from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QFont, QImage, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QOpenGLWidget, QSizePolicy, QWidget

from calibration_system.integrated_calibration.core.theme import COLORS


_USE_GL = (os.environ.get("QT_QPA_PLATFORM") not in ("offscreen", "minimal") and
           os.environ.get("AGPS_POINTCLOUD_RENDERER") != "software" and
           bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")))


class PointCloudView(QOpenGLWidget if _USE_GL else QWidget):
    """Interactive projected point-cloud canvas with truthful empty states."""

    CANVAS_COLORS = COLORS
    PROJECTION_Y = 0.72
    MIN_POINT_SIZE = 1
    MAX_POINT_SIZE = 8

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(480, 360)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.points = np.empty((0, 3), dtype=float)
        self.intensity = np.empty((0,), dtype=float)
        self.center = np.zeros(3, dtype=float)
        self.last_mouse = None
        self._fit_on_next_frame = True
        self._stream_state = "offline"
        self._last_point_count = 0
        self._source_label = "LIVE"
        self._frame_id = "hesai_lidar"
        self._gpu = None
        self._gpu_failed = False
        self.renderer_name = "NumPy raster"
        self.point_size = 2
        self.reset_view()
        self.setToolTip(
            "左键旋转；右键/中键平移；滚轮缩放。"
            "红 X、绿 Y、蓝 Z 的交点为雷达原点。")

    def set_point_size(self, size):
        size = max(self.MIN_POINT_SIZE, min(self.MAX_POINT_SIZE, int(size)))
        if size != self.point_size:
            self.point_size = size
            self.update()

    def set_source_label(self, label, frame_id=None):
        """Set the truthful origin of the points currently shown."""
        text = str(label or "LIVE").strip().upper()
        self._source_label = text if text in ("LIVE", "PLAYBACK", "RADAR") else "LIVE"
        if frame_id:
            self._frame_id = str(frame_id)
        self.update()

    def set_stream_state(self, state):
        state = str(state or "offline")
        self._stream_state = state if state in ("online", "waiting", "stale", "error") else "offline"
        self.update()

    @property
    def stream_state(self):
        """Presentation state, independent of whether a worker process exists."""
        return self._stream_state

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
        if isinstance(points, list) and points and isinstance(points[0], dict):
            points = [
                [
                    item.get("x"),
                    item.get("y"),
                    item.get("z"),
                    item.get("intensity"),
                ]
                for item in points
            ]
        try:
            array = np.asarray(points, dtype=np.float32)
            if array.ndim != 2 or array.shape[1] < 3:
                raise ValueError("point preview must have at least x/y/z")
            array = array[:, :4]
            valid = np.isfinite(array[:, :3]).all(axis=1)
            self.points = array[valid, :3]
            self.intensity = (
                array[valid, 3]
                if array.shape[1] >= 4
                else np.full(len(self.points), np.nan))
        except (ValueError, TypeError):
            self.points = np.empty((0, 3), dtype=float)
            self.intensity = np.empty((0,), dtype=float)
        self._last_point_count = len(self.points)
        if len(self.points):
            self._stream_state = "online"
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
        low = np.percentile(self.points, 1, axis=0)
        high = np.percentile(self.points, 99, axis=0)
        low = np.minimum(low, 0.0)
        high = np.maximum(high, 0.0)
        inlier = np.logical_and(
            (self.points >= low).all(axis=1),
            (self.points <= high).all(axis=1))
        fit_points = np.vstack((
            self.points[inlier],
            np.zeros((1, 3), dtype=float)))
        self.center = (low + high) / 2.0
        right, up = self._camera_coordinates(fit_points)
        extent = max(float(np.ptp(right)), float(np.ptp(up)), 1.0)
        self.span = max(4.0, extent * 1.18)
        self._fit_on_next_frame = False

    def project(self, points):
        right, up = self._camera_coordinates(points)
        scale = min(self.width(), self.height()) / self.span
        return np.column_stack((
            self.width() / 2 + self.pan.x() + right * scale,
            self.height() * self.PROJECTION_Y + self.pan.y() - up * scale))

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
        if len(visible_pixels) > 2048:
            self._draw_batch(painter, visible_pixels, visible_intensity)
            return
        finite_intensity = np.isfinite(visible_intensity)
        if not finite_intensity.any():
            pen = QPen(QColor(COLORS["primary"]), self.point_size)
            pen.setCapStyle(Qt.RoundCap)
            painter.setPen(pen)
            painter.drawPoints(QPolygonF([
                QPointF(*point) for point in visible_pixels]))
            return

        values = visible_intensity.copy()
        fallback = float(np.nanmedian(values[finite_intensity]))
        values[~finite_intensity] = fallback
        low, high = np.percentile(values, (2, 98))
        if not np.isfinite(low) or not np.isfinite(high) or high <= low:
            normalized = np.full(len(values), 0.55)
        else:
            normalized = np.clip(
                (values - low) / (high - low), 0.0, 1.0)
        buckets = np.minimum((normalized * 31).astype(int), 31)
        for bucket in range(32):
            selected = buckets == bucket
            if not selected.any():
                continue
            # Cyan -> lime -> amber encodes the existing intensity field.
            hue = 0.52 - 0.38 * bucket / 31.0
            pen = QPen(QColor.fromHsvF(hue, 0.72, 1.0), self.point_size)
            pen.setCapStyle(Qt.RoundCap)
            painter.setPen(pen)
            painter.drawPoints(QPolygonF([
                QPointF(*point) for point in visible_pixels[selected]]))

    @staticmethod
    def _point_colors(intensity):
        finite = np.isfinite(intensity)
        if not finite.any():
            return np.tile(np.array(QColor(COLORS["primary"]).getRgb(), dtype=np.uint8),
                           (len(intensity), 1))
        values = np.where(finite, intensity, np.nanmedian(intensity[finite]))
        low, high = np.percentile(values, (2, 98))
        normal = np.clip((values - low) / (high - low), 0, 1) if high > low else np.full(len(values), .55)
        buckets = np.minimum((normal * 31).astype(np.uint8), 31)
        palette = np.array([QColor.fromHsvF(.52 - .38 * i / 31, .72, 1).getRgb()
                            for i in range(32)], dtype=np.uint8)
        return palette[buckets]

    def _draw_batch(self, painter, pixels, intensity):
        colors = self._point_colors(intensity)
        if _USE_GL and not self._gpu_failed:
            painter.beginNativePainting()
            try:
                if self._gpu is None:
                    from .gl_points import GLPointBatch
                    self._gpu = GLPointBatch(self.context())
                    self.renderer_name = self._gpu.renderer
                    self.context().aboutToBeDestroyed.connect(self._release_gpu)
                self._gpu.paint(pixels, colors, self.width(), self.height(),
                                self.devicePixelRatioF(), self.point_size)
                return
            except (RuntimeError, AttributeError, TypeError) as exc:
                self._gpu_failed = True
                self.renderer_name = "NumPy raster (OpenGL unavailable: " + str(exc) + ")"
            finally:
                painter.endNativePainting()
        # Headless/software fallback: vectorized pixel writes, no per-point Qt objects.
        ratio = self.devicePixelRatioF()
        width, height = math.ceil(self.width() * ratio), math.ceil(self.height() * ratio)
        image = np.zeros((height, width, 4), dtype=np.uint8)
        xy = (pixels * ratio).astype(np.int32)
        diameter = max(1, round(self.point_size * ratio))
        center = (diameter - 1) / 2
        # Rasterize a solid disk in device pixels, matching the GL diameter.
        for row in range(diameter):
            for column in range(diameter):
                if (row - center) ** 2 + (column - center) ** 2 > (diameter / 2) ** 2:
                    continue
                x = xy[:, 0] + column - (diameter - 1) // 2
                y = xy[:, 1] + row - (diameter - 1) // 2
                valid = (x >= 0) & (x < width) & (y >= 0) & (y < height)
                image[y[valid], x[valid]] = colors[valid]
        bitmap = QImage(image.data, width, height, image.strides[0], QImage.Format_RGBA8888)
        bitmap.setDevicePixelRatio(ratio)
        painter.drawImage(0, 0, bitmap)

    def _release_gpu(self):
        if self._gpu is not None:
            self.makeCurrent()
            self._gpu.close()
            self._gpu = None
            self.doneCurrent()

    def _draw_panel_label(self, painter, rect, title, detail):
        painter.setPen(QColor(self.CANVAS_COLORS["canvas_title"]))
        font = QFont(self.font())
        font.setPointSize(9)
        font.setBold(True)
        painter.setFont(font)
        painter.drawText(
            rect, Qt.AlignLeft | Qt.AlignTop,
            painter.fontMetrics().elidedText(title, Qt.ElideRight, int(rect.width())))
        detail_rect = QRectF(
            rect.left(), rect.top() + 17, rect.width(), rect.height() - 17)
        font.setPointSize(8)
        font.setBold(False)
        painter.setFont(font)
        painter.setPen(QColor(self.CANVAS_COLORS["canvas_text"]))
        painter.drawText(
            detail_rect, Qt.AlignLeft | Qt.AlignTop,
            painter.fontMetrics().elidedText(detail, Qt.ElideRight, int(rect.width())))

    def empty_state_text(self):
        if self._stream_state == "online":
            return "当前帧无有效点", "数据流正常；当前帧没有可显示的点坐标"
        if self._stream_state == "waiting":
            return "正在等待点云", "采集已启动；等待首帧数据到达"
        if self._stream_state == "error":
            return "点云暂不可用", "请查看设备状态和运行日志中的具体原因"
        if self._source_label == "RADAR":
            title = (
                "毫米波点云数据已中断"
                if self._stream_state == "stale"
                else "等待毫米波点云")
            detail = (
                "未收到 /detection_points；请检查 Nebula 驱动和 ROS 2 链路"
                if self._stream_state == "stale"
                else "未收到 /detection_points，请检查驱动与 ROS 2 数据链路")
        else:
            title = (
                "数据流已中断"
                if self._stream_state == "stale"
                else ("等待回放点云" if self._source_label == "PLAYBACK"
                      else "等待激光雷达点云"))
            detail = (
                "未收到实时帧，请检查设备供电、网线、UDP 端口和源端口过滤"
                if self._stream_state == "stale"
                else ("启动回放后，这里显示录制点云预览"
                      if self._source_label == "PLAYBACK"
                      else "启动采集后，这里显示受限实时预览"))
        return title, detail

    def _draw_empty_state(self, painter):
        title, detail = self.empty_state_text()

        # Keep the message above the default origin marker, not below the
        # midpoint: small paired-camera canvases can be only 195 px high.
        width = max(0, self.width() - 28)
        title_top = max(54.0, self.height() * 0.31)
        title_top = min(title_top, max(54.0, self.height() - 94.0))
        title_rect = QRectF(14, title_top, width, 26)
        detail_rect = QRectF(14, title_top + 28, width, 20)
        axis_pixels = self.project(np.asarray(
            [[0, 0, 0], [2, 0, 0], [0, 2, 0], [0, 0, 2]]))
        axis_bounds = QRectF(
            float(axis_pixels[:, 0].min()) - 4,
            float(axis_pixels[:, 1].min()) - 14,
            float(np.ptp(axis_pixels[:, 0])) + 28,
            float(np.ptp(axis_pixels[:, 1])) + 32)
        for candidate in (title_top, 54.0, self.height() - 94.0):
            block = QRectF(14, candidate, width, 48)
            if candidate >= 54 and not block.intersects(axis_bounds):
                title_rect.moveTop(candidate)
                detail_rect.moveTop(candidate + 28)
                break

        # Decorative rings are optional; text and coordinates take priority.
        if title_rect.top() >= 134 and self.width() >= 360:
            center = QPointF(self.width() * 0.5, title_rect.top() - 38)
            emblem = QRectF(center.x() - 28, center.y() - 28, 56, 56)
            if not emblem.intersects(axis_bounds):
                painter.setPen(QPen(QColor(self.CANVAS_COLORS["plot_grid_major"]), 1))
                painter.drawEllipse(center, 20, 20)
                painter.drawEllipse(center, 8, 8)
                painter.drawLine(
                    QPointF(center.x() - 28, center.y()),
                    QPointF(center.x() + 28, center.y()))
                painter.drawLine(
                    QPointF(center.x(), center.y() - 28),
                    QPointF(center.x(), center.y() + 28))
        painter.setPen(QColor(self.CANVAS_COLORS["canvas_title"]))
        font = QFont(self.font())
        font.setPointSize(12)
        font.setBold(True)
        painter.setFont(font)
        painter.drawText(
            title_rect, Qt.AlignCenter,
            painter.fontMetrics().elidedText(title, Qt.ElideRight, width))
        painter.setPen(QColor(self.CANVAS_COLORS["canvas_text"]))
        font.setPointSize(9)
        font.setBold(False)
        painter.setFont(font)
        painter.drawText(
            detail_rect, Qt.AlignCenter,
            painter.fontMetrics().elidedText(detail, Qt.ElideRight, width))

    def paintEvent(self, _event):
        if _USE_GL:
            super().paintEvent(_event)
        else:
            self._paint_canvas()

    def paintGL(self):
        self._paint_canvas()

    def _draw_overlay(self, painter):
        """Optional sensor annotations drawn in the same painter pass."""

    def _paint_canvas(self):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor(self.CANVAS_COLORS["canvas"]))

        bounds = self.rect().adjusted(1, 1, -2, -2)
        painter.setPen(QPen(QColor(self.CANVAS_COLORS["plot_outline"]), 1))
        painter.drawRect(bounds)

        # A restrained technical grid keeps the plot readable without adding
        # data that was not present in the incoming frame.
        painter.setPen(QPen(QColor(self.CANVAS_COLORS["plot_grid"]), 1))
        grid_extent = max(20.0, self.span * 1.1)
        step = self._grid_step()
        grid_values = np.arange(
            -grid_extent, grid_extent + step * 0.5, step)
        for value in grid_values:
            for segment in (
                    ([value, -grid_extent, 0],
                     [value, grid_extent, 0]),
                    ([-grid_extent, value, 0],
                     [grid_extent, value, 0])):
                pixels = self.project(np.asarray(segment))
                painter.drawLine(
                    QPointF(*pixels[0]), QPointF(*pixels[1]))

        major_step = step * 5
        painter.setPen(QPen(QColor(self.CANVAS_COLORS["plot_grid_major"]), 1))
        for value in np.arange(
                -grid_extent, grid_extent + major_step * 0.5, major_step):
            pixels = self.project(np.asarray(
                [[value, -grid_extent, 0],
                 [value, grid_extent, 0],
                 [-grid_extent, value, 0],
                 [grid_extent, value, 0]]))
            painter.drawLine(QPointF(*pixels[0]), QPointF(*pixels[1]))
            painter.drawLine(QPointF(*pixels[2]), QPointF(*pixels[3]))

        painter.setPen(QPen(QColor(self.CANVAS_COLORS["plot_grid_major"]), 1))
        axis_pixels = self.project(np.asarray(
            [[-grid_extent, 0, 0], [grid_extent, 0, 0],
             [0, -grid_extent, 0], [0, grid_extent, 0]]))
        painter.drawLine(QPointF(*axis_pixels[0]), QPointF(*axis_pixels[1]))
        painter.drawLine(QPointF(*axis_pixels[2]), QPointF(*axis_pixels[3]))

        if len(self.points):
            pixels = self.project(self.points)
            visible_mask = (
                (pixels[:, 0] >= 0) & (pixels[:, 0] < self.width()) &
                (pixels[:, 1] >= 0) & (pixels[:, 1] < self.height()))
            self._draw_points(
                painter, pixels[visible_mask], self.intensity[visible_mask])
        else:
            self._draw_empty_state(painter)

        origin = self.project(np.zeros((1, 3)))[0]
        for label, vector, color in (
                ("X", [2, 0, 0], self.CANVAS_COLORS["axis_x"]),
                ("Y", [0, 2, 0], self.CANVAS_COLORS["axis_y"]),
                ("Z", [0, 0, 2], self.CANVAS_COLORS["axis_z"])):
            tip = self.project(np.asarray([vector]))[0]
            painter.setPen(QPen(QColor(color), 2))
            painter.drawLine(QPointF(*origin), QPointF(*tip))
            painter.drawText(
                QPointF(tip[0] + 5, tip[1] + 4), label)

        self._draw_overlay(painter)
        self._draw_panel_label(
            painter,
            QRectF(14, 13, max(0, self.width() - (288 if self.width() >= 620 else 28)), 38),
            f"{self._source_label} POINT CLOUD / PROJECTED VIEW",
            f"{self._last_point_count:,} points · grid {step:g} m")
        painter.setPen(QColor(self.CANVAS_COLORS["canvas_text"]))
        if self.width() >= 620:
            painter.drawText(
                QRectF(self.width() - 260, 14, 246, 20),
                Qt.AlignRight | Qt.AlignTop,
                "LMB rotate  ·  RMB pan  ·  WHEEL zoom")

        painter.setPen(QColor(self.CANVAS_COLORS["canvas_text"]))
        painter.drawText(
            QRectF(14, self.height() - 27, max(0, self.width() - 28), 16),
            Qt.AlignLeft | Qt.AlignBottom,
            painter.fontMetrics().elidedText(
                f"ORIGIN 0,0,0  ·  FRAME {self._frame_id}", Qt.ElideRight,
                max(0, self.width() - 28)))

    def mousePressEvent(self, event):
        self.last_mouse = event.pos()
        event.accept()

    def mouseMoveEvent(self, event):
        if self.last_mouse is None:
            return
        delta = event.pos() - self.last_mouse
        self.last_mouse = event.pos()
        if event.buttons() & Qt.LeftButton:
            self.yaw += delta.x() * 0.008
            self.pitch = max(
                -1.55, min(1.55, self.pitch + delta.y() * 0.008))
        elif event.buttons() & (Qt.RightButton | Qt.MiddleButton):
            self.pan += QPointF(delta)
        self.update()
        event.accept()

    def mouseReleaseEvent(self, event):
        self.last_mouse = None
        event.accept()

    def leaveEvent(self, _event):
        self.last_mouse = None

    def wheelEvent(self, event):
        self.span = max(
            2.0,
            min(500.0, self.span * math.exp(
                -event.angleDelta().y() / 1000)))
        self.update()
        event.accept()
