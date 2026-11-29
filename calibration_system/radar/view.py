"""ARS548 point-cloud and corner-reflector distance widgets."""

import math
import time

import numpy as np
from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import (
    QFrame,
    QGridLayout,
    QLabel,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)

from calibration_system.integrated_calibration.core.theme import COLORS
from calibration_system.integrated_calibration.lidar.view import PointCloudView


class RadarPointCloudView(PointCloudView):
    """PointCloud2 preview specialized for the ARS548 detection topic."""

    PROJECTION_Y = 0.5
    POINT_COLOR = "#155eaa"
    TARGET_COLOR = "#c52236"
    TARGET_SIZE = 12
    TARGET_TIMEOUT_MS = 1000
    DISPLAY_RATIOS = (100, 80, 60, 40, 20)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.detection = None
        self.candidates = np.empty((0, 3))
        self._candidate_frame = ""
        self._detected_at = 0.0
        self._target_timer = QTimer(self)
        self._target_timer.setSingleShot(True)
        self._target_timer.timeout.connect(self.set_detection)
        self.set_source_label("RADAR", "continental")
        self.setMinimumSize(230, 220)
        self.set_point_size(5)
        self.point_ratio = 100
        self._full_points = self.points
        self._full_intensity = self.intensity

    def set_points(self, points):
        super().set_points(points)
        self._full_points = self.points
        self._full_intensity = self.intensity
        self._apply_point_ratio()

    def set_point_ratio(self, percent):
        if percent not in self.DISPLAY_RATIOS:
            raise ValueError("unsupported point display percentage")
        self.point_ratio = int(percent)
        self._apply_point_ratio()

    def _apply_point_ratio(self):
        count = len(self._full_points)
        shown = math.ceil(count * self.point_ratio / 100)
        if 0 < shown < count:
            indices = np.linspace(0, count - 1, shown, dtype=int)
            self.points = self._full_points[indices]
            self.intensity = self._full_intensity[indices]
        else:
            self.points = self._full_points
            self.intensity = self._full_intensity
        self._last_point_count = len(self.points)
        self.update()

    def _fit_to_points(self):
        if not len(self.points):
            return
        # Include every detection and the origin, not LiDAR's 1-99% fit.
        self.center = np.zeros(3, dtype=float)
        points = np.vstack((self.points, self.center))
        right, up = self._camera_coordinates(points)
        mid_right = (float(right.min()) + float(right.max())) / 2
        mid_up = (float(up.min()) + float(up.max())) / 2
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        self.center = (
            mid_right * np.array([cy, -sy, 0.0]) +
            mid_up * np.array([sy * sp, cy * sp, cp]))
        scale_span = max(
            float(np.ptp(right)) / max(1, self.width() - 40),
            float(np.ptp(up)) / max(1, self.height() - 110))
        self.span = max(4.0, min(self.width(), self.height()) * scale_span * 1.05)
        self._fit_on_next_frame = False

    def _draw_points(self, painter, visible_pixels, visible_intensity):
        if not len(visible_pixels):
            return
        # A single opaque FlatColor pass: no RCS cutoff, outline or faded points.
        pen = QPen(QColor(self.POINT_COLOR), self.point_size)
        pen.setCapStyle(Qt.RoundCap)
        painter.setPen(pen)
        painter.drawPoints(QPolygonF([QPointF(*point) for point in visible_pixels]))

    def set_detection(self, detection=None):
        self._target_timer.stop()
        self.detection = None
        self.candidates = np.empty((0, 3))
        if isinstance(detection, dict):
            candidates = []
            for point in (detection.get("candidates") or [])[:800]:
                try:
                    xyz = np.array([point[axis] for axis in "xyz"], dtype=float)
                    if xyz.shape == (3,) and np.isfinite(xyz).all():
                        candidates.append(xyz)
                except (KeyError, TypeError, ValueError):
                    continue
            self.candidates = np.asarray(candidates, dtype=float).reshape(-1, 3)
            self._candidate_frame = detection.get("frame_id", "")
        if isinstance(detection, dict) and detection.get("detected"):
            try:
                xyz = np.array([detection[axis] for axis in "xyz"], dtype=float)
                valid = xyz.shape == (3,) and np.isfinite(xyz).all()
            except (KeyError, TypeError, ValueError):
                valid = False
            if valid:
                self.detection = dict(detection, x=xyz[0], y=xyz[1], z=xyz[2])
        if self.detection or len(self.candidates):
            self._detected_at = time.monotonic()
            self._target_timer.start(self.TARGET_TIMEOUT_MS)
        self.update()

    def set_stream_state(self, state):
        super().set_stream_state(state)
        if self.stream_state != "online":
            self.set_detection(None)

    def _draw_overlay(self, painter):
        detection = self.detection
        if (self.stream_state != "online" or not len(self.points)
                or time.monotonic() - self._detected_at >= self.TARGET_TIMEOUT_MS / 1000):
            return
        if len(self.candidates) and self._candidate_frame == self._frame_id:
            pixels = self.project(self.candidates)
            visible = ((pixels[:, 0] >= 0) & (pixels[:, 0] < self.width()) &
                       (pixels[:, 1] >= 54) & (pixels[:, 1] < self.height() - 30))
            painter.save()
            pen = QPen(QColor(self.TARGET_COLOR), 8)
            pen.setCapStyle(Qt.RoundCap)
            painter.setPen(pen)
            painter.drawPoints(QPolygonF([QPointF(*p) for p in pixels[visible]]))
            painter.restore()
        if not detection or detection.get("frame_id") != self._frame_id:
            return
        # Project the detector's actual XYZ, independently of display sampling.
        xyz = np.array([[detection[axis] for axis in "xyz"]])
        x, y = self.project(xyz)[0]
        if not (0 <= x < self.width() and 54 <= y < self.height() - 30):
            return
        painter.save()
        painter.setPen(Qt.NoPen)
        painter.setBrush(QColor(self.TARGET_COLOR))
        painter.drawEllipse(QPointF(x, y), self.TARGET_SIZE / 2, self.TARGET_SIZE / 2)
        font = QFont(self.font())
        font.setPointSize(10)
        font.setWeight(QFont.DemiBold)
        painter.setFont(font)
        text = f"角反候选 {float(np.linalg.norm(xyz)):.2f} m"
        metrics = painter.fontMetrics()
        text = metrics.elidedText(text, Qt.ElideRight, max(1, self.width() - 28))
        width, height = metrics.horizontalAdvance(text) + 12, metrics.height() + 6
        left = x + 11 if x + 11 + width <= self.width() - 8 else x - 11 - width
        bounds = QRectF(max(8, min(left, self.width() - width - 8)),
                        max(54, min(y - height - 8, self.height() - height - 30)),
                        width, height)
        painter.fillRect(bounds, QColor(self.CANVAS_COLORS["canvas"]))
        painter.setPen(QColor(self.TARGET_COLOR))
        painter.drawText(bounds, Qt.AlignCenter, text)
        painter.restore()


class _RangeTrend(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.history = []
        self.expected = 0.0
        self.tolerance = 1.5
        self.setMinimumHeight(120)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def set_data(self, history, expected, tolerance):
        self.history = [float(value) for value in history
                        if isinstance(value, (int, float)) and math.isfinite(float(value))]
        self.expected = float(expected or 0.0)
        self.tolerance = float(tolerance or 0.0)
        self.update()

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor(COLORS["canvas"]))
        bounds = self.rect().adjusted(1, 1, -2, -2)
        painter.setPen(QPen(QColor(COLORS["plot_outline"]), 1))
        painter.drawRect(bounds)
        plot = QRectF(34, 12, max(1, self.width() - 46),
                      max(1, self.height() - 30))
        painter.setPen(QPen(QColor(COLORS["plot_grid"]), 1))
        for index in range(1, 4):
            y = plot.top() + plot.height() * index / 4.0
            painter.drawLine(QPointF(plot.left(), y), QPointF(plot.right(), y))

        if self.expected > 0.0:
            values = list(self.history) + [
                self.expected - self.tolerance, self.expected + self.tolerance]
        else:
            values = list(self.history)
        if not values:
            painter.setPen(QColor(COLORS["canvas_text"]))
            painter.drawText(plot, Qt.AlignCenter, "暂无真实距离历史")
            return
        low = min(values)
        high = max(values)
        if high - low < 0.2:
            margin = max(0.5, high * 0.05)
            low -= margin
            high += margin
        else:
            margin = (high - low) * 0.12
            low -= margin
            high += margin

        def y_for(value):
            return plot.bottom() - (value - low) / (high - low) * plot.height()

        painter.setPen(QColor(COLORS["canvas_text"]))
        font = QFont(self.font())
        font.setPointSize(8)
        painter.setFont(font)
        painter.drawText(QRectF(2, plot.top() - 5, 28, 16),
                         Qt.AlignRight | Qt.AlignTop, f"{high:.1f}")
        painter.drawText(QRectF(2, plot.bottom() - 11, 28, 16),
                         Qt.AlignRight | Qt.AlignBottom, f"{low:.1f}")

        if self.expected > 0.0 and self.tolerance > 0.0:
            painter.setPen(QPen(QColor(COLORS["warning"]), 1, Qt.DashLine))
            painter.drawLine(QPointF(plot.left(), y_for(self.expected)),
                             QPointF(plot.right(), y_for(self.expected)))
            painter.setPen(QColor(COLORS["warning"]))
            painter.drawText(QRectF(plot.left() + 4, plot.top(), 110, 16),
                             Qt.AlignLeft | Qt.AlignTop,
                             f"目标 {self.expected:.1f} m")

        if self.history:
            points = []
            count = len(self.history)
            for index, value in enumerate(self.history):
                x = plot.left() if count == 1 else (
                    plot.left() + index * plot.width() / (count - 1))
                points.append(QPointF(x, y_for(value)))
            painter.setPen(QPen(QColor(COLORS["primary"]), 2))
            for first, second in zip(points, points[1:]):
                painter.drawLine(first, second)
            painter.setBrush(QColor(COLORS["primary"]))
            painter.setPen(Qt.NoPen)
            for point in points[-min(12, len(points)):]:
                painter.drawEllipse(point, 2.5, 2.5)


class RadarRangePanel(QFrame):
    """Truthful current range readout with a compact real history chart."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("radarRangePanel")
        self.detection = None
        self.expected = 0.0
        self.tolerance = 1.5
        self.history = []
        layout = QVBoxLayout(self)
        layout.setContentsMargins(12, 10, 12, 11)
        layout.setSpacing(5)

        eyebrow = QLabel("CORNER REFLECTOR / RANGE")
        eyebrow.setObjectName("radarRangeEyebrow")
        layout.addWidget(eyebrow)
        title = QLabel("首选角反候选")
        title.setObjectName("radarRangeTitle")
        layout.addWidget(title)
        self.value = QLabel("—")
        self.value.setObjectName("radarRangeValue")
        layout.addWidget(self.value)
        self.status = QLabel("等待真实检测")
        self.status.setObjectName("radarRangeStatus")
        layout.addWidget(self.status)

        meta = QGridLayout()
        meta.setHorizontalSpacing(9)
        meta.setVerticalSpacing(3)
        self.meta = {}
        for row, (key, label, value) in enumerate((
                ("mode", "环境 / 候选", "—"),
                ("target", "期望 / 容差", "无优先距离"),
                ("error", "距离误差", "—"),
                ("samples", "历史样本", "0"),
                ("sigma", "距离 σ", "—"))):
            key_label = QLabel(label)
            key_label.setObjectName("radarRangeMeta")
            value_label = QLabel(value)
            value_label.setObjectName("radarRangeMeta")
            value_label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            meta.addWidget(key_label, row, 0)
            meta.addWidget(value_label, row, 1)
            self.meta[key] = value_label
        layout.addLayout(meta)
        self.trend = _RangeTrend()
        layout.addWidget(self.trend, 1)

    def set_targets(self, expected, tolerance):
        self.expected = float(expected or 0.0)
        self.tolerance = float(tolerance or 0.0)
        self.meta["target"].setText(
            "无优先距离" if self.expected <= 0.0
            else f"{self.expected:.1f} ± {self.tolerance:.1f} m")
        self._refresh()

    def set_detection(self, detection):
        mode = {"indoor": "室内", "outdoor": "室外"}.get((detection or {}).get("mode"), "—")
        count = len((detection or {}).get("candidates", []))
        self.meta["mode"].setText(f"{mode} / {count}")
        self.detection = detection if detection and detection.get("detected") else None
        self._refresh()

    def set_history(self, history):
        values = []
        for item in history or []:
            value = item.get("range") if isinstance(item, dict) else item
            try:
                value = float(value)
            except (TypeError, ValueError):
                continue
            if math.isfinite(value):
                values.append(value)
        self.history = values[-120:]
        self.meta["samples"].setText(str(len(self.history)))
        if len(self.history) >= 2:
            mean = sum(self.history) / len(self.history)
            sigma = math.sqrt(sum((value - mean) ** 2 for value in self.history)
                              / len(self.history))
            self.meta["sigma"].setText(f"{sigma:.3f} m")
        else:
            self.meta["sigma"].setText("—")
        self._refresh()

    def _refresh(self):
        if self.detection is None:
            self.value.setText("—")
            self.status.setText("当前没有满足条件的角反候选")
            self.status.setProperty("active", False)
            self.meta["error"].setText("—")
        else:
            distance = float(self.detection.get("range", float("nan")))
            self.value.setText(f"{distance:.3f} m" if math.isfinite(distance) else "—")
            error = distance - self.expected if self.expected > 0.0 else None
            if error is None:
                text = "已捕获候选 · 未设优先距离"
            else:
                text = ("已捕获候选 · 在容差内" if abs(error) <= self.tolerance
                        else "已捕获候选 · 超出容差")
            self.status.setText(text)
            self.status.setProperty("active", True)
            self.meta["error"].setText("—" if error is None else f"{error:+.3f} m")
        self.status.style().unpolish(self.status)
        self.status.style().polish(self.status)
        self.status.update()
        self.trend.set_data(self.history, self.expected, self.tolerance)
