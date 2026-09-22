"""ARS548 point-cloud and corner-reflector distance widgets."""

import math

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QFont, QPainter, QPen
from PyQt5.QtWidgets import (
    QFrame,
    QGridLayout,
    QLabel,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)

from calibration_system.lidar.view import PointCloudView


class RadarPointCloudView(PointCloudView):
    """PointCloud2 preview specialized for the ARS548 detection topic."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.detection = None
        self.set_source_label("RADAR", "continental")
        self.setMinimumSize(420, 360)

    def set_detection(self, detection):
        """Compatibility hook for the existing radar page lifecycle."""
        self.detection = detection
        self.update()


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
        painter.fillRect(self.rect(), QColor("#081820"))
        bounds = self.rect().adjusted(1, 1, -2, -2)
        painter.setPen(QPen(QColor("#1F4654"), 1))
        painter.drawRect(bounds)
        plot = QRectF(34, 12, max(1, self.width() - 46),
                      max(1, self.height() - 30))
        painter.setPen(QPen(QColor("#173640"), 1))
        for index in range(1, 4):
            y = plot.top() + plot.height() * index / 4.0
            painter.drawLine(QPointF(plot.left(), y), QPointF(plot.right(), y))

        if self.expected > 0.0:
            values = list(self.history) + [
                self.expected - self.tolerance, self.expected + self.tolerance]
        else:
            values = list(self.history)
        if not values:
            painter.setPen(QColor("#6D909B"))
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

        painter.setPen(QColor("#7598A4"))
        font = QFont(self.font())
        font.setPointSize(8)
        painter.setFont(font)
        painter.drawText(QRectF(2, plot.top() - 5, 28, 16),
                         Qt.AlignRight | Qt.AlignTop, f"{high:.1f}")
        painter.drawText(QRectF(2, plot.bottom() - 11, 28, 16),
                         Qt.AlignRight | Qt.AlignBottom, f"{low:.1f}")

        if self.expected > 0.0 and self.tolerance > 0.0:
            painter.setPen(QPen(QColor("#9E7C38"), 1, Qt.DashLine))
            painter.drawLine(QPointF(plot.left(), y_for(self.expected)),
                             QPointF(plot.right(), y_for(self.expected)))
            painter.setPen(QColor("#B9954A"))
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
            painter.setPen(QPen(QColor("#56D8E8"), 2))
            for first, second in zip(points, points[1:]):
                painter.drawLine(first, second)
            painter.setBrush(QColor("#56D8E8"))
            painter.setPen(Qt.NoPen)
            for point in points[-min(12, len(points)):]:
                painter.drawEllipse(point, 2.5, 2.5)


class RadarRangePanel(QFrame):
    """Truthful current range readout with a compact real history chart."""

    _STYLE = """
    QFrame#radarRangePanel {
        background: #F4FBFE;
        border: 1px solid #B8D8E5;
        border-radius: 7px;
    }
    QLabel#radarRangeEyebrow {
        color: #187C9E;
        font-size: 10px;
        font-weight: 800;
        letter-spacing: 1px;
    }
    QLabel#radarRangeTitle {
        color: #163B50;
        font-size: 15px;
        font-weight: 800;
    }
    QLabel#radarRangeValue {
        color: #153F53;
        font-size: 28px;
        font-weight: 800;
    }
    QLabel#radarRangeStatus {
        color: #AD6D10;
        font-size: 11px;
        font-weight: 700;
    }
    QLabel#radarRangeStatus[active="true"] {
        color: #16835E;
    }
    QLabel#radarRangeMeta {
        color: #557687;
        font-size: 11px;
    }
    """

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("radarRangePanel")
        self.setStyleSheet(self._STYLE)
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
        title = QLabel("角反当前距离")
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
                ("target", "期望 / 容差", "自动"),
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
            "自动" if self.expected <= 0.0
            else f"{self.expected:.1f} ± {self.tolerance:.1f} m")
        self._refresh()

    def set_detection(self, detection):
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
            in_tolerance = error is None or abs(error) <= self.tolerance
            self.status.setText("已捕获 · 在容差内" if in_tolerance else "已捕获 · 超出容差")
            self.status.setProperty("active", True)
            self.meta["error"].setText("自动" if error is None else f"{error:+.3f} m")
        self.status.style().unpolish(self.status)
        self.status.style().polish(self.status)
        self.status.update()
        self.trend.set_data(self.history, self.expected, self.tolerance)
