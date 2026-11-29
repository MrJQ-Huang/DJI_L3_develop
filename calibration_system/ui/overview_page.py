"""Dense, real-status overview for the multi-sensor calibration workbench."""

import time
from pathlib import Path

from PyQt5.QtCore import QRect, QRectF, QSize, QTimer, Qt, pyqtSignal
from PyQt5.QtGui import QColor, QImage, QPainter, QPen
from PyQt5.QtWidgets import (
    QFrame,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSizePolicy,
    QStyle,
    QToolButton,
    QVBoxLayout,
    QWidget,
)

from calibration_system.ui.components import ViewportLayout
from calibration_system.integrated_calibration.core.theme import COLORS
from calibration_system.integrated_calibration.camera.bindings import BOUND_CAMERA_COUNT, UNBOUND_CAMERA_COUNT
from calibration_system.integrated_calibration.camera.frames import FrameSnapshot

UNBOUND_CAMERA_SLOTS = UNBOUND_CAMERA_COUNT


def _repolish(widget):
    """Refresh a Qt property selector after a live state change."""
    widget.style().unpolish(widget)
    widget.style().polish(widget)
    widget.update()


class _DetectionToolbar(QWidget):
    """Keep controls together, wrapping only when their actual hints need it."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumWidth(0)
        self.controls = []

    def arrange(self):
        rows, row, used = [], [], 0
        for control in self.controls:
            if control.isHidden():
                continue
            width = 180 if control.property('toolbarStatus') else control.sizeHint().width()
            if row and used + 6 + width > self.width():
                rows.append(row)
                row, used = [], 0
            row.append((control, width))
            used += width + (6 if len(row) > 1 else 0)
        if row:
            rows.append(row)
        top = 0
        for row in rows:
            height = max(control.sizeHint().height() for control, _ in row)
            left = 0
            for control, width in row:
                if control.property('toolbarStatus'):
                    width = max(0, self.width() - left)
                control.setGeometry(left, top + (height-control.sizeHint().height())//2,
                                    min(width, self.width()), control.sizeHint().height())
                left += width + 6
            top += height + 4
        self.setFixedHeight(max(0, top-4))

    def resizeEvent(self, event):
        self.arrange()
        super().resizeEvent(event)


class _StateMark(QFrame):
    """Compact semantic state marker shared by camera and sensor cards."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("stateMark")
        layout = QHBoxLayout(self)
        layout.setContentsMargins(8, 4, 9, 4)
        layout.setSpacing(6)

        self.dot = QLabel()
        self.dot.setObjectName("stateDot")
        self.dot.setFixedSize(7, 7)
        layout.addWidget(self.dot)

        self.value = QLabel("--")
        self.value.setObjectName("stateText")
        layout.addWidget(self.value)
        self.set_state("--", "neutral")

    def set_state(self, value, state="neutral"):
        self.value.setText(str(value))
        self.setProperty("state", state)
        self.dot.setProperty("state", state)
        _repolish(self)
        _repolish(self.dot)


class _HealthCard(QFrame):
    """One compact, honest health readout for the overview page.

    The overview deliberately keeps health metadata separate from the live
    camera pixels.  A card can therefore be updated from a mocked owner in
    tests, while a missing hardware backend remains visibly ``未检查`` rather
    than being presented as online.
    """

    def __init__(self, key, title, parent=None):
        super().__init__(parent)
        self.setObjectName("overviewHealthCard")
        self.setProperty("healthKey", key)
        self.setProperty("state", "neutral")
        layout = QVBoxLayout(self)
        self._layout = layout
        layout.setContentsMargins(10, 7, 10, 7)
        layout.setSpacing(2)
        heading = QHBoxLayout()
        heading.setContentsMargins(0, 0, 0, 0)
        heading.setSpacing(5)
        self.title = QLabel(title)
        self.title.setObjectName("healthTitle")
        heading.addWidget(self.title)
        heading.addStretch(1)
        self.state = QLabel("未检查")
        self.state.setObjectName("healthState")
        heading.addWidget(self.state)
        layout.addLayout(heading)
        self.metric = QLabel("--")
        self.metric.setObjectName("healthMetric")
        layout.addWidget(self.metric)
        self.detail = QLabel("等待状态采集")
        self.detail.setObjectName("healthDetail")
        # Keep the summary band shallow at 1280×720 and below.  The full
        # diagnostic text remains available through the card tooltip.
        self.detail.setWordWrap(False)
        self.detail.setMaximumHeight(18)
        self.detail.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        layout.addWidget(self.detail)
        self.setMinimumHeight(0)
        self.setMaximumHeight(68)

    def set_health(self, state, metric, detail):
        state = str(state or "未检查")
        metric = str(metric or "--")
        detail = str(detail or "")
        tone = {"在线": "online", "已连接": "online", "可用": "online", "正常": "online",
                "部分在线": "warning", "启动中": "warning", "检查中": "warning",
                "数据中断": "warning", "待连接": "warning", "未检测到": "warning",
                "未检查": "neutral", "未启动": "neutral",
                "未发现": "warning", "异常": "error", "不可用": "error"}.get(
                    state, "neutral")
        changed = (self.state.text(), self.metric.text(), self.detail.text(),
                   self.property("state")) != (state, metric, detail, tone)
        self.state.setText(state)
        self.metric.setText(metric)
        self.detail.setText(detail)
        self.setToolTip(f"{self.title.text()}：{state} · {metric}\n{detail}")
        # Keep QSS semantic selectors simple: online/good, warning, error and
        # neutral are the same vocabulary used by the shell status chips.
        self.setProperty("state", tone)
        self.state.setProperty("state", tone)
        if changed:
            _repolish(self)
            _repolish(self.state)

    def set_compact(self, compact):
        """Use a single glanceable row on short logical-height screens."""
        compact = bool(compact)
        self.detail.setVisible(not compact)
        # The metric and full diagnostic detail remain in the tooltip; keeping
        # only title + state in the short row preserves the camera wall.
        self.metric.setVisible(not compact)
        self._layout.setContentsMargins(4 if compact else 10,
                                        1 if compact else 7,
                                        4 if compact else 10,
                                        1 if compact else 7)
        self._layout.setSpacing(0 if compact else 2)
        self.setMinimumHeight(0)
        self.setMaximumHeight(24 if compact else 68)
        self.setProperty("compact", compact)
        _repolish(self)


class _HealthSummary(QFrame):
    """Responsive five-card device/host health summary."""

    KEYS = ("camera", "lidar", "radar", "ros", "network")

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("overviewHealthPanel")
        self.setMinimumSize(0, 0)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        outer = QVBoxLayout(self)
        self._outer_layout = outer
        outer.setContentsMargins(10, 7, 10, 8)
        outer.setSpacing(6)
        header = QHBoxLayout()
        header.setContentsMargins(0, 0, 0, 0)
        title = QLabel("设备健康")
        title.setObjectName("healthPanelTitle")
        header.addWidget(title)
        subtitle = QLabel("实时链路 · 心跳 · 主机环境")
        subtitle.setObjectName("healthPanelHint")
        self.hint = subtitle
        header.addWidget(subtitle)
        header.addStretch(1)
        self.updated = QLabel("最后更新 --")
        self.updated.setObjectName("healthUpdated")
        header.addWidget(self.updated)
        outer.addLayout(header)
        self.host = QWidget(self)
        self.host.setObjectName("overviewHealthHost")
        self.grid = QGridLayout(self.host)
        self.grid.setContentsMargins(0, 0, 0, 0)
        self.grid.setHorizontalSpacing(6)
        self.grid.setVerticalSpacing(6)
        outer.addWidget(self.host)
        titles = {"camera": "Camera", "lidar": "LiDAR", "radar": "Radar",
                  "ros": "ROS 2", "network": "网卡"}
        self.cards = {}
        for key in self.KEYS:
            card = _HealthCard(key, titles[key], self.host)
            card.setMinimumWidth(0)
            card.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
            self.cards[key] = card
        self._columns = 0
        self._compact = False
        self._expanded = False
        self._relayout(5)
        # The camera wall is the primary overview task.  Health details
        # remain available through the header drawer without shrinking those
        # previews on a short display.
        self.setVisible(False)

    def _relayout(self, columns):
        columns = max(1, min(len(self.cards), int(columns)))
        if columns == self._columns and self.grid.count() == len(self.cards):
            # The first call has a populated layout but still needs geometry
            # assignment; only skip if every item already occupies its target.
            positions = [self.grid.getItemPosition(i)[:2]
                         for i in range(self.grid.count())]
            expected = [(i // columns, i % columns)
                        for i in range(len(self.cards))]
            if positions == expected:
                return
        while self.grid.count():
            item = self.grid.takeAt(0)
            if item.widget() is not None:
                item.widget().setParent(self.host)
        for row in range(self.grid.rowCount()):
            self.grid.setRowStretch(row, 0)
        for column in range(self.grid.columnCount()):
            self.grid.setColumnStretch(column, 0)
        cards = list(self.cards.values())
        for index, card in enumerate(cards):
            self.grid.addWidget(card, index // columns, index % columns)
        for column in range(columns):
            self.grid.setColumnStretch(column, 1)
        self._columns = columns

    def resizeEvent(self, event):
        width = max(0, self.width())
        columns = 5 if width >= 680 else 3 if width >= 480 else 2 if width >= 360 else 1
        window = self.window()
        compact = bool(window and window.height() <= 720)
        if compact != self._compact:
            self._compact = compact
            self._outer_layout.setContentsMargins(6 if compact else 10,
                                                   4 if compact else 7,
                                                   6 if compact else 10,
                                                   5 if compact else 8)
            self._outer_layout.setSpacing(3 if compact else 6)
            self.hint.setVisible(not compact)
            self.updated.setVisible(not compact)
            for card in self.cards.values():
                card.set_compact(compact)
        self._relayout(columns)
        super().resizeEvent(event)

    def set_health(self, key, state, metric, detail):
        card = self.cards.get(key)
        if card is not None:
            card.set_health(state, metric, detail)

    def set_expanded(self, expanded):
        """Open or close the health drawer without changing camera ownership."""
        self._expanded = bool(expanded)
        self.setVisible(self._expanded)

    def is_expanded(self):
        return self._expanded

    def set_updated(self):
        self.updated.setText(time.strftime("最后更新 %H:%M:%S"))


class _CameraPreview(QWidget):
    """Letterboxed thumbnail that never changes the surrounding layout."""

    activated = pyqtSignal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.image = QImage()
        self.message = "未连接"
        self.detections = []
        self.source_size = (1, 1)
        self.show_distances = True
        self.detection_note = ""
        self.setMinimumHeight(20)
        self.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)

    def sizeHint(self):
        return QSize(320, 130)

    def set_image(self, image=None, message="未连接"):
        image = image if image is not None else QImage()
        if image.cacheKey() == self.image.cacheKey() and message == self.message:
            return
        self.image = image
        self.message = message
        self.update()

    def set_detections(self, detections=(), source_size=(1, 1), show_distances=True, note=""):
        self.detections = list(detections)
        self.source_size = source_size
        self.show_distances = show_distances
        self.detection_note = note
        self.setToolTip(note)
        self.update()

    def mouseDoubleClickEvent(self, event):
        if event.button() == Qt.LeftButton:
            self.activated.emit()
        super().mouseDoubleClickEvent(event)

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor(COLORS["canvas"]))
        if self.image.isNull():
            painter.setPen(QColor(COLORS["canvas_text"]))
            painter.drawText(self.rect(), Qt.AlignCenter, self.message)
            return
        size = self.image.size().scaled(self.size(), Qt.KeepAspectRatio)
        target = QRect((self.width() - size.width()) // 2,
                       (self.height() - size.height()) // 2,
                       size.width(), size.height())
        painter.setRenderHint(QPainter.SmoothPixmapTransform)
        painter.drawImage(target, self.image)
        from .detection_overlay import paint_detections
        paint_detections(painter, target, self.detections, self.source_size,
                         self.show_distances, self.detection_note)


class _CameraSlot(QFrame):
    """A preview-first tile: one compact identity/control line above the image."""

    activated = pyqtSignal()
    connection_requested = pyqtSignal(str)

    def __init__(self, index, parent=None):
        super().__init__(parent)
        self.setObjectName("cameraSlot")
        self.setProperty("sensor", "camera")
        self.setProperty("state", "neutral")
        self.setProperty("availability", "unconfigured")
        self.setMinimumSize(0, 0)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self._state_key = None
        self.serial = None
        self._compact = None

        layout = QVBoxLayout(self)
        layout.setContentsMargins(4, 5, 4, 6)
        layout.setSpacing(4)
        header = QHBoxLayout()
        header.setSpacing(3)
        self.index_label = QLabel(f"CAM {index:02d}")
        self.index_label.setObjectName("cameraSlotIndex")
        header.addWidget(self.index_label)
        header.addStretch(1)
        self.state = _StateMark(self)
        header.addWidget(self.state)
        self.connection_button = QPushButton("连接")
        self.connection_button.setObjectName("slotAction")
        self.connection_button.setCursor(Qt.PointingHandCursor)
        self.connection_button.setEnabled(False)
        self.connection_button.setFixedSize(28, 28)
        self.connection_button.setIcon(self.style().standardIcon(QStyle.SP_MediaPlay))
        self.connection_button.clicked.connect(
            lambda: self.connection_requested.emit(self.serial or ""))
        header.addWidget(self.connection_button)
        layout.addLayout(header)

        self.preview = _CameraPreview(self)
        self.preview.activated.connect(self.activated)
        layout.addWidget(self.preview, 1)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        compact = self.width() < 190
        if compact != self._compact:
            self._compact = compact
            self.state.value.setVisible(not compact)
            self.state.layout().setContentsMargins(2 if compact else 8, 4,
                                                   2 if compact else 9, 4)
            self.state.layout().setSpacing(0 if compact else 6)

    def set_state(self, value, detail, state="neutral",
                  availability="unconfigured", identity=""):
        key = (self.serial, value, detail, state, availability, identity)
        if key == self._state_key:
            return
        self._state_key = key
        # Serial/model/IP and diagnostics remain available without taking
        # vertical space away from the live images.
        information = f"{self.index_label.text()} · {self.serial or '未绑定'}\n{identity}\n{detail}"
        self.index_label.setToolTip(information)
        self.state.setToolTip(information)
        self.preview.setToolTip(information + "\n双击画面打开相机工作台")
        self.setToolTip(information)
        self.setProperty("state", state)
        self.setProperty("availability", availability)
        self.state.set_state(value, state)
        _repolish(self)


class _CameraMatrix(QFrame):
    """Fixed-column live-view wall with a separate connection capacity."""

    activated = pyqtSignal()
    connection_requested = pyqtSignal(str)
    expansion_changed = pyqtSignal(bool)

    def __init__(self, parent=None, count=BOUND_CAMERA_COUNT, title="十路相机", columns=5,
                 *, reverse=False, collapsible=False):
        super().__init__(parent)
        self.setObjectName("cameraMatrixPanel")
        self.capacity = count
        self._preferred_columns = max(1, min(count, int(columns)))
        self._reverse = reverse
        self.setMinimumSize(0, 0)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        layout = QVBoxLayout(self)
        self._layout = layout
        layout.setContentsMargins(8, 6, 8, 8)
        layout.setSpacing(6)

        self.header = QWidget(self)
        self.header.setMinimumSize(0, 0)
        header = QHBoxLayout(self.header)
        header.setContentsMargins(0, 0, 0, 0)
        header.setSpacing(10)
        self.expansion_toggle = None
        if collapsible:
            self.expansion_toggle = QToolButton(self.header)
            self.expansion_toggle.setText(title)
            self.expansion_toggle.setCheckable(True)
            self.expansion_toggle.setToolButtonStyle(Qt.ToolButtonTextBesideIcon)
            self.expansion_toggle.setObjectName("unboundPreviewToggle")
            header.addWidget(self.expansion_toggle)
        else:
            title_label = QLabel(title)
            title_label.setObjectName("panelTitle")
            header.addWidget(title_label)
        self.summary = QLabel(f"0 / {count} 已连接")
        self.summary.setObjectName("matrixSummary")
        self.summary.setMinimumWidth(0)
        self.summary.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        header.addWidget(self.summary, 1)
        self.open_button = QPushButton("相机工作台")
        self.open_button.setObjectName("matrixAction")
        self.open_button.setToolTip("打开相机工作台：设备枚举、连接与图像预览")
        self.open_button.clicked.connect(self.activated)
        header.addWidget(self.open_button)
        self.header.sensors_button = QPushButton("一键启用")
        self.header.sensors_button.setObjectName("matrixAction")
        self.header.sensors_button.setToolTip("启用十路相机、所选激光雷达和 ARS548")
        header.addWidget(self.header.sensors_button)
        self.health_toggle = QPushButton("设备健康")
        self.health_toggle.setObjectName("healthToggle")
        self.health_toggle.setCheckable(True)
        self.health_toggle.setToolTip("展开设备健康抽屉：实时链路、心跳和主机环境")
        self.health_toggle.clicked.connect(self._toggle_health_summary)
        header.addWidget(self.health_toggle)
        layout.addWidget(self.header)

        # A single compact health band replaces the former repeated sensor
        # cards while keeping live camera tiles as the visual focus.
        self.health_summary = _HealthSummary(self)
        # Public alias used by OverviewPage and offline GUI tests.
        self.health_summary.setObjectName("overviewHealthPanel")
        layout.addWidget(self.health_summary)

        self.matrix_host = QWidget(self)
        self.matrix_host.setObjectName("cameraMatrixHost")
        self.matrix_host.setMinimumSize(0, 0)
        self.grid = QGridLayout(self.matrix_host)
        self.grid.setContentsMargins(0, 0, 0, 0)
        self.grid.setHorizontalSpacing(6)
        self.grid.setVerticalSpacing(6)
        layout.addWidget(self.matrix_host, 1)
        self.slots = []
        self._columns = 0
        for index in range(count):
            slot = _CameraSlot(index + 1, self.matrix_host)
            slot.activated.connect(self.activated)
            slot.connection_requested.connect(self.connection_requested)
            self.slots.append(slot)
        self._relayout_slots(self._preferred_columns)
        if self.expansion_toggle is not None:
            self.expansion_toggle.toggled.connect(self.set_expanded)
            self.set_expanded(False)

    def set_expanded(self, expanded):
        """Resize the preview drawer without reconnecting or remapping devices."""
        if self.expansion_toggle is None:
            return
        expanded = bool(expanded)
        previous = self.expansion_toggle.blockSignals(True)
        self.expansion_toggle.setChecked(expanded)
        self.expansion_toggle.blockSignals(previous)
        self.expansion_toggle.setArrowType(Qt.DownArrow if expanded else Qt.RightArrow)
        self.expansion_toggle.setToolTip(
            "收起未绑定相机预览" if expanded else "展开未绑定相机预览")
        self.matrix_host.setVisible(expanded)
        self.setSizePolicy(QSizePolicy.Expanding,
                           QSizePolicy.Expanding if expanded else QSizePolicy.Fixed)
        self.updateGeometry()
        self.expansion_changed.emit(expanded)

    def _toggle_health_summary(self, checked):
        self.health_summary.set_expanded(checked)
        self.health_toggle.setText("设备健康 ▾" if checked else "设备健康")

    def resizeEvent(self, event):
        compact = bool(self.window() and self.window().height() <= 720)
        self._layout.setContentsMargins(4 if compact else 8,
                                        3 if compact else 6,
                                        4 if compact else 8,
                                        3 if compact else 8)
        self._layout.setSpacing(3 if compact else 6)
        self.grid.setVerticalSpacing(3 if compact else 6)
        self.grid.setHorizontalSpacing(4 if compact else 6)
        # Keep ten bound cameras in two rows and unbound cameras in one row.
        # Compact spacing and tile controls adapt without moving camera IDs.
        super().resizeEvent(event)

    def _relayout_slots(self, columns):
        columns = max(1, min(self.capacity, int(columns)))
        positions = [self.capacity - 1 - i if self._reverse else i
                     for i in range(len(self.slots))]
        expected = [(position // columns, position % columns)
                    for position in positions]
        if columns == self._columns and self.grid.count() == len(self.slots):
            current = [self.grid.getItemPosition(i)[:2]
                       for i in range(self.grid.count())]
            if current == expected:
                return
        while self.grid.count():
            self.grid.takeAt(0)
        for row in range(self.grid.rowCount()):
            self.grid.setRowStretch(row, 0)
        for column in range(self.grid.columnCount()):
            self.grid.setColumnStretch(column, 0)
        for slot, (row, column) in zip(self.slots, expected):
            self.grid.addWidget(slot, row, column)
        rows = (len(self.slots) + columns - 1) // columns
        for row in range(rows):
            self.grid.setRowStretch(row, 1)
        for column in range(columns):
            self.grid.setColumnStretch(column, 1)
        self._columns = columns

    def set_state(self, value, detail, state="neutral"):
        self.summary.setToolTip(f"{value}\n{detail}")
        self.setProperty("state", state)

    def set_summary(self, connected_count, unassigned=()):
        count = max(0, min(self.capacity, int(connected_count)))
        extra = f" · {len(unassigned)} 未绑定" if unassigned else ""
        self.summary.setText(f"{count} / {self.capacity} 已连接{extra}")
        self.open_button.setToolTip(
            "打开相机工作台：设备枚举、连接与图像预览" +
            ("\n发现未绑定序列号：" + "、".join(unassigned) +
             "\n可在相机工作台选择连接；如为替换设备，请更新相机序列号映射。"
             if unassigned else ""))


class OverviewPage(QWidget):
    """Real-status overview with ten bound and five unbound positions."""

    page_requested = pyqtSignal(int)
    camera_connection_requested = pyqtSignal(str)
    camera_refresh_requested = pyqtSignal()
    sensors_toggle_requested = pyqtSignal()

    def __init__(self, parent=None, camera_positions=None):
        super().__init__(parent)
        self._device_owner = parent
        self._slot_serials = [None] * BOUND_CAMERA_COUNT
        for serial, position in (camera_positions or {}).items():
            if 1 <= position <= BOUND_CAMERA_COUNT:
                self._slot_serials[position - 1] = serial
        self._frames = {}
        self._raw_frames = {}
        self._painted_keys = {}
        self._unbound_serials = [None] * UNBOUND_CAMERA_SLOTS
        self._sensor_states = {}
        self.setObjectName("overviewPage")
        self.setMinimumSize(0, 0)
        self._camera_sensor_state = ("待连接", "等待设备状态", "neutral")
        layout = ViewportLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(8)
        self.camera_matrix = _CameraMatrix(self)
        self.camera_matrix.activated.connect(lambda: self.page_requested.emit(1))
        self.camera_matrix.connection_requested.connect(self.camera_connection_requested)
        self.header = self.camera_matrix.header
        self.header.sensors_button.clicked.connect(self.sensors_toggle_requested)
        from calibration_system.ui.perception_controls import default_runtime_dir
        self._perception_bridge = None
        self._perception_stopping = []
        self._perception_runtime = default_runtime_dir()
        self._perception_max_age = 1.0
        self._perception_interval = .15
        self._perception_frames = {}
        self._settings_revision = 0
        self._perception_restart_pending = False
        self._perception_shutdown_error = None
        from calibration_system.ui.bev_controls import (BevView, default_bev_runtime_dir,
                                                        default_bevfusion_runtime_dir, read_bev_mode)
        self._bev_runtime = default_bev_runtime_dir()
        self._bevfusion_runtime = default_bevfusion_runtime_dir()
        self._bev_mode_dirty = False
        self._bev_saved_mode = read_bev_mode(self._bev_runtime)
        self._bevfusion_saved_mode = read_bev_mode(self._bevfusion_runtime)
        self._bevfusion_mode_dirty = False
        self._previous_perception_scheme = 'yolo'
        self.perception_toolbar = _DetectionToolbar(self)
        self.perception_scheme = QComboBox()
        self.perception_scheme.setObjectName('perceptionScheme')
        self.perception_scheme.addItem('YOLO二维检测+测距', 'yolo')
        self.perception_scheme.addItem('BEV三维检测', 'bev')
        self.perception_scheme.addItem('BEVFusion部署', 'bevfusion')
        self.perception_scheme.setToolTip('选择检测方案；相机连接与标定由原系统管理')
        self.perception_scheme.setMaximumWidth(210)
        self.scheme_support = QLabel('')
        self.scheme_support.setObjectName('matrixSummary')
        self.scheme_support.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.scheme_support.hide()
        self.bev_mode = QComboBox(self)
        self.bev_mode.setObjectName('bevMode')
        self.bev_mode.setAccessibleName('BEV 推理模式')
        self.bev_mode.addItem('L（纯激光）', 'L')
        self.bev_mode.addItem('CL（相机+激光）', 'CL')
        self.bev_mode.setCurrentIndex(self.bev_mode.findData(self._bev_saved_mode))
        self.bev_mode.setToolTip('切换 BEV 模式；CL 耗时较高，超过 1 秒的结果不叠加。保留当前实时 / 回放来源。')
        self.bev_mode.hide()
        self.bev_confidence_controls = QWidget(self)
        confidence_row = QHBoxLayout(self.bev_confidence_controls)
        confidence_row.setContentsMargins(0, 0, 0, 0)
        confidence_row.setSpacing(4)
        confidence_row.addWidget(QLabel('显示置信度 ≥'))
        self.bev_display_confidence = QDoubleSpinBox(self.bev_confidence_controls)
        self.bev_display_confidence.setObjectName('bevDisplayConfidence')
        self.bev_display_confidence.setAccessibleName('BEV 显示置信度')
        self.bev_display_confidence.setRange(.10, .95)
        self.bev_display_confidence.setDecimals(2)
        self.bev_display_confidence.setSingleStep(.05)
        self.bev_display_confidence.setValue(.30)
        self.bev_display_confidence.setKeyboardTracking(False)
        self.bev_display_confidence.setFixedWidth(84)
        self.bev_display_confidence.setToolTip(
            '仅筛选界面候选；后端 0.10 阈值与原始记录不变。低分候选不代表已确认目标或精度通过。')
        confidence_row.addWidget(self.bev_display_confidence)
        self.bev_confidence_controls.hide()
        self.perception_toggle = QPushButton('目标检测')
        self.perception_toggle.setCheckable(True)
        self.perception_toggle.setToolTip('启用独立推理后端；相机仍由当前系统采集')
        self.perception_toggle.toggled.connect(self._toggle_perception)
        self.distance_toggle = QCheckBox('显示距离'); self.distance_toggle.setChecked(True)
        self.distance_toggle.toggled.connect(self._update_camera_images)
        self.perception_status = QLabel('检测未启动')
        self.perception_status.setObjectName('matrixSummary')
        self.perception_status.setMinimumWidth(0)
        self.perception_status.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.perception_details_button = QPushButton('目标详情')
        self.perception_details_button.setToolTip('查看当前有效结果的原帧与关联点快照')
        self.perception_details_button.clicked.connect(self._show_perception_details)
        settings = QPushButton('识别调试'); settings.clicked.connect(self._perception_settings)
        self.perception_settings_button = settings
        self.bev_view = BevView(self)
        self.bev_view.use_shared_toolbar()
        self.bev_view.expansion_toggle.setParent(self.perception_toolbar)
        self.bev_view.expansion_toggle.hide()
        self.perception_status.setProperty('toolbarStatus', True)
        self.perception_toolbar.controls = [
            self.perception_scheme, self.perception_toggle, self.distance_toggle,
            self.bev_mode, self.bev_confidence_controls, self.bev_view.expansion_toggle,
            self.perception_details_button, self.perception_settings_button, self.perception_status]
        for control in self.perception_toolbar.controls:
            control.setParent(self.perception_toolbar)
            control.setVisible(control not in (self.bev_mode, self.bev_confidence_controls, self.bev_view.expansion_toggle))
        self.camera_matrix.layout().insertWidget(1, self.perception_toolbar)
        self.bev_view.hide()
        self.camera_matrix.layout().insertWidget(2, self.bev_view)
        self.perception_toolbar.arrange()
        self.perception_scheme.currentIndexChanged.connect(self._switch_perception_scheme)
        self.bev_display_confidence.valueChanged.connect(self._change_bev_display_confidence)
        self.bev_mode.currentIndexChanged.connect(self._change_bev_mode)
        layout.addWidget(self.camera_matrix, 2)
        self.unbound_matrix = _CameraMatrix(
            self, UNBOUND_CAMERA_SLOTS, "未绑定的相机预览", collapsible=True)
        self.unbound_matrix.setObjectName("unboundCameraMatrixPanel")
        self.unbound_matrix.activated.connect(lambda: self.page_requested.emit(1))
        self.unbound_matrix.connection_requested.connect(self.camera_connection_requested)
        self.unbound_matrix.header.sensors_button.hide()
        self.unbound_matrix.health_toggle.hide()
        self.unbound_matrix.open_button.setText("刷新设备")
        self.unbound_matrix.open_button.clicked.disconnect()
        self.unbound_matrix.open_button.clicked.connect(self.camera_refresh_requested)
        for index, slot in enumerate(self.unbound_matrix.slots):
            slot.index_label.setText(f"NEW {index + 1:02d}")
            slot.identity_label = QLabel("预留位置")
            slot.identity_label.setObjectName("matrixSummary")
            slot.identity_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
            slot.layout().addWidget(slot.identity_label)
        layout.addWidget(self.unbound_matrix, 0)
        self.unbound_matrix.expansion_changed.connect(
            lambda expanded: layout.setStretchFactor(self.unbound_matrix, 1 if expanded else 0))

        QTimer.singleShot(0, self._refresh_camera_slots)
        self._camera_refresh_timer = QTimer(self)
        self._camera_refresh_timer.setInterval(200)
        self._camera_refresh_timer.timeout.connect(self._refresh_visible_slots)
        self._camera_refresh_timer.start()
        self._image_timer = QTimer(self)
        self._image_timer.setInterval(100)
        self._image_timer.timeout.connect(self._update_camera_images)
        self._image_timer.start()
        self._health_refresh_timer = QTimer(self)
        self._health_refresh_timer.setInterval(500)
        self._health_refresh_timer.timeout.connect(self._refresh_health_summary)
        self._health_refresh_timer.start()
        QTimer.singleShot(0, self._refresh_health_summary)

    def require_settings_revision(self, revision):
        self._settings_revision = max(self._settings_revision, revision)
        if self._perception_bridge:
            self._perception_bridge.require_settings_revision(revision)
        self._perception_frames.clear()
        self._painted_keys.clear()
        for slot in self.camera_matrix.slots:
            slot.preview.set_detections()
        owner = self._owner_window()
        for name in ('video_label', 'secondary_video_label'):
            label = getattr(owner, name, None)
            if hasattr(label, 'set_detections'):
                label.set_detections()
                label.presentation_key = None

    def _toggle_perception(self, checked):
        if not checked:
            self.shutdown_perception()
            return
        self._perception_frames.clear()
        if self._perception_stopping:
            self._perception_restart_pending = True
            return
        if self._uses_bev_view():
            from calibration_system.ui.bev_controls import BevBridge, read_bev_mode
            fusion = self.perception_scheme.currentData() == 'bevfusion'
            if fusion:
                modes = self._refresh_bevfusion_modes()
                if not self._bevfusion_mode_dirty:
                    self._sync_bev_mode(read_bev_mode(self._bevfusion_runtime))
                mode = self.bev_mode.currentData()
                if mode not in modes:
                    previous = self.perception_toggle.blockSignals(True)
                    self.perception_toggle.setChecked(False)
                    self.perception_toggle.blockSignals(previous)
                    self.perception_status.setText('BEVFusion CL 尚未通过验证，保持所选模式并等待资格开放')
                    return
                manager = Path(__file__).resolve().parents[2] / 'scripts/bevfusion/manage.sh'
                self._perception_bridge = BevBridge(self, self._bevfusion_runtime, manage_script=manager,
                                                    supported_modes=modes, display_classes=('Pedestrian', 'Car'),
                                                    heartbeat_modes=True)
                try:
                    self._perception_bridge.set_mode(mode)
                except ValueError as exc:
                    self._perception_bridge.deleteLater()
                    self._perception_bridge = None
                    previous = self.perception_toggle.blockSignals(True)
                    self.perception_toggle.setChecked(False)
                    self.perception_toggle.blockSignals(previous)
                    self.perception_status.setText(str(exc))
                    return
            else:
                if not self._bev_mode_dirty:
                    self._sync_bev_mode(read_bev_mode(self._bev_runtime))
                self._perception_bridge = BevBridge(self, self._bev_runtime)
            self._perception_bridge.result_ready.connect(self._on_bev_result_ready, Qt.QueuedConnection)
            self._perception_bridge.set_display_confidence(self.bev_display_confidence.value())
            if not fusion and self._bev_mode_dirty:
                self._perception_bridge.set_mode(self.bev_mode.currentData())
                self._bev_mode_dirty = False
            self.bev_view.set_result(None, ('BEVFusion' if fusion else 'BEV') + ' 启动中；等待服务状态')
        else:
            from calibration_system.ui.perception_controls import PerceptionBridge
            self._perception_bridge = PerceptionBridge(self, self._perception_runtime,
                                                       self._perception_max_age, self._perception_interval)
        bridge = self._perception_bridge
        bridge.finished.connect(lambda: self._perception_finished(bridge))
        self._perception_bridge.require_settings_revision(self._settings_revision)
        self._perception_bridge.start()
        self.perception_status.setText('等待推理后端与相机画面')

    def _switch_perception_scheme(self):
        from calibration_system.ui.bev_controls import read_bev_mode
        if self._previous_perception_scheme == 'bev':
            self._bev_saved_mode = self.bev_mode.currentData()
        elif self._previous_perception_scheme == 'bevfusion':
            self._bevfusion_saved_mode = self.bev_mode.currentData()
        self._previous_perception_scheme = self.perception_scheme.currentData()
        enabled = self.perception_toggle.isChecked() or self._perception_restart_pending
        self.shutdown_perception()
        bev = self._uses_bev_view()
        fusion = self.perception_scheme.currentData() == 'bevfusion'
        support = ('L（纯激光）· 雷达按独立配置 · 前向投影 CAM01；展示行人/车；'
                   'CL 未适配（官方 6 相机，本机 10 相机）' if fusion else
                   '仅前视 CAM 01；其余相机不支持 BEV，显示原始预览' if bev else '')
        self.scheme_support.setText(support)
        self.scheme_support.setToolTip(support)
        self.bev_view.setVisible(bev)
        self.bev_confidence_controls.setVisible(bev)
        self.bev_mode.setVisible(bev)
        cl_index = self.bev_mode.findData('CL')
        self.bev_mode.model().item(cl_index).setEnabled(not fusion)
        self.bev_mode.setItemText(cl_index, 'CL（尚未适配）' if fusion else 'CL（相机+激光）')
        self.bev_mode.setItemData(cl_index, '官方 6 相机与本机 10 相机尚未适配；BEVFusion 当前仅支持 L' if fusion else None,
                                 Qt.ToolTipRole)
        self.bev_mode.setToolTip(support if fusion else
            '切换 BEV 模式；CL 耗时较高，超过 1 秒的结果不叠加。保留当前实时 / 回放来源。')
        if fusion:
            self._refresh_bevfusion_modes()
            self._sync_bev_mode(self._bevfusion_saved_mode if self._bevfusion_mode_dirty else
                                read_bev_mode(self._bevfusion_runtime))
        elif bev:
            self._sync_bev_mode(self._bev_saved_mode if self._bev_mode_dirty else read_bev_mode(self._bev_runtime))
        self.bev_view.expansion_toggle.setVisible(bev)
        self.distance_toggle.setVisible(not bev)
        self.perception_details_button.setVisible(not bev)
        self.perception_settings_button.setVisible(not bev)
        self.perception_toolbar.arrange()
        self.perception_details_button.setEnabled(not bev)
        self.perception_settings_button.setEnabled(not bev)
        self._perception_restart_pending = enabled and not self._perception_shutdown_error
        if self._perception_restart_pending and not self._perception_stopping:
            self._perception_restart_pending = False
            self.perception_toggle.setChecked(True)
        elif self._perception_restart_pending:
            self.perception_status.setText('正在停止旧方案，随后启动所选方案')
        self._update_camera_images()

    def _change_bev_display_confidence(self, confidence):
        if self._uses_bev_view() and self._perception_bridge:
            self._perception_bridge.set_display_confidence(confidence)
        self._update_camera_images()

    def _uses_bev_view(self):
        return self.perception_scheme.currentData() in ('bev', 'bevfusion')

    def _refresh_bevfusion_modes(self):
        from calibration_system.ui.bev_controls import read_bevfusion_supported_modes
        bridge = self._perception_bridge
        modes = (bridge.available_modes() if bridge is not None and hasattr(bridge, 'available_modes') else
                 read_bevfusion_supported_modes(self._bevfusion_runtime))
        allowed = 'CL' in modes
        index = self.bev_mode.findData('CL')
        self.bev_mode.model().item(index).setEnabled(allowed)
        self.bev_mode.setItemText(index, 'CL（前向试用）' if allowed else 'CL（尚未适配）')
        detail = ('CL 前向试用：仅真实 CAM01（N=1）＋AT128，其余相机不参与融合；'
                  '技术接入已验证，置信度提升未达标，三维精度尚未验收' if allowed else
                  '官方 6 相机、本机 10 相机；前向 CL 试用尚未通过验证，当前仅支持 L')
        support = 'L（纯激光）· 雷达按独立配置 · 前向投影 CAM01；展示行人/车；' + detail
        self.bev_mode.setItemData(index, detail, Qt.ToolTipRole)
        self.bev_mode.setToolTip(support)
        self.scheme_support.setText(support)
        self.scheme_support.setToolTip(support)
        return modes

    def _sync_bev_mode(self, mode):
        if mode in ('L', 'CL'):
            previous = self.bev_mode.blockSignals(True)
            self.bev_mode.setCurrentIndex(self.bev_mode.findData(mode))
            self.bev_mode.blockSignals(previous)
            if self.perception_scheme.currentData() == 'bev':
                self._bev_saved_mode = mode
            elif self.perception_scheme.currentData() == 'bevfusion':
                self._bevfusion_saved_mode = mode

    def _change_bev_mode(self):
        fusion = self.perception_scheme.currentData() == 'bevfusion'
        if fusion:
            mode = self.bev_mode.currentData()
            if mode not in self._refresh_bevfusion_modes():
                self._sync_bev_mode(self._bevfusion_saved_mode)
                self.perception_status.setText('BEVFusion 仅支持 L；CL 尚未适配或验证（官方 6 相机，本机 10 相机）')
                self.perception_status.setToolTip(self.bev_mode.toolTip())
                return
            self._bevfusion_saved_mode = mode
            self._bevfusion_mode_dirty = True
        else:
            self._bev_saved_mode = self.bev_mode.currentData()
            self._bev_mode_dirty = True
        if self._uses_bev_view() and self._perception_bridge:
            try:
                self._perception_bridge.set_mode(self.bev_mode.currentData())
            except ValueError as exc:
                self.perception_status.setText(str(exc))
                return
            if not fusion:
                self._bev_mode_dirty = False
            self._perception_frames.clear()
            self._painted_keys.clear()
            for slot in self.camera_matrix.slots:
                slot.preview.set_detections()
            self._update_camera_images()
        self.perception_toolbar.arrange()

    def shutdown_perception(self):
        self._perception_restart_pending = False
        self._perception_shutdown_error = None
        bridge = self._perception_bridge
        previous = self.perception_toggle.blockSignals(True)
        self.perception_toggle.setChecked(False)
        self.perception_toggle.blockSignals(previous)
        self.perception_status.setText('检测未启动')
        self.perception_status.setToolTip('检测未启动')
        self._perception_frames.clear()
        self._painted_keys.clear()
        for slot in self.camera_matrix.slots:
            slot.preview.set_detections()
        self.bev_view.set_result(None, 'BEV 检测未启动 · 仅前视 CAM 01')
        if bridge:
            self._perception_stopping.append(bridge)
            self.perception_toggle.setEnabled(False)
            bridge.stop()
            self._perception_bridge = None
            if not bridge.isRunning():
                self._perception_finished(bridge)

    def _perception_finished(self, bridge):
        # Connect before start, so an initialization/I/O failure is also reaped.
        # A finished signal already queued when shutdown runs must be harmless.
        if bridge is not self._perception_bridge and bridge not in self._perception_stopping:
            return
        if bridge is self._perception_bridge:
            self._perception_bridge = None
            previous = self.perception_toggle.blockSignals(True)
            self.perception_toggle.setChecked(False)
            self.perception_toggle.blockSignals(previous)
            self._perception_frames.clear()
            self._painted_keys.clear()
            for slot in self.camera_matrix.slots:
                slot.preview.set_detections()
            self.bev_view.set_result(None, bridge.status_text())
            self._show_detection_status(bridge.status_text())
        if bridge in self._perception_stopping:
            self._perception_stopping.remove(bridge)
        if getattr(bridge, 'shutdown_error', None):
            self._perception_restart_pending = False
            self._perception_shutdown_error = bridge.shutdown_error
            previous = self.perception_toggle.blockSignals(True)
            self.perception_toggle.setChecked(False)
            self.perception_toggle.blockSignals(previous)
            self.bev_view.set_result(None, bridge.shutdown_error)
            self._show_detection_status(bridge.shutdown_error)
        self.perception_toggle.setEnabled(not self._perception_stopping)
        bridge.deleteLater()
        if not self._perception_stopping and self._perception_restart_pending:
            self._perception_restart_pending = False
            if self.perception_toggle.isChecked():
                self._toggle_perception(True)
            else:
                self.perception_toggle.setChecked(True)

    def _show_perception_details(self):
        from calibration_system.ui.perception_details import show_details
        # Re-check identity and age at the moment of opening, including the
        # interval since the previous preview timer tick. Snapshot the mapping;
        # each pair retains its own immutable original frame and filtered result.
        self._update_camera_images()
        show_details(self, dict(self._perception_frames))

    def _perception_settings(self):
        owner = self._owner_window()
        if hasattr(owner, 'open_detection_debug'):
            owner.open_detection_debug()
            return
        self.transport_settings()

    def transport_settings(self):
        from calibration_system.ui.perception_controls import settings_dialog
        updated = settings_dialog(self, self._perception_runtime, self._perception_max_age,
                                  self._perception_interval)
        if updated:
            old_runtime = self._perception_runtime
            self.perception_toggle.setChecked(False)
            self._perception_runtime, self._perception_max_age, self._perception_interval = updated
            if self._perception_runtime != old_runtime:
                # Revision counters belong to a runtime, never another worker.
                self._settings_revision = 0
                panel = getattr(self._owner_window(), 'detection_debug', None)
                if panel:
                    panel.revision = panel.requested_revision = 0
                    panel.initialized = False
                    panel.load_values()

    def _owner_window(self):
        """Return the existing main window that owns real device state."""
        return self._device_owner if self._device_owner is not None else self.window()

    def set_camera_positions(self, positions):
        for serial, position in positions.items():
            self._slot_serials[position - 1] = serial
            if serial in self._unbound_serials:
                self._unbound_serials[self._unbound_serials.index(serial)] = None

    def set_camera_frame(self, serial, frame, received_monotonic=None):
        """Compatibility ingress for GUI-owned producers; no rendering here."""
        if not serial or frame is None or serial not in self._connected_serials() or not self._assign_slot(serial):
            return
        now = time.monotonic() if received_monotonic is None else received_monotonic
        self._raw_frames[serial] = (frame.copy(), now, time.time_ns())

    @staticmethod
    def _thumbnail(frame):
        height, width = frame.shape[:2]
        image = QImage(frame.data, width, height, frame.strides[0], QImage.Format_RGB888)
        # Channel swapping commutes with scaling. Do it on the thumbnail,
        # avoiding a full-resolution RGB allocation for each of ten streams.
        return image.scaled(640, 400, Qt.KeepAspectRatio, Qt.SmoothTransformation).rgbSwapped()

    def _show_detection_status(self, detail):
        """One readable status; unabridged backend diagnostics stay in tooltips."""
        from calibration_system.ui.bev_controls import concise_bev_status
        if self._uses_bev_view():
            result = self.bev_view.result
            mode = self._perception_bridge.current_mode() if self._perception_bridge else None
            text = concise_bev_status(detail, result, mode)
            if self.perception_scheme.currentData() == 'bevfusion':
                text = 'BEVFusion · ' + text
        else:
            results = [value[0] for value in self._perception_frames.values()]
            detections = [box for result in results for box in result['detections']]
            if detections:
                measured = sum(box.get('distance_m') is not None for box in detections)
                text = f'检测 {len(detections)} · 有效距离 {measured}/{len(detections)}'
                if not measured:
                    reasons = [str(box.get('distance_quality', {}).get('reason', '')) for box in detections]
                    if any(result.get('distance_block_reason') for result in results):
                        text += ' · 相机几何待确认'
                    elif any('calibration' in reason for reason in reasons):
                        text += ' · 测距标定待确认'
                    elif any('cloud' in reason or 'lidar' in reason for reason in reasons):
                        text += ' · 等待有效点云'
                    else:
                        text += ' · 暂无有效测距'
            elif results:
                text = '检测中 · 暂无目标'
            elif '异常' in detail or '失败' in detail or '错误' in detail:
                text = '检测异常 · 查看详情'
            elif '未运行' in detail or '不可用' in detail:
                text = '检测服务未就绪'
            else:
                text = '等待检测结果'
        self.perception_status.setText(text)
        evidence = [str(detail)]
        if self._uses_bev_view():
            evidence.append(self.bev_view.summary.toolTip())
        else:
            for result in self._perception_frames.values():
                evidence.append(str(result[0].get('distance_block_reason') or ''))
                evidence.extend(str(box.get('distance_quality', {})) for box in result[0]['detections'])
        self.perception_status.setToolTip('\n'.join(part for part in evidence if part))

    def _on_bev_result_ready(self):
        """Deliver the detection source without converting nine unrelated views."""
        previous = getattr(self, '_detections_only_refresh', False)
        self._detections_only_refresh = True
        try:
            self._update_camera_images()
        finally:
            self._detections_only_refresh = previous

    def _update_camera_images(self):
        connected = self._connected_serials()
        snapshots = {}
        camera_workers = self._camera_workers()
        for serial, worker in camera_workers.items():
            if not worker.active or not hasattr(worker, "latest_frame"):
                continue
            snapshot = worker.latest_frame()
            if (isinstance(snapshot, FrameSnapshot) and snapshot.serial == serial and
                    snapshot.generation == worker.generation and self._assign_slot(serial)):
                self._raw_frames[serial] = (
                    snapshot.image, snapshot.received_monotonic, snapshot.key)
                if serial in self._slot_serials:
                    snapshots[f'cam{self._slot_serials.index(serial)+1}'] = snapshot
        for serial in list(self._raw_frames):
            if serial not in connected:
                self._raw_frames.pop(serial, None)
                self._frames.pop(serial, None)
                self._painted_keys.pop(serial, None)
        bridge = self._perception_bridge
        self._perception_frames = {}
        if bridge:
            if hasattr(bridge, 'set_camera_source'):
                bridge.set_camera_source(camera_workers.get(self._slot_serials[0]))
            bridge.offer(snapshots)
            for camera, snapshot in snapshots.items():
                value = bridge.latest(camera, snapshot)
                if value:
                    self._perception_frames[snapshot.serial] = value
        bev = self._uses_bev_view()
        if bev:
            if self.perception_scheme.currentData() == 'bevfusion':
                self._refresh_bevfusion_modes()
            if bridge:
                self._sync_bev_mode(bridge.current_mode())
            value = self._perception_frames.get(self._slot_serials[0])
            scene = bridge.scene_result() if bridge else None
            self.bev_view.set_result(scene if scene is not None else value[0] if value else None,
                                     bridge.status_text() if bridge else self.perception_status.text(),
                                     bridge.current_mode() if bridge else None,
                                     self.bev_display_confidence.value())
            self.perception_toolbar.arrange()
        if bridge:
            self._show_detection_status(bridge.status_text())
        if not self.isVisible():
            return
        now = time.monotonic()
        slots = dict(zip(self._slot_serials + self._unbound_serials,
                         self.camera_matrix.slots + self.unbound_matrix.slots))
        for serial, (frame, received, key) in self._raw_frames.items():
            if getattr(self, '_detections_only_refresh', False) and serial != self._slot_serials[0]:
                continue
            value = self._perception_frames.get(serial)
            # Distance visibility changes annotations, not the retained image.
            presentation_key = ('perception', value[0]['request_id']) if value else key
            if now - received >= 2.0:
                continue
            slot = slots.get(serial)
            if slot is None or not slot.preview.isVisibleTo(self):
                # A collapsed unbound drawer still receives its latest raw
                # frame; defer conversion until the user actually opens it.
                continue
            if value:
                result, frame = value
                age = max(0, now-result['received_monotonic'])
                note = f"检测 {result.get('display_fps', 0):.1f}FPS · {age*1000:.0f}ms"
                if bev:
                    from calibration_system.ui.bev_controls import bev_mode, geometry_qa_text
                    mode = bev_mode(result)
                    name = 'BEVFusion' if self.perception_scheme.currentData() == 'bevfusion' else 'BEV'
                    note = (f"{name}{' ' + mode if mode else ''} · {age*1000:.0f}ms")
                    note = geometry_qa_text(note, result)
                block_reason = result.get('distance_block_reason')
                if block_reason:
                    note += ' · 测距待确认'
                elif any(d.get('distance_quality', {}).get('reason') in
                         ('calibration_invalid', 'calibration_session_changed')
                         for d in result['detections']):
                    note += ' · 测距参数待确认'
                slot.preview.set_detections(result['detections'], (result['width'], result['height']),
                    self.distance_toggle.isChecked(), note)
            else:
                if bev:
                    note = (('回放场景 · 原始预览（无实时叠加）' if scene is not None else
                             'BEV：等待匹配原帧的结果' if bridge else 'BEV 未启用 · 原始预览')
                            if serial == self._slot_serials[0] else '不支持 BEV · 原始预览')
                    if bridge and serial == self._slot_serials[0]:
                        note = bridge.annotate_geometry(note)
                    slot.preview.set_detections(note=note)
                elif presentation_key != self._painted_keys.get(serial):
                    slot.preview.set_detections()
            # Keep the displayed source-frame age honest without converting the
            # same retained image on every UI tick.
            if presentation_key == self._painted_keys.get(serial):
                continue
            image = self._thumbnail(frame)
            height, width = frame.shape[:2]
            self._frames[serial] = (image, received, width, height)
            self._painted_keys[serial] = presentation_key
            slot.preview.set_image(image)

    def _refresh_visible_slots(self):
        if self.isVisible():
            self._refresh_camera_slots()

    def showEvent(self, event):
        super().showEvent(event)
        for slot in self.camera_matrix.slots + self.unbound_matrix.slots:
            slot._presentation_key = None
        self._update_camera_images()
        self._refresh_camera_slots()

    def clear_camera_frame(self, serial):
        self._perception_frames.pop(serial, None)
        self._frames.pop(serial, None)
        self._raw_frames.pop(serial, None)
        self._painted_keys.pop(serial, None)
        if self.isVisible():
            self._refresh_camera_slots()

    def _assign_slot(self, serial):
        if serial in self._slot_serials:
            return True
        if serial in self._unbound_serials:
            return True
        if None not in self._unbound_serials:
            return False
        self._unbound_serials[self._unbound_serials.index(None)] = serial
        return True

    @staticmethod
    def _entry_identity(entry):
        if not isinstance(entry, dict):
            return "设备信息不可用"
        parts = []
        for key in ("model", "serial", "ip"):
            value = str(entry.get(key) or "").strip()
            if value and value not in parts:
                parts.append(value)
        return " · ".join(parts) or "设备信息不可用"

    @staticmethod
    def _selected_serial(selection):
        if isinstance(selection, dict):
            serial = str(selection.get("serial") or "").strip()
            return serial or None
        return None

    def _connected_serials(self):
        owner = self._owner_window()
        serials = set()
        if getattr(owner, "camera", None) is not None and getattr(owner.camera, "active", True):
            serial = self._selected_serial(getattr(owner, "selected", None))
            if serial:
                serials.add(serial)
        if getattr(owner, "secondary_camera", None) is not None and getattr(owner.secondary_camera, "active", True):
            serial = self._selected_serial(
                getattr(owner, "secondary_selected", None))
            if serial:
                serials.add(serial)
        for serial, worker in getattr(owner, "preview_workers", {}).items():
            if worker.active:
                serials.add(serial)
        calibration = getattr(owner, "cam_lidar_page", None)
        serials.update(w.serial for w in getattr(calibration, "workers", {}).values() if w.active)
        if getattr(calibration, "camera", None) is not None and getattr(calibration.camera, "active", True):
            serial = self._selected_serial(getattr(calibration, "camera_selected", None))
            if serial:
                serials.add(serial)
        return serials

    def _camera_workers(self):
        owner = self._owner_window()
        workers = dict(getattr(owner, "preview_workers", {}))
        calibration = getattr(owner, "cam_lidar_page", None)
        workers.update({w.serial: w for w in getattr(calibration, "workers", {}).values()})
        for camera, selection in (
                (getattr(owner, "camera", None), getattr(owner, "selected", None)),
                (getattr(owner, "secondary_camera", None), getattr(owner, "secondary_selected", None)),
                (getattr(calibration, "camera", None), getattr(calibration, "camera_selected", None))):
            serial = self._selected_serial(selection)
            if camera is not None and serial and hasattr(camera, "latest_frame"):
                workers[serial] = camera
        return workers

    def _refresh_camera_slots(self):
        """Project real device state onto the two independent camera groups."""
        if not hasattr(self, "camera_matrix"):
            return
        owner = self._owner_window()
        entries = {}
        calibration = getattr(owner, "cam_lidar_page", None)
        # A previous selection is not evidence that a camera is still present.
        # Keep identity metadata for actual owners, even if enumeration changes
        # while their camera handle is open (including FAST-Calib ownership).
        selections = [selection for camera, selection in (
            (getattr(owner, "camera", None), getattr(owner, "selected", None)),
            (getattr(owner, "secondary_camera", None), getattr(owner, "secondary_selected", None)),
            (getattr(calibration, "camera", None), getattr(calibration, "camera_selected", None)),
        ) if camera is not None]
        selections.extend(worker.selected for worker in
                          getattr(owner, "preview_workers", {}).values())
        selections.extend(worker.selected for worker in getattr(calibration, "workers", {}).values())
        selections.extend(getattr(worker, "selected", None) for worker in
                          getattr(owner, "_stopping_preview_workers", {}).values())
        for entry in list(getattr(owner, "cameras", None) or []) + selections:
            serial = str(entry.get("serial") or "").strip() if isinstance(entry, dict) else ""
            if not serial:
                continue
            entries[serial] = entry
        connected = self._connected_serials()
        for index, serial in enumerate(self._unbound_serials):
            if serial is not None and serial not in entries:
                self._unbound_serials[index] = None
                self._frames.pop(serial, None)
                self._raw_frames.pop(serial, None)
                self._painted_keys.pop(serial, None)
        for serial in sorted(entries):
            self._assign_slot(serial)
        pending = self._camera_workers()
        stopping = dict(getattr(owner, "_stopping_preview_workers", {}))
        stopping.update(getattr(calibration, "stopping_cameras", {}))
        sdk_loaded = getattr(owner, "sdk", None) is not None
        enumeration_error = getattr(owner, "camera_enumeration_error", "")
        if hasattr(owner, "refresh_sensor_toggle"):
            owner.refresh_sensor_toggle()
        now = time.monotonic()
        for serial in list(self._frames):
            if serial not in connected:
                del self._frames[serial]
        for serial, slot in zip(self._slot_serials + self._unbound_serials,
                                self.camera_matrix.slots + self.unbound_matrix.slots):
            is_connected = serial in connected
            has_capacity = (owner.camera_capacity_available(serial) if
                            hasattr(owner, "camera_capacity_available") else
                            len(owner.connected_camera_serials()) < BOUND_CAMERA_COUNT if
                            hasattr(owner, "connected_camera_serials") else
                            (getattr(owner, "camera", None) is None or
                             getattr(owner, "secondary_camera", None) is None))
            transitioning = serial in stopping or (serial in pending and not is_connected)
            raw = self._raw_frames.get(serial)
            live = raw is not None and now - raw[1] < 2.0
            key = (serial, self._entry_identity(entries.get(serial)), serial in entries,
                   is_connected, has_capacity, transitioning, serial in stopping,
                   sdk_loaded, enumeration_error, live, raw is not None,
                   raw[0].shape[:2] if raw is not None else None)
            if key == getattr(slot, "_presentation_key", None):
                continue
            slot._presentation_key = key
            slot.serial = serial
            if hasattr(slot, "identity_label"):
                slot.identity_label.setText(serial or "预留位置")
                slot.identity_label.setToolTip(self._entry_identity(entries.get(serial)))
            slot.connection_button.setText("")
            action_name = ("断开中" if serial in stopping else "连接中" if transitioning else
                           "断开" if is_connected else "连接")
            slot.connection_button.setAccessibleName(action_name)
            slot.connection_button.setIcon(slot.style().standardIcon(
                QStyle.SP_MediaStop if is_connected else QStyle.SP_MediaPlay))
            slot.connection_button.setEnabled(
                bool(serial in entries and not transitioning and
                     (is_connected or (sdk_loaded and not enumeration_error and has_capacity))))
            if serial in stopping:
                action_hint = f"正在断开 {serial}，请稍候"
            elif transitioning:
                action_hint = f"正在连接 {serial}，请稍候"
            elif is_connected:
                action_hint = f"断开 {serial}"
            elif not serial:
                action_hint = "此位置未配置相机序列号"
            elif not sdk_loaded:
                action_hint = "MVS SDK 未加载，无法连接相机"
            elif enumeration_error:
                action_hint = f"枚举失败，请在相机工作台刷新：{enumeration_error}"
            elif serial not in entries:
                action_hint = f"未检测到 {serial}；请在相机工作台刷新设备列表"
            elif not has_capacity:
                action_hint = "该区域的相机预览名额已占用，请先断开一路"
            else:
                action_hint = f"连接 {serial}"
            slot.connection_button.setToolTip(action_hint)
            if transitioning:
                value = "断开中" if serial in stopping else "连接中"
                slot.preview.set_image(message=value)
                slot.set_state(value, action_hint, "warning", "transitioning",
                               self._entry_identity(entries.get(serial)))
                continue
            if serial in entries:
                entry = entries[serial]
                identity = self._entry_identity(entry)
                if serial and serial in connected:
                    cached = self._frames.get(serial)
                    if self.isVisible():
                        slot.preview.set_image(cached[0] if live and cached else None,
                                               "等待画面" if raw is None else "画面中断")
                    slot.set_state(
                        "采集中" if live else "等待画面" if raw is None else "画面中断",
                        f"{raw[0].shape[1]} × {raw[0].shape[0]} · 实时画面" if live else
                        "已连接 · 等待首帧" if raw is None else
                        "连接尚未关闭 · 最近 2 秒未收到新画面，请检查采集状态",
                        "online" if live else "warning",
                        "connected",
                        identity,
                    )
                    continue
                elif sdk_loaded and not enumeration_error:
                    slot.preview.set_image(message="待连接")
                    slot.set_state(
                        "待连接",
                        "设备已枚举 · 等待打开",
                        "neutral",
                        "detected",
                        identity,
                    )
                    continue

            if not serial:
                value, detail, state, availability, identity = (
                    "未配置", "此位置未配置相机序列号", "neutral", "unconfigured", "未绑定相机")
            elif not sdk_loaded:
                value, detail, state, availability, identity = (
                    "不可用", "MVS SDK 未加载", "offline", "unavailable", "请检查本机 SDK 配置")
            elif enumeration_error:
                value, detail, state, availability, identity = (
                    "枚举失败", f"设备枚举失败：{enumeration_error}", "warning", "unavailable",
                    "请在相机工作台刷新设备列表")
            else:
                value, detail, state, availability, identity = (
                    "未检测到", "本次枚举未发现该序列号；请刷新设备列表并检查供电、网线和网段",
                    "neutral", "missing", "已配置相机")
            slot.preview.set_image(message=value)
            slot.set_state(value, detail, state, availability, identity)

        visible_connected = sum(serial in connected for serial in self._slot_serials)
        self.camera_matrix.set_summary(
            visible_connected, sorted(serial for serial in entries if serial not in self._slot_serials))
        unbound_count = sum(serial in connected for serial in self._unbound_serials)
        overflow = len(set(entries) - set(self._slot_serials) - set(self._unbound_serials))
        self.unbound_matrix.summary.setText(
            f"{unbound_count} / {UNBOUND_CAMERA_SLOTS} 已连接" +
            (f" · 另有 {overflow} 台" if overflow else ""))
        self.unbound_matrix.open_button.setToolTip("刷新设备列表并预览新发现的未绑定相机")

    def set_sensor_state(self, key, value, detail, state="neutral"):
        """Share shell status chips with the overview health band.

        ``main_window`` remains the single owner of device lifecycle state;
        this page only presents the latest status and derives a compact metric.
        """
        self._sensor_states[key] = (str(value), str(detail), str(state))
        if key == "camera":
            self._camera_sensor_state = (value, detail, state)
            self.camera_matrix.set_state(value, detail, state)
            self._refresh_camera_slots()
        self._refresh_health_summary()

    @staticmethod
    def _network_health():
        """Return host link state without probing or changing the network."""
        net_root = Path("/sys/class/net")
        if not net_root.is_dir():
            return "未检查", "--", "当前系统无法读取网卡状态"
        interfaces = []
        active = []
        for entry in sorted(net_root.iterdir()):
            if entry.name == "lo":
                continue
            interfaces.append(entry.name)
            try:
                if (entry / "operstate").read_text(encoding="ascii").strip() == "up":
                    active.append(entry.name)
            except (OSError, UnicodeError):
                continue
        if active:
            return "在线", f"{len(active)} 个活动接口", "、".join(active[:3])
        if interfaces:
            return "未连接", f"发现 {len(interfaces)} 个接口", "等待有线或 USB 网口链路"
        return "未发现", "0 个接口", "请检查网卡驱动和 USB 网口"

    @staticmethod
    def _format_sensor_metric(owner, key, fallback):
        """Optionally expose owner-provided heartbeat/latency metadata."""
        health = getattr(owner, "sensor_health", None)
        if isinstance(health, dict):
            item = health.get(key)
            if isinstance(item, dict):
                heartbeat = item.get("heartbeat") or item.get("last_heartbeat")
                latency = item.get("latency_ms")
                bits = []
                if heartbeat is not None:
                    bits.append(f"心跳 {heartbeat}")
                if latency is not None:
                    bits.append(f"延迟 {latency} ms")
                if bits:
                    return " · ".join(bits)
        return fallback

    def _refresh_health_summary(self):
        if not hasattr(self, "camera_matrix"):
            return
        owner = self._owner_window()
        summary = self.camera_matrix.health_summary
        connected_serials = self._connected_serials()
        connected = len(connected_serials.intersection(self._slot_serials))
        unbound_connected = len(connected_serials.difference(self._slot_serials))
        camera_value, camera_detail, _camera_state = self._sensor_states.get(
            "camera", self._camera_sensor_state)
        camera_metric = self._format_sensor_metric(
            owner, "camera", f"{connected} / {BOUND_CAMERA_COUNT} 路")
        if connected or unbound_connected or camera_value in ("已连接", "在线"):
            camera_health = "在线"
            camera_detail = f"{connected} 台已绑定相机连接 · {camera_detail}"
            if unbound_connected:
                camera_detail += f" · {unbound_connected} 台未绑定相机已连接"
        elif camera_value in ("枚举失败", "不可用"):
            camera_health = "异常" if camera_value == "不可用" else "检查中"
        elif camera_value in ("连接处理中", "待连接"):
            camera_health = "启动中" if camera_value == "连接处理中" else "待连接"
        else:
            camera_health = "未检查"
        summary.set_health("camera", camera_health, camera_metric, camera_detail)

        for key, title in (("lidar", "LiDAR"), ("radar", "Radar")):
            value, detail, _state = self._sensor_states.get(
                key, ("未启动", f"等待 {title} 连接", "neutral"))
            if value in ("在线", "标定预览", "回放中"):
                health = "在线"
            elif value in ("采集异常", "异常", "不可用"):
                health = "异常"
            elif value in ("等待数据", "连接中", "启动中", "检测中", "数据中断", "回放等待"):
                health = "启动中" if value in ("连接中", "启动中", "检测中") else "数据中断"
            else:
                health = "未启动"
            metric = self._format_sensor_metric(owner, key, value)
            summary.set_health(key, health, metric, detail)

        ros_override = getattr(owner, "ros_health", None)
        if isinstance(ros_override, (tuple, list)) and len(ros_override) >= 3:
            summary.set_health("ros", ros_override[0], ros_override[1], ros_override[2])
        else:
            ros_setup = Path("/opt/ros/humble/setup.bash")
            summary.set_health(
                "ros", "可用" if ros_setup.is_file() else "未检查",
                "Humble 环境" if ros_setup.is_file() else "--",
                "已发现 ROS 2 环境；节点心跳在启动采集后显示" if ros_setup.is_file()
                else "启动自检时检查 ROS 2 环境")
        summary.set_health("network", *self._network_health())
        summary.set_updated()

    def set_activity(self, message, state=None):
        """The shell footer and shared log own the latest-activity display."""
        # Tooltips propagate to children that have no tooltip of their own.
        # A radar log must never become the camera workbench's help text.
        self.header.setToolTip("")
