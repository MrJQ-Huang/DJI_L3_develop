"""Dense, real-status overview for the multi-sensor calibration workbench."""

import time

from PyQt5.QtCore import QRect, QSize, QTimer, Qt, pyqtSignal
from PyQt5.QtGui import QColor, QFontMetrics, QImage, QPainter
from PyQt5.QtWidgets import (
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLayout,
    QPushButton,
    QSizePolicy,
    QStyle,
    QVBoxLayout,
    QWidget,
)


def _repolish(widget):
    """Refresh a Qt property selector after a live state change."""
    widget.style().unpolish(widget)
    widget.style().polish(widget)
    widget.update()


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


class _CameraPreview(QWidget):
    """Letterboxed thumbnail that never changes the surrounding layout."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.image = QImage()
        self.message = "未连接"
        self.setMinimumHeight(100)
        self.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Expanding)

    def sizeHint(self):
        return QSize(320, 130)

    def set_image(self, image=None, message="未连接"):
        image = image if image is not None else QImage()
        if image.cacheKey() == self.image.cacheKey() and message == self.message:
            return
        self.image = image
        self.message = message
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor("#102B35"))
        if self.image.isNull():
            painter.setPen(QColor("#B9CDD2"))
            painter.drawText(self.rect(), Qt.AlignCenter, self.message)
            return
        size = self.image.size().scaled(self.size(), Qt.KeepAspectRatio)
        target = QRect((self.width() - size.width()) // 2,
                       (self.height() - size.height()) // 2,
                       size.width(), size.height())
        painter.setRenderHint(QPainter.SmoothPixmapTransform)
        painter.drawImage(target, self.image)


class _CameraSlot(QFrame):
    """One of six persistent camera positions in the overview matrix."""

    activated = pyqtSignal()
    connection_requested = pyqtSignal(str)

    def __init__(self, index, parent=None):
        super().__init__(parent)
        self.setObjectName("cameraSlot")
        self.setProperty("sensor", "camera")
        self.setProperty("state", "neutral")
        self.setProperty("availability", "reserved")
        self.setMinimumHeight(230)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self._state_key = None
        self.serial = None
        self._identity_text = ""

        layout = QVBoxLayout(self)
        layout.setContentsMargins(10, 8, 10, 8)
        layout.setSpacing(2)

        header = QHBoxLayout()
        header.setContentsMargins(0, 0, 0, 0)
        header.setSpacing(8)
        self.index_label = QLabel(f"CAM {index:02d}")
        self.index_label.setObjectName("cameraSlotIndex")
        header.addWidget(self.index_label)
        self.serial_label = QLabel()
        self.serial_label.setObjectName("cameraSlotIndex")
        header.addWidget(self.serial_label)
        header.addStretch(1)
        self.state = _StateMark(self)
        header.addWidget(self.state, 0, Qt.AlignTop)
        layout.addLayout(header)

        self.title = QLabel(f"相机 {index}")
        self.title.setObjectName("cameraSlotTitle")
        # The slot index already identifies the position; keep the title
        # object for compatibility but avoid a duplicate line in the tile.
        self.title.hide()

        self.value = QLabel("未连接")
        self.value.setObjectName("cameraSlotValue")
        self.value.hide()

        self.preview = _CameraPreview(self)
        layout.addWidget(self.preview, 1)

        self.detail = QLabel("预留槽位 · 暂无设备")
        self.detail.setObjectName("cameraSlotDetail")
        self.detail.setWordWrap(True)
        layout.addWidget(self.detail)

        self.identity = QLabel("等待真实设备枚举")
        self.identity.setObjectName("cameraSlotIdentity")
        self.identity.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        self.detail.setMaximumHeight(19)
        self.identity.setMaximumHeight(19)
        layout.addWidget(self.identity)

        self.open_button = QPushButton("打开相机工作台")
        self.open_button.setObjectName("slotAction")
        self.open_button.setCursor(Qt.PointingHandCursor)
        self.open_button.clicked.connect(self.activated)
        actions = QHBoxLayout()
        actions.setSpacing(6)
        actions.addWidget(self.open_button)
        self.connection_button = QPushButton("连接")
        self.connection_button.setObjectName("slotAction")
        self.connection_button.setCursor(Qt.PointingHandCursor)
        self.connection_button.setMinimumWidth(58)
        self.connection_button.setEnabled(False)
        self.connection_button.clicked.connect(
            lambda: self.connection_requested.emit(self.serial or ""))
        actions.addWidget(self.connection_button)
        actions.addStretch(1)
        layout.addLayout(actions)

    def set_state(self, value, detail, state="neutral",
                  availability="reserved", identity=""):
        key = (value, detail, state, availability, identity)
        if key == self._state_key:
            return
        self._state_key = key
        self.value.setText(str(value))
        self.detail.setText(str(detail))
        self._identity_text = str(identity or "暂无设备信息")
        self.identity.setToolTip(self._identity_text)
        self._elide_identity()
        self.setProperty("state", state)
        self.setProperty("availability", availability)
        self.state.set_state(value, state)
        _repolish(self)

    def _elide_identity(self):
        self.identity.setText(QFontMetrics(self.identity.font()).elidedText(
            self._identity_text, Qt.ElideRight, max(0, self.identity.width())))

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._elide_identity()


class _CameraMatrix(QFrame):
    """Responsive 6-slot camera matrix with a compact aggregate readout."""

    activated = pyqtSignal()
    connection_requested = pyqtSignal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("cameraMatrixPanel")
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setMinimumHeight(300)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(10, 9, 10, 10)
        layout.setSpacing(6)

        header = QHBoxLayout()
        header.setContentsMargins(0, 0, 0, 0)
        header.setSpacing(10)

        title_group = QVBoxLayout()
        title_group.setContentsMargins(0, 0, 0, 0)
        title_group.setSpacing(1)
        title = QLabel("相机阵列")
        title.setObjectName("panelTitle")
        title_group.addWidget(title)
        self.subtitle = QLabel("最多 6 路 · 保留未连接槽位 · 只显示真实设备信息")
        self.subtitle.setObjectName("panelHint")
        title_group.addWidget(self.subtitle)
        header.addLayout(title_group, 1)

        self.summary = QLabel("0 / 6 已连接")
        self.summary.setObjectName("matrixSummary")
        header.addWidget(self.summary, 0, Qt.AlignVCenter)

        self.state = _StateMark(self)
        header.addWidget(self.state, 0, Qt.AlignVCenter)

        self.open_button = QPushButton("进入工作台")
        self.open_button.setObjectName("matrixAction")
        self.open_button.setCursor(Qt.PointingHandCursor)
        self.open_button.clicked.connect(self.activated)
        header.addWidget(self.open_button, 0, Qt.AlignVCenter)
        layout.addLayout(header)

        self.matrix_host = QWidget(self)
        self.matrix_host.setObjectName("cameraMatrixHost")
        self.grid = QGridLayout(self.matrix_host)
        self.grid.setContentsMargins(0, 0, 0, 0)
        self.grid.setHorizontalSpacing(9)
        self.grid.setVerticalSpacing(9)
        layout.addWidget(self.matrix_host, 1)

        self.slots = []
        for index in range(1, 7):
            slot = _CameraSlot(index, self.matrix_host)
            slot.activated.connect(self.activated)
            slot.connection_requested.connect(self.connection_requested)
            self.slots.append(slot)

        self._columns = None
        self.set_columns(3)

    def set_columns(self, columns):
        columns = max(1, min(3, int(columns)))
        if columns == self._columns:
            return
        self._columns = columns

        while self.grid.count():
            item = self.grid.takeAt(0)
            if item.widget() is not None:
                item.widget().setParent(self.matrix_host)

        for row in range(6):
            self.grid.setRowStretch(row, 0)
        for column in range(3):
            self.grid.setColumnStretch(column, 0)
        rows = (len(self.slots) + columns - 1) // columns
        for row in range(rows):
            self.grid.setRowStretch(row, 1)
        for column in range(columns):
            self.grid.setColumnStretch(column, 1)

        for index, slot in enumerate(self.slots):
            self.grid.addWidget(slot, index // columns, index % columns)
        # QScrollArea must see the new row count before assigning child geometry.
        row_height = max(max(slot.minimumHeight(), slot.minimumSizeHint().height())
                         for slot in self.slots)
        self.matrix_host.setMinimumHeight(rows * row_height + (rows - 1) * 9)
        self.setMinimumHeight(self.matrix_host.minimumHeight() + 72)

    def set_state(self, value, detail, state="neutral"):
        """Update only the aggregate readout; individual slots stay authoritative."""
        self.state.set_state(value, state)
        self.subtitle.setText(str(detail))

    def set_summary(self, connected_count):
        count = max(0, min(6, int(connected_count)))
        self.summary.setText(f"{count} / 6 已连接")


class _SensorCard(QFrame):
    """Compact LiDAR or radar state card with a direct workspace route."""

    activated = pyqtSignal()

    def __init__(self, title, tag, sensor, parent=None):
        super().__init__(parent)
        self.setObjectName("sensorCard")
        self.setProperty("sensor", sensor)
        self.setProperty("state", "neutral")
        self.setMinimumHeight(136)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(14, 11, 14, 11)
        layout.setSpacing(4)

        header = QHBoxLayout()
        header.setContentsMargins(0, 0, 0, 0)
        header.setSpacing(8)
        self.tag = QLabel(tag)
        self.tag.setObjectName("sensorTag")
        header.addWidget(self.tag)
        self.title = QLabel(title)
        self.title.setObjectName("sensorName")
        header.addWidget(self.title, 1)
        self.state = _StateMark(self)
        header.addWidget(self.state, 0, Qt.AlignTop)
        layout.addLayout(header)

        self.value = QLabel("未启动")
        self.value.setObjectName("sensorValue")
        layout.addWidget(self.value)

        self.detail = QLabel("等待当前设备链路状态")
        self.detail.setObjectName("sensorDetail")
        self.detail.setWordWrap(True)
        layout.addWidget(self.detail, 1)

        self.open_button = QPushButton("打开工作台")
        self.open_button.setObjectName("sensorAction")
        self.open_button.setCursor(Qt.PointingHandCursor)
        self.open_button.clicked.connect(self.activated)
        layout.addWidget(self.open_button, 0, Qt.AlignLeft)

    def set_state(self, value, detail, state="neutral"):
        self.value.setText(str(value))
        self.detail.setText(str(detail))
        self.state.set_state(value, state)
        self.setProperty("state", state)
        _repolish(self)


class _ActivityBar(QFrame):
    """Compact top readout that keeps the latest application message visible."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("overviewHeader")
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self.setMinimumHeight(74)

        layout = QHBoxLayout(self)
        layout.setContentsMargins(13, 9, 13, 9)
        layout.setSpacing(14)

        heading = QVBoxLayout()
        heading.setContentsMargins(0, 0, 0, 0)
        heading.setSpacing(1)
        eyebrow = QLabel("LIVE SENSOR OVERVIEW")
        eyebrow.setObjectName("overviewEyebrow")
        heading.addWidget(eyebrow)
        title = QLabel("多传感器运行面板")
        title.setObjectName("overviewHeading")
        heading.addWidget(title)
        copy = QLabel("六路相机槽位 · AT128 激光雷达 · ARS548 毫米波")
        copy.setObjectName("overviewCopy")
        heading.addWidget(copy)
        layout.addLayout(heading, 1)

        activity_group = QVBoxLayout()
        activity_group.setContentsMargins(0, 0, 0, 0)
        activity_group.setSpacing(2)
        activity_label = QLabel("最新活动")
        activity_label.setObjectName("activityLabel")
        activity_group.addWidget(activity_label)
        self.activity = QLabel("等待设备状态")
        self.activity.setObjectName("activityText")
        self.activity.setMinimumWidth(120)
        self.activity.setMaximumWidth(430)
        self.activity.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        activity_group.addWidget(self.activity)
        layout.addLayout(activity_group, 1)

        state_group = QVBoxLayout()
        state_group.setContentsMargins(0, 0, 0, 0)
        state_group.setSpacing(2)
        state_label = QLabel("工作区")
        state_label.setObjectName("activityLabel")
        state_group.addWidget(state_label)
        self.workspace_state = QLabel("READY")
        self.workspace_state.setObjectName("workspaceState")
        self.workspace_state.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        state_group.addWidget(self.workspace_state)
        layout.addLayout(state_group, 0)
        self.sensors_button = QPushButton("一键启用")
        self.sensors_button.setObjectName("matrixAction")
        self.sensors_button.setMinimumWidth(116)
        self.sensors_button.setIcon(self.style().standardIcon(QStyle.SP_MediaPlay))
        self.sensors_button.setToolTip("启用六路相机、AT128 和 ARS548")
        state_group.addWidget(self.sensors_button, 0, Qt.AlignRight)


class OverviewPage(QWidget):
    """Real-status overview with a responsive six-camera matrix."""

    page_requested = pyqtSignal(int)
    camera_connection_requested = pyqtSignal(str)
    sensors_toggle_requested = pyqtSignal()

    def __init__(self, parent=None, camera_positions=None):
        super().__init__(parent)
        self._device_owner = parent
        self._slot_serials = [None] * 6
        for serial, position in (camera_positions or {}).items():
            if 1 <= position <= 6:
                self._slot_serials[position - 1] = serial
        self._frames = {}
        self.setObjectName("overviewPage")
        self.setStyleSheet(_OVERVIEW_STYLE)
        self._activity_message = "等待设备状态"
        self._camera_columns = None
        self._device_columns = None
        self._camera_sensor_state = ("待连接", "等待设备状态", "neutral")

        layout = QVBoxLayout(self)
        layout.setSizeConstraint(QLayout.SetMinimumSize)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(10)

        self.header = _ActivityBar(self)
        self.header.sensors_button.clicked.connect(self.sensors_toggle_requested)
        self.activity = self.header.activity
        self.workspace_state = self.header.workspace_state
        layout.addWidget(self.header, 0)

        self.camera_matrix = _CameraMatrix(self)
        self.camera_matrix.activated.connect(
            lambda: self.page_requested.emit(1))
        self.camera_matrix.connection_requested.connect(self.camera_connection_requested)
        layout.addWidget(self.camera_matrix, 1)

        devices_host = QWidget(self)
        devices_host.setObjectName("devicesHost")
        devices_layout = QVBoxLayout(devices_host)
        devices_layout.setContentsMargins(0, 0, 0, 0)
        devices_layout.setSpacing(7)

        devices_header = QHBoxLayout()
        devices_header.setContentsMargins(2, 0, 2, 0)
        devices_title = QLabel("其他传感器")
        devices_title.setObjectName("sectionTitle")
        devices_header.addWidget(devices_title)
        devices_header.addStretch(1)
        self.devices_hint = QLabel("真实链路状态 · 未提供虚构指标")
        self.devices_hint.setObjectName("sectionHint")
        devices_header.addWidget(self.devices_hint)
        devices_layout.addLayout(devices_header)

        device_grid_host = QWidget(devices_host)
        self.device_grid = QGridLayout(device_grid_host)
        self.device_grid.setContentsMargins(0, 0, 0, 0)
        self.device_grid.setHorizontalSpacing(9)
        self.device_grid.setVerticalSpacing(9)

        self.sensor_cards = {"camera": self.camera_matrix}
        self.radar_card = _SensorCard(
            "ARS548 毫米波雷达", "RADAR", "radar", device_grid_host)
        self.lidar_card = _SensorCard(
            "AT128 激光雷达", "LIDAR", "lidar", device_grid_host)
        self.cam_lidar_card = _SensorCard(
            "FAST-Calib标定", "CALIB", "cam_lidar", device_grid_host)
        self.radar_card.activated.connect(lambda: self.page_requested.emit(2))
        self.lidar_card.activated.connect(lambda: self.page_requested.emit(3))
        self.cam_lidar_card.activated.connect(lambda: self.page_requested.emit(4))
        self.device_cards = (
            self.radar_card,
            self.lidar_card,
            self.cam_lidar_card,
        )
        devices_layout.addWidget(device_grid_host)
        layout.addWidget(devices_host, 0)

        self.sensor_cards["radar"] = self.radar_card
        self.sensor_cards["lidar"] = self.lidar_card
        self.sensor_cards["cam_lidar"] = self.cam_lidar_card
        self.chain_labels = {
            "camera": self.camera_matrix.summary,
            "radar": self.radar_card.value,
            "lidar": self.lidar_card.value,
            "cam_lidar": self.cam_lidar_card.value,
        }

        # Keep the previous internal status shape available to diagnostic code.
        self.rail_rows = {
            "camera": self.camera_matrix.state,
            "radar": self.radar_card.state,
            "lidar": self.lidar_card.state,
            "cam_lidar": self.cam_lidar_card.state,
        }
        self.workflow_nodes = {
            "camera": self.camera_matrix,
            "radar": self.radar_card,
            "lidar": self.lidar_card,
            "cam_lidar": self.cam_lidar_card,
        }

        self._apply_device_layout()
        QTimer.singleShot(0, self._apply_camera_layout)
        QTimer.singleShot(0, self._refresh_camera_slots)
        self._camera_refresh_timer = QTimer(self)
        self._camera_refresh_timer.setInterval(200)
        self._camera_refresh_timer.timeout.connect(self._refresh_camera_slots)
        self._camera_refresh_timer.start()

    def _owner_window(self):
        """Return the existing main window that owns real device state."""
        return self._device_owner if self._device_owner is not None else self.window()

    def set_camera_frame(self, serial, frame):
        """Share acquired BGR frames without opening another camera handle."""
        if not serial or frame is None or serial not in self._connected_serials() or not self._assign_slot(serial):
            return
        now = time.monotonic()
        previous = self._frames.get(serial)
        if previous is not None and now - previous[1] < 0.1:
            return
        height, width = frame.shape[:2]
        image = QImage(frame.data, width, height, frame.strides[0], QImage.Format_RGB888)
        image = image.rgbSwapped().scaled(640, 400, Qt.KeepAspectRatio, Qt.SmoothTransformation)
        self._frames[serial] = (image, now, width, height)
        if self.isVisible():
            self._refresh_camera_slots()

    def clear_camera_frame(self, serial):
        self._frames.pop(serial, None)
        if self.isVisible():
            self._refresh_camera_slots()

    def _assign_slot(self, serial):
        if serial in self._slot_serials:
            return True
        if None not in self._slot_serials:
            return False
        self._slot_serials[self._slot_serials.index(None)] = serial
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
        if getattr(owner, "camera", None) is not None:
            serial = self._selected_serial(getattr(owner, "selected", None))
            if serial:
                serials.add(serial)
        if getattr(owner, "secondary_camera", None) is not None:
            serial = self._selected_serial(
                getattr(owner, "secondary_selected", None))
            if serial:
                serials.add(serial)
        for serial, worker in getattr(owner, "preview_workers", {}).items():
            if worker.active:
                serials.add(serial)
        calibration = getattr(owner, "cam_lidar_page", None)
        if getattr(calibration, "camera", None) is not None:
            serial = self._selected_serial(getattr(calibration, "camera_selected", None))
            if serial:
                serials.add(serial)
        return serials

    def _refresh_camera_slots(self):
        """Project the main window's enumerated devices onto six honest slots."""
        if not hasattr(self, "camera_matrix"):
            return
        owner = self._owner_window()
        entries = {}
        calibration = getattr(owner, "cam_lidar_page", None)
        selections = [getattr(owner, "selected", None),
                      getattr(owner, "secondary_selected", None),
                      getattr(calibration, "camera_selected", None)]
        selections.extend(worker.selected for worker in
                          getattr(owner, "preview_workers", {}).values())
        for entry in list(getattr(owner, "cameras", None) or []) + selections:
            serial = str(entry.get("serial") or "").strip() if isinstance(entry, dict) else ""
            if not serial:
                continue
            entries[serial] = entry
        for serial in sorted(entries):
            self._assign_slot(serial)

        connected = self._connected_serials()
        pending = getattr(owner, "preview_workers", {})
        stopping = getattr(owner, "_stopping_preview_workers", {})
        sdk_loaded = getattr(owner, "sdk", None) is not None
        if hasattr(owner, "refresh_sensor_toggle"):
            owner.refresh_sensor_toggle()
        now = time.monotonic()
        for serial in list(self._frames):
            if serial not in connected:
                del self._frames[serial]
        for index, slot in enumerate(self.camera_matrix.slots):
            serial = self._slot_serials[index]
            slot.serial = serial
            slot.serial_label.setText(serial or "")
            is_connected = serial in connected
            has_capacity = (len(owner.connected_camera_serials()) < 6 if
                            hasattr(owner, "connected_camera_serials") else
                            (getattr(owner, "camera", None) is None or
                             getattr(owner, "secondary_camera", None) is None))
            transitioning = serial in stopping or (serial in pending and not is_connected)
            slot.connection_button.setText(
                "断开中" if serial in stopping else
                "连接中" if serial in pending and not is_connected else
                "断开" if is_connected else "连接")
            slot.connection_button.setEnabled(
                bool(serial in entries and not transitioning and
                     (is_connected or (sdk_loaded and has_capacity))))
            slot.connection_button.setToolTip(
                f"断开 {serial}" if is_connected else
                (f"连接 {serial}" if serial in entries and has_capacity else
                 "六路相机已连接" if serial in entries else "未检测到相机"))
            if serial in entries:
                entry = entries[serial]
                identity = self._entry_identity(entry)
                if serial and serial in connected:
                    cached = self._frames.get(serial)
                    live = cached is not None and now - cached[1] < 2.0
                    slot.preview.set_image(cached[0] if live else None,
                                           "等待画面" if cached is None else "画面中断")
                    slot.set_state(
                        "采集中" if live else "等待画面",
                        f"{cached[2]} × {cached[3]} · 实时画面" if live else "已连接 · 等待有效帧",
                        "online" if live else "warning",
                        "connected",
                        identity,
                    )
                else:
                    slot.preview.set_image(message="待连接")
                    slot.set_state(
                        "待连接",
                        "设备已枚举 · 等待打开",
                        "neutral",
                        "detected",
                        identity,
                    )
                continue

            slot.preview.set_image()
            if not entries and index == 0:
                if sdk_loaded:
                    slot.set_state(
                        "待连接",
                        "尚未枚举到设备",
                        "neutral",
                        "detected",
                        "等待 MVS 设备枚举",
                    )
                else:
                    slot.set_state(
                        "不可用",
                        "MVS SDK 未加载",
                        "offline",
                        "unavailable",
                        "请检查本机 SDK 配置",
                    )
                continue

            slot.set_state(
                "未连接",
                "预留槽位 · 暂无设备",
                "neutral",
                "reserved",
                "等待真实设备接入",
            )

        visible_connected = sum(serial in connected for serial in self._slot_serials)
        self.camera_matrix.set_summary(visible_connected)

    def _apply_camera_layout(self):
        width = max(0, self.width())
        # Thresholds are based on the content viewport, not the whole window:
        # the sidebar and page margins already consume several hundred pixels.
        if width >= 920:
            columns = 3
        elif width >= 620:
            columns = 2
        else:
            columns = 1
        if columns != self._camera_columns:
            self._camera_columns = columns
            self.camera_matrix.set_columns(columns)

    def _apply_device_layout(self):
        columns = 2 if self.width() >= 720 else 1
        if columns == self._device_columns:
            return
        self._device_columns = columns

        while self.device_grid.count():
            self.device_grid.takeAt(0)

        for row in range(3):
            self.device_grid.setRowStretch(row, 0)
        for column in range(2):
            self.device_grid.setColumnStretch(column, 0)
        for index, card in enumerate(self.device_cards):
            row = index if columns == 1 else index // columns
            column = 0 if columns == 1 else index % columns
            self.device_grid.addWidget(card, row, column)
        for column in range(columns):
            self.device_grid.setColumnStretch(column, 1)

    def set_sensor_state(self, key, value, detail, state="neutral"):
        """Update a sensor card using only the real state supplied by the main window."""
        if key == "camera":
            self._camera_sensor_state = (value, detail, state)
            self.camera_matrix.set_state(value, detail, state)
            self._refresh_camera_slots()
            return

        card = self.sensor_cards.get(key)
        if card is None:
            return
        card.set_state(value, detail, state)

    def set_activity(self, message, state=None):
        """Show the latest application activity without fabricating telemetry."""
        self._activity_message = " ".join(
            str(message or "等待设备状态").split())
        self._update_activity_text()
        QTimer.singleShot(0, self._update_activity_text)
        state = state or ("warning" if message else "neutral")
        state_labels = {
            "online": "ACTIVE",
            "warning": "CHECK",
            "error": "ERROR",
            "neutral": "READY",
        }
        self.workspace_state.setText(state_labels.get(state, "READY"))
        self.workspace_state.setProperty("state", state)
        _repolish(self.workspace_state)

    def _update_activity_text(self):
        if not hasattr(self, "activity"):
            return
        width = max(180, self.activity.width() - 16)
        text = QFontMetrics(self.activity.font()).elidedText(
            self._activity_message, Qt.ElideRight, width)
        self.activity.setText(text)
        self.activity.setToolTip(self._activity_message)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._update_activity_text()
        self._apply_camera_layout()
        self._apply_device_layout()


_OVERVIEW_STYLE = """
QWidget#overviewPage {
    background: transparent;
}
QFrame#overviewHeader {
    background: #F4FBFE;
    border: 1px solid #9AC6D9;
    border-radius: 8px;
}
QLabel#overviewEyebrow {
    color: #237EA8;
    font-size: 11px;
    font-weight: 800;
}
QLabel#overviewHeading {
    color: #123E5A;
    font-size: 21px;
    font-weight: 800;
}
QLabel#overviewCopy {
    color: #567A8B;
    font-size: 12px;
}
QLabel#activityLabel {
    color: #5C8294;
    font-size: 11px;
    font-weight: 800;
}
QLabel#activityText {
    color: #17384D;
    background: #EAF5FA;
    border: 1px solid #B3D3E0;
    border-radius: 5px;
    padding: 6px 9px;
    font-size: 12px;
    font-weight: 600;
}
QLabel#workspaceState {
    color: #16759F;
    font-size: 15px;
    font-weight: 800;
}
QLabel#workspaceState[state="online"] {
    color: #18835E;
}
QLabel#workspaceState[state="warning"],
QLabel#workspaceState[state="error"] {
    color: #AD6D10;
}
QFrame#cameraMatrixPanel {
    background: #F7FCFE;
    border: 1px solid #A5C8D8;
    border-radius: 8px;
}
QLabel#panelTitle {
    color: #17384D;
    font-size: 17px;
    font-weight: 800;
}
QLabel#panelHint, QLabel#sectionHint {
    color: #5C8294;
    font-size: 11px;
}
QLabel#matrixSummary {
    color: #176D93;
    font-size: 14px;
    font-weight: 800;
}
QFrame#cameraSlot {
    background: #F8FCFE;
    border: 1px solid #B3D3E0;
    border-top: 3px solid #6FA9D5;
    border-radius: 7px;
}
QFrame#cameraSlot[availability="detected"] {
    background: #F5FBFE;
    border-color: #8FBFD4;
}
QFrame#cameraSlot[availability="connected"] {
    background: #F1FAF6;
    border-color: #5B9E7E;
    border-top-color: #3F9F81;
}
QFrame#cameraSlot[availability="unavailable"] {
    background: #FFF3F5;
    border-color: #C4616B;
    border-top-color: #C4616B;
}
QLabel#cameraSlotIndex {
    color: #5C8294;
    font-size: 11px;
    font-weight: 800;
    letter-spacing: 0;
}
QLabel#cameraSlotTitle {
    color: #285A70;
    font-size: 14px;
    font-weight: 800;
}
QLabel#cameraSlotValue {
    color: #123E5A;
    font-size: 24px;
    font-weight: 800;
}
QLabel#cameraSlotDetail {
    color: #4F7486;
    font-size: 12px;
    font-weight: 600;
}
QLabel#cameraSlotIdentity {
    color: #7896A3;
    font-size: 11px;
}
QFrame#stateMark {
    background: #EAF5FA;
    border: 1px solid #A5C8D8;
    border-radius: 5px;
}
QFrame#stateMark[state="online"] {
    background: #DDF3E8;
    border-color: #5B9E7E;
}
QFrame#stateMark[state="warning"] {
    background: #FFF0CB;
    border-color: #C29145;
}
QFrame#stateMark[state="offline"] {
    background: #FFE0E5;
    border-color: #C4616B;
}
QLabel#stateDot {
    background: #7896A3;
    border-radius: 3px;
}
QLabel#stateDot[state="online"] {
    background: #3F9F81;
}
QLabel#stateDot[state="warning"] {
    background: #C29145;
}
QLabel#stateDot[state="offline"] {
    background: #C4616B;
}
QLabel#stateText {
    color: #285A70;
    font-size: 11px;
    font-weight: 700;
}
QPushButton#matrixAction, QPushButton#slotAction, QPushButton#sensorAction {
    background: #EAF5FA;
    color: #176D93;
    border: 1px solid #76B5CF;
    border-radius: 5px;
    padding: 5px 10px;
    min-height: 18px;
    font-size: 11px;
    font-weight: 800;
}
QPushButton#matrixAction:hover, QPushButton#slotAction:hover,
QPushButton#sensorAction:hover {
    background: #DDF2FB;
    border-color: #2F9ED0;
}
QPushButton#matrixAction:pressed, QPushButton#slotAction:pressed,
QPushButton#sensorAction:pressed {
    background: #BDE7F5;
}
QPushButton#slotAction:disabled {
    background: #EDF1F3;
    color: #89979D;
    border-color: #CED9DE;
}
QFrame#sensorCard {
    background: #F7FCFE;
    border: 1px solid #A5C8D8;
    border-radius: 7px;
}
QFrame#sensorCard[sensor="radar"] {
    border-top: 3px solid #C29145;
}
QFrame#sensorCard[sensor="lidar"] {
    border-top: 3px solid #5B9E7E;
}
QFrame#sensorCard[sensor="cam_lidar"] {
    border-top: 3px solid #2F9ED0;
}
QFrame#sensorCard[state="online"] {
    background: #F1FAF6;
    border-color: #5B9E7E;
}
QFrame#sensorCard[state="warning"] {
    background: #FFF9ED;
    border-color: #C29145;
}
QFrame#sensorCard[state="offline"] {
    background: #FFF3F5;
    border-color: #C4616B;
}
QLabel#sensorTag {
    color: #7896A3;
    font-size: 10px;
    font-weight: 800;
    letter-spacing: 1px;
}
QLabel#sensorName {
    color: #285A70;
    font-size: 14px;
    font-weight: 800;
}
QLabel#sensorValue {
    color: #123E5A;
    font-size: 22px;
    font-weight: 800;
}
QLabel#sensorDetail {
    color: #567A8B;
    font-size: 12px;
}
"""
