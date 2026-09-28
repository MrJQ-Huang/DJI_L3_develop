"""Dense, real-status overview for the multi-sensor calibration workbench."""

import time

from PyQt5.QtCore import QRect, QSize, QTimer, Qt, pyqtSignal
from PyQt5.QtGui import QColor, QImage, QPainter
from PyQt5.QtWidgets import (
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)

from calibration_system.ui.components import ViewportLayout
from calibration_system.core.theme import COLORS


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

    activated = pyqtSignal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.image = QImage()
        self.message = "未连接"
        self.setMinimumHeight(36)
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

        layout = QVBoxLayout(self)
        layout.setContentsMargins(6, 5, 6, 6)
        layout.setSpacing(4)
        header = QHBoxLayout()
        header.setSpacing(5)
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
        self.connection_button.clicked.connect(
            lambda: self.connection_requested.emit(self.serial or ""))
        header.addWidget(self.connection_button)
        layout.addLayout(header)

        self.preview = _CameraPreview(self)
        self.preview.activated.connect(self.activated)
        layout.addWidget(self.preview, 1)

    def set_state(self, value, detail, state="neutral",
                  availability="unconfigured", identity=""):
        key = (self.serial, value, detail, state, availability, identity)
        if key == self._state_key:
            return
        self._state_key = key
        # Serial/model/IP and diagnostics remain available without taking
        # vertical space away from the six live images.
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
    """All six camera positions stay in a 3 x 2 live-view wall."""

    activated = pyqtSignal()
    connection_requested = pyqtSignal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("cameraMatrixPanel")
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(8, 6, 8, 8)
        layout.setSpacing(6)

        self.header = QWidget(self)
        header = QHBoxLayout(self.header)
        header.setContentsMargins(0, 0, 0, 0)
        header.setSpacing(10)
        title = QLabel("六路相机")
        title.setObjectName("panelTitle")
        header.addWidget(title)
        self.summary = QLabel("0 / 6 已连接")
        self.summary.setObjectName("matrixSummary")
        header.addWidget(self.summary)
        header.addStretch(1)
        self.open_button = QPushButton("相机工作台")
        self.open_button.setObjectName("matrixAction")
        self.open_button.setToolTip("打开相机工作台：设备枚举、连接与图像预览")
        self.open_button.clicked.connect(self.activated)
        header.addWidget(self.open_button)
        self.header.sensors_button = QPushButton("一键启用")
        self.header.sensors_button.setObjectName("matrixAction")
        self.header.sensors_button.setToolTip("启用六路相机、AT128 和 ARS548")
        header.addWidget(self.header.sensors_button)
        layout.addWidget(self.header)

        self.matrix_host = QWidget(self)
        self.matrix_host.setObjectName("cameraMatrixHost")
        self.grid = QGridLayout(self.matrix_host)
        self.grid.setContentsMargins(0, 0, 0, 0)
        self.grid.setHorizontalSpacing(6)
        self.grid.setVerticalSpacing(6)
        layout.addWidget(self.matrix_host, 1)
        self.slots = []
        self._columns = 3
        for index in range(6):
            slot = _CameraSlot(index + 1, self.matrix_host)
            slot.activated.connect(self.activated)
            slot.connection_requested.connect(self.connection_requested)
            self.slots.append(slot)
            self.grid.addWidget(slot, index // 3, index % 3)
        for row in range(2):
            self.grid.setRowStretch(row, 1)
        for column in range(3):
            self.grid.setColumnStretch(column, 1)

    def set_state(self, value, detail, state="neutral"):
        self.summary.setToolTip(f"{value}\n{detail}")
        self.setProperty("state", state)

    def set_summary(self, connected_count, unassigned=()):
        count = max(0, min(6, int(connected_count)))
        extra = f" · {len(unassigned)} 未绑定" if unassigned else ""
        self.summary.setText(f"{count} / 6 已连接{extra}")
        self.open_button.setToolTip(
            "打开相机工作台：设备枚举、连接与图像预览" +
            ("\n发现未绑定序列号：" + "、".join(unassigned) +
             "\n可在相机工作台选择连接；如为替换设备，请更新六路相机序列号映射。"
             if unassigned else ""))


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
        self._camera_sensor_state = ("待连接", "等待设备状态", "neutral")
        layout = ViewportLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)
        self.camera_matrix = _CameraMatrix(self)
        self.camera_matrix.activated.connect(lambda: self.page_requested.emit(1))
        self.camera_matrix.connection_requested.connect(self.camera_connection_requested)
        self.header = self.camera_matrix.header
        self.header.sensors_button.clicked.connect(self.sensors_toggle_requested)
        layout.addWidget(self.camera_matrix, 1)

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
        selections.extend(getattr(worker, "selected", None) for worker in
                          getattr(owner, "_stopping_preview_workers", {}).values())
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
        enumeration_error = getattr(owner, "camera_enumeration_error", "")
        if hasattr(owner, "refresh_sensor_toggle"):
            owner.refresh_sensor_toggle()
        now = time.monotonic()
        for serial in list(self._frames):
            if serial not in connected:
                del self._frames[serial]
        for serial, slot in zip(self._slot_serials, self.camera_matrix.slots):
            slot.serial = serial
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
                action_hint = "六路相机连接名额已占用，请先断开一路"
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
                    live = cached is not None and now - cached[1] < 2.0
                    slot.preview.set_image(cached[0] if live else None,
                                           "等待画面" if cached is None else "画面中断")
                    slot.set_state(
                        "采集中" if live else "等待画面" if cached is None else "画面中断",
                        f"{cached[2]} × {cached[3]} · 实时画面" if live else
                        "已连接 · 等待首帧" if cached is None else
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

    def set_sensor_state(self, key, value, detail, state="neutral"):
        """Non-camera status belongs to the shell's existing top-right chips."""
        if key == "camera":
            self._camera_sensor_state = (value, detail, state)
            self.camera_matrix.set_state(value, detail, state)
            self._refresh_camera_slots()

    def set_activity(self, message, state=None):
        """The shell footer and shared log own the latest-activity display."""
        # Tooltips propagate to children that have no tooltip of their own.
        # A radar log must never become the camera workbench's help text.
        self.header.setToolTip("")
