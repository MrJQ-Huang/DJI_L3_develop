"""The AirGround workbench, using immutable worker snapshots only."""

from datetime import datetime
import os
from pathlib import Path

import numpy as np
from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QImage, QPainter, QPen
from PyQt5.QtWidgets import (
    QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog, QGridLayout, QHBoxLayout, QHeaderView,
    QLabel, QLineEdit, QProgressBar, QPushButton, QScrollArea, QSizePolicy, QSpinBox, QSplitter, QTabWidget,
    QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget,
)

from calibration_system.ui.components import Panel, StatusChip, ViewportLayout
from .gl_map_view import BACKGROUND, MapViewport
from .object_fusion import BOX_EDGES, COLORS, CO_OBSERVED, LABELS, UAV_BLIND_SPOT, VEHICLE_ONLY
from .recorder import ReplayUavClient
from .runtime import FusionRuntime
from .uav_client import SshOptions, UavStreamClient
from .vehicle_inputs import CAMERAS, VehicleObservationCollector
from .xsim_service import XsimLiveService


ROOT = Path(__file__).resolve().parents[2]
STATES = {
    'WAITING': '等待车端基准图', 'SEARCHING': '全局搜索中', 'LOCKED': '配准锁定',
    'RELOCALIZING': '重新定位', 'DEGRADED': '位姿不可用',
}
CLASSES = {'person': '行人', 'vehicle': '车辆', 'cyclist': '骑行者'}


def _default_uav_host():
    env_host = os.environ.get('AIR_GROUND_UAV_HOST', '').strip()
    if env_host:
        return env_host
    if (Path.home() / '.ssh/air-ground-jq/uav_known_hosts').is_file():
        return '192.168.5.71'
    return '192.168.1.11'


class CameraView(QWidget):
    def __init__(self, title):
        super().__init__()
        self.title = title
        self.frame = None
        self._source = None
        self.rectangles = ()
        self.projections = ()
        self.hud = ''
        self.setMinimumSize(130, 75)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def set_view(self, frame, rectangles=(), projections=(), hud=''):
        if frame is not self._source:
            self._source = frame
            self.frame = None
            if isinstance(frame, np.ndarray) and frame.ndim == 3 and frame.shape[-1] == 3:
                pixels = np.ascontiguousarray(frame)
                height, width = pixels.shape[:2]
                self.frame = QImage(pixels.tobytes(), width, height, width * 3, QImage.Format_BGR888).copy()
        self.rectangles = rectangles
        self.projections = projections
        self.hud = hud
        self.update()

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), BACKGROUND)
        if self.frame is None:
            painter.setPen(QColor('#a6b9ce'))
            painter.drawText(self.rect(), Qt.AlignCenter, self.title)
            return
        ratio = min(self.width() / self.frame.width(), self.height() / self.frame.height())
        w, h = self.frame.width() * ratio, self.frame.height() * ratio
        offset = (self.width() - w) / 2, (self.height() - h) / 2
        painter.drawImage(QRectF(*offset, w, h), self.frame)
        painter.setClipRect(QRectF(*offset, w, h))

        def pixel(x, y):
            return QPointF(x * ratio + offset[0], y * ratio + offset[1])

        for bbox, label, color, bold in self.rectangles:
            painter.setPen(QPen(QColor(color), 3 if bold else 1.6))
            rectangle = QRectF(pixel(*bbox[:2]), pixel(*bbox[2:4]))
            painter.drawRect(rectangle)
            painter.drawText(rectangle.topLeft() + QPointF(0, -3), label)
        for _, vertices, bbox, color, label, bold in self.projections:
            painter.setPen(QPen(QColor(color), 3 if bold else 1.8, Qt.DashLine))
            for a, b in BOX_EDGES:
                painter.drawLine(pixel(*vertices[a]), pixel(*vertices[b]))
            painter.drawText(pixel(*bbox[:2]) + QPointF(0, -4), label)
        if self.hud:
            painter.fillRect(QRectF(offset[0], offset[1], w, 22), QColor(12, 24, 38, 175))
            painter.setPen(QColor('#e1edf9'))
            painter.drawText(QPointF(offset[0] + 7, offset[1] + 16), self.hud)


class AirGroundPage(QWidget):
    state_changed = pyqtSignal(str, str)
    layout_requested = pyqtSignal(bool)
    vehicle_requested = pyqtSignal(str)
    perception_requested = pyqtSignal()
    vehicle_cloud_toggled = pyqtSignal(bool)
    camera_stream_requested = pyqtSignal(str, bool)
    yolo_detection_requested = pyqtSignal(str, bool)

    def __init__(self, runtime_dir, session_path=None, prediction_path=None, bev_path=None,
                 parent=None, runtime=None, raw_frame=None):
        super().__init__(parent)
        self.setObjectName('airGroundPage')
        self._runtime_dir = Path(runtime_dir)
        self.runtime = runtime or FusionRuntime(VehicleObservationCollector(
            runtime_dir, session_path, prediction_path=prediction_path, bev_path=bev_path))
        self.xsim_service = XsimLiveService(self._runtime_dir)
        self.client_factory = UavStreamClient
        self.raw_frame = raw_frame
        self.selected = None
        self.saved_snapshot = None
        self._recording = False
        self._closed = False
        self._drawer_before_demo = True
        self._syncing_cloud_toggle = False
        self._align_tone = None
        self._record_root = ROOT / 'data/air_ground/recordings'
        self._setup()
        self.timer = QTimer(self)
        self.timer.setInterval(80)
        self.timer.timeout.connect(self.refresh)

    def _setup(self):
        layout = ViewportLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(7)
        header = QHBoxLayout()
        self.counts = {}
        for key, title in (('total', '全局目标'), (VEHICLE_ONLY, 'CAR 车端识别'),
                           (CO_OBSERVED, 'CAR+UAV 共视'), (UAV_BLIND_SPOT, 'UAV 机载识别')):
            chip = StatusChip(title, '0', self)
            chip.setMinimumWidth(75)
            self.counts[key] = chip
            header.addWidget(chip)
        self.presentation = QPushButton('演示视图')
        self.presentation.setCheckable(True)
        self.presentation.toggled.connect(self._presentation_changed)
        header.addStretch(1)
        header.addWidget(self.presentation)
        layout.addLayout(header)
        split = QSplitter(Qt.Horizontal)
        split.setChildrenCollapsible(False)
        left = Panel(split)
        left_layout = QVBoxLayout(left)
        left_layout.setContentsMargins(7, 6, 7, 7)
        left_layout.setSpacing(5)
        controls = QGridLayout()
        controls.setHorizontalSpacing(5)
        self.map_view = MapViewport()
        self.map_view.setMinimumSize(160, 145)
        self.view_choice = QComboBox()
        self.view_choice.addItems(['全局俯视', '车后视角', '跟随无人机'])
        self.view_choice.setCurrentIndex(1)
        self.view_choice.currentTextChanged.connect(self.map_view.preset)
        self.colors = QComboBox()
        self.colors.addItems(['补盲来源', '高度', '反射率'])
        self.colors.currentTextChanged.connect(self.map_view.color_mode)
        self.car_cloud_check = QCheckBox('车端点云')
        self.car_cloud_check.setChecked(True)
        self.car_cloud_check.setToolTip('实时开启或暂停车端 AT128 点云流显示与接入')
        self.car_cloud_check.toggled.connect(self._set_vehicle_cloud)
        self.cut = QCheckBox('隐藏天花板')
        self.ceiling = self._spin(.5, 12, .1, 2.15)
        self.ceiling.setSuffix(' m')
        self.ceiling.setEnabled(False)
        self.cut.toggled.connect(self._ceiling)
        self.ceiling.valueChanged.connect(self._ceiling)
        self.clear_map = QPushButton('清空 UAV 体素')
        self.clear_map.clicked.connect(lambda: self.runtime.command('clear'))
        for col, control in enumerate((self.view_choice, self.colors, self.car_cloud_check,
                                       self.cut, self.ceiling, self.clear_map)):
            controls.addWidget(control, 0, col)
        left_layout.addLayout(controls)

        filter_bar = QHBoxLayout()
        filter_bar.setSpacing(6)
        self.role_checks = {}
        for role, label in ((VEHICLE_ONLY, 'CAR(蓝)'), (UAV_BLIND_SPOT, 'UAV(橙)'), (CO_OBSERVED, '共视(绿)')):
            cb = QCheckBox(label)
            cb.setChecked(True)
            cb.toggled.connect(self._update_role_filters)
            self.role_checks[role] = cb
            filter_bar.addWidget(cb)
        self.raw_pair_check = QCheckBox('共视双框')
        self.raw_pair_check.setChecked(True)
        self.raw_pair_check.setToolTip('共视目标同时叠加 CAR 蓝色虚线原始框与 UAV 橙色虚线原始框')
        self.raw_pair_check.toggled.connect(self._update_role_filters)
        filter_bar.addWidget(self.raw_pair_check)
        filter_bar.addStretch(1)
        left_layout.addLayout(filter_bar)
        left_layout.addWidget(self.map_view, 1)

        right = Panel(split)
        right_layout = QVBoxLayout(right)
        right_layout.setContentsMargins(6, 6, 6, 6)
        header = QHBoxLayout()
        header.addWidget(QLabel('车端可见光'))
        header.addStretch(1)
        self.camera_choice = QComboBox()
        self.camera_choice.addItems(CAMERAS)
        self.camera_choice.currentTextChanged.connect(self._camera_selected)
        header.addWidget(self.camera_choice)
        right_layout.addLayout(header)
        self.vehicle_view = CameraView('车端相机未开启（可在下方“设备”中手动开启）')
        self.uav_view = CameraView('等待连接 UAV D435i')
        right_layout.addWidget(self.vehicle_view, 1)
        right_layout.addWidget(QLabel('UAV D435i'))
        right_layout.addWidget(self.uav_view, 1)
        split.setStretchFactor(0, 65)
        split.setStretchFactor(1, 35)
        layout.addWidget(split, 1)
        toggle = QHBoxLayout()
        toggle.setSpacing(7)
        self.align_bar = QProgressBar()
        self.align_bar.setObjectName('airGroundAlignBar')
        self.align_bar.setRange(0, 100)
        self.align_bar.setValue(0)
        self.align_bar.setFixedWidth(152)
        self.align_bar.setFixedHeight(18)
        self.align_bar.setTextVisible(True)
        self.align_bar.setVisible(False)
        toggle.addWidget(self.align_bar)
        self.status = QLabel('等待车端基准图')
        self.status.setWordWrap(False)
        self.status.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        toggle.addWidget(self.status, 1)
        self.drawer_button = QPushButton('设备、配准与目标')
        self.drawer_button.setCheckable(True)
        self.drawer_button.setChecked(True)
        toggle.addWidget(self.drawer_button)
        layout.addLayout(toggle)
        self.tabs = QTabWidget()
        self.tabs.setMaximumHeight(232)
        self.tabs.setVisible(True)
        self.drawer_button.toggled.connect(self.tabs.setVisible)
        layout.addWidget(self.tabs)
        self._devices()
        self._registration()
        self._tracks()

    def _presentation_changed(self, enabled):
        if enabled:
            self._drawer_before_demo = self.drawer_button.isChecked()
        self.drawer_button.setChecked(False if enabled else self._drawer_before_demo)
        self.drawer_button.setEnabled(not enabled)
        self.layout_requested.emit(enabled)

    @staticmethod
    def _spin(low, high, step, value):
        widget = QDoubleSpinBox()
        widget.setRange(low, high)
        widget.setSingleStep(step)
        widget.setValue(value)
        widget.setKeyboardTracking(False)
        return widget

    def _tab(self, title):
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        body = QWidget()
        box = QVBoxLayout(body)
        box.setContentsMargins(7, 5, 7, 5)
        scroll.setWidget(body)
        self.tabs.addTab(scroll, title)
        return box

    def _devices(self):
        box = self._tab('设备')

        # Row 1: Vehicle interactive stream & perception controls (only point cloud ON by default)
        car_row = QHBoxLayout()
        self.car_cloud_button = QPushButton('车端点云流: 开启')
        self.car_cloud_button.setCheckable(True)
        self.car_cloud_button.setChecked(True)
        self.car_cloud_button.toggled.connect(self._set_vehicle_cloud)

        self.xsim_toggle = QPushButton('启动车端3D检测')
        self.xsim_toggle.setCheckable(True)
        self.xsim_toggle.setToolTip('开启/停止 AT128 XSIM PointPillars (FP16) 实时 3D 目标检测')
        self.xsim_toggle.toggled.connect(self._toggle_xsim)

        self.xsim_range = self._spin(4., 75., 1., 14.)
        self.xsim_range.setSuffix(' m')
        self.xsim_range.setToolTip('车端 XSIM 前向检测最大距离（室内建议 10~15m，室外可调至 30~75m）')
        self.xsim_range.valueChanged.connect(lambda value: self.xsim_service.set_range(value))

        self.car_threshold = self._spin(.15, .90, .02, .35)
        self.car_threshold.setToolTip('车端 3D 点云与可见光检测置信度门限')
        self.car_threshold.valueChanged.connect(self._sync_vehicle_filters)

        self.car_cam_toggle = QPushButton('开启车端相机')
        self.car_cam_toggle.setCheckable(True)
        self.car_cam_toggle.toggled.connect(self._toggle_vehicle_camera)

        self.car_yolo_toggle = QPushButton('启动车端YOLO')
        self.car_yolo_toggle.setCheckable(True)
        self.car_yolo_toggle.setToolTip('开启当前车端相机 YOLOv8m + AT128 测距检测')
        self.car_yolo_toggle.toggled.connect(self._toggle_vehicle_yolo)

        for item in (self.car_cloud_button, self.xsim_toggle, QLabel('范围'), self.xsim_range,
                     QLabel('车阈值'), self.car_threshold, self.car_cam_toggle, self.car_yolo_toggle):
            car_row.addWidget(item)
        box.addLayout(car_row)

        # Row 2: Vehicle category filter + hardware link / offline XSIM subscription
        car_sub_row = QHBoxLayout()
        car_sub_row.addWidget(QLabel('车端类别:'))
        self.cat_checks = {}
        for key, label in (('person', '行人'), ('vehicle', '车辆'), ('cyclist', '骑行者')):
            cb = QCheckBox(label)
            cb.setChecked(True)
            cb.toggled.connect(self._sync_vehicle_filters)
            self.cat_checks[key] = cb
            car_sub_row.addWidget(cb)
        sensor = QPushButton('启停已有 AT128 链路')
        sensor.clicked.connect(lambda: self.vehicle_requested.emit('AT128'))
        xsim = QPushButton('订阅 XSIM 结果')
        xsim.clicked.connect(self._choose_xsim)
        self.device_state = QLabel('等待传感器')
        self.device_state.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        car_sub_row.addWidget(sensor)
        car_sub_row.addWidget(xsim)
        car_sub_row.addWidget(self.device_state, 1)
        box.addLayout(car_sub_row)

        # Row 3: UAV link (manual connect)
        row = QHBoxLayout()
        self.host = QLineEdit(_default_uav_host())
        self.host.setPlaceholderText('UAV IP')
        switch_ip = QPushButton('切WiFi/直连')
        switch_ip.setToolTip('在 192.168.5.71 (Wi-Fi) 与 192.168.1.11 (无线接收网口直连) 间一键切换')
        switch_ip.clicked.connect(self._toggle_uav_ip)
        self.port = QSpinBox()
        self.port.setRange(1, 65535)
        self.port.setValue(22)
        self.user = QLineEdit('amov')
        self.user.setMaximumWidth(85)
        self.key = QLineEdit(os.environ.get('AIR_GROUND_SSH_KEY', SshOptions.key_path))
        self.key.setPlaceholderText('SSH 私钥路径')
        choose = QPushButton('选密钥')
        choose.clicked.connect(self._choose_key)
        self.connect_button = QPushButton('连接飞机')
        self.disconnect_button = QPushButton('断开')
        self.connect_button.clicked.connect(self.connect_uav)
        self.disconnect_button.clicked.connect(lambda: self.runtime.command('disconnect'))
        for item in (self.host, switch_ip, self.port, self.user, self.key,
                     choose, self.connect_button, self.disconnect_button):
            row.addWidget(item)
        box.addLayout(row)

        # Row 4: UAV airborne perception (manual start after connecting)
        row = QHBoxLayout()
        self.start = QPushButton('启动机载感知')
        self.stop = QPushButton('停止机载感知')
        self.model = QComboBox()
        self.model.addItem('CenterPoint', 'centerpoint')
        self.model.addItem('PointPillars', 'pointpillars')
        self.threshold = self._spin(.10, .80, .02, .35)
        self.rgb_threshold = self._spin(.15, .85, .02, .40)
        self.start.clicked.connect(self._start_uav_perception)
        self.stop.clicked.connect(lambda: self.runtime.command('uav', 'stop'))
        self.model.currentIndexChanged.connect(lambda: self.runtime.command(
            'uav', {'cmd': 'set_config', 'lidar_backend': self.model.currentData()}))
        self.threshold.valueChanged.connect(lambda value: self.runtime.command(
            'uav', {'cmd': 'set_config', 'lidar_conf': value}))
        self.rgb_threshold.valueChanged.connect(lambda value: self.runtime.command(
            'uav', {'cmd': 'set_config', 'rgb_conf': value}))
        for item in (self.start, self.stop, self.model, QLabel('机点云阈值'), self.threshold,
                     QLabel('机可见光阈值'), self.rgb_threshold):
            row.addWidget(item)
        box.addLayout(row)
        box.addStretch()

    def set_runtime_dir(self, runtime_dir):
        path = Path(runtime_dir)
        if path != self._runtime_dir:
            was_active = self.xsim_service.active
            self.xsim_service.stop()
            self._runtime_dir = path
            self.xsim_service = XsimLiveService(path)
            if was_active:
                self.xsim_service.start(xmax=self.xsim_range.value())
        self.runtime.command('runtime', path)

    def _start_uav_perception(self):
        self.runtime.command('uav', {
            'cmd': 'set_config',
            'lidar_backend': self.model.currentData(),
            'lidar_conf': self.threshold.value(),
            'rgb_conf': self.rgb_threshold.value(),
        })
        self.runtime.command('uav', 'start')

    def _toggle_uav_ip(self):
        current = self.host.text().strip()
        self.host.setText('192.168.1.11' if current == '192.168.5.71' else '192.168.5.71')

    def _camera_selected(self, camera):
        self.runtime.command('camera', camera)
        if self.car_cam_toggle.isChecked():
            self.camera_stream_requested.emit(camera, True)

    def _set_vehicle_cloud(self, enabled):
        if self._syncing_cloud_toggle:
            return
        self._syncing_cloud_toggle = True
        try:
            self.car_cloud_check.setChecked(enabled)
            self.car_cloud_button.setChecked(enabled)
            self.car_cloud_button.setText('车端点云流: 开启' if enabled else '车端点云流: 已关')
        finally:
            self._syncing_cloud_toggle = False
        self.runtime.command('vehicle_cloud', enabled)
        self.vehicle_cloud_toggled.emit(enabled)

    def _toggle_xsim(self, enabled):
        if enabled:
            self.runtime.command('xsim', None)
            self._sync_vehicle_filters()
            started = self.xsim_service.start(xmax=self.xsim_range.value())
            if not started:
                previous = self.xsim_toggle.blockSignals(True)
                self.xsim_toggle.setChecked(False)
                self.xsim_toggle.blockSignals(previous)
            self.xsim_toggle.setText('停止车端3D检测' if started else '启动车端3D检测')
        else:
            self.xsim_service.stop()
            self.xsim_toggle.setText('启动车端3D检测')

    def _toggle_vehicle_camera(self, enabled):
        self.car_cam_toggle.setText('关闭车端相机' if enabled else '开启车端相机')
        self.camera_stream_requested.emit(self.camera_choice.currentText(), enabled)

    def _toggle_vehicle_yolo(self, enabled):
        if enabled and not self.car_cam_toggle.isChecked():
            self.car_cam_toggle.setChecked(True)
        self._sync_vehicle_filters()
        self.car_yolo_toggle.setText('停止车端YOLO' if enabled else '启动车端YOLO')
        self.yolo_detection_requested.emit(self.camera_choice.currentText(), enabled)

    def _sync_vehicle_filters(self):
        categories = [key for key, cb in self.cat_checks.items() if cb.isChecked()]
        conf = self.car_threshold.value()
        self.runtime.command('vehicle_filter', {
            'lidar_conf': conf,
            'vision_conf': conf,
            'categories': categories,
        })

    def _update_role_filters(self):
        roles = [role for role, cb in self.role_checks.items() if cb.isChecked()]
        self.map_view.set_role_filter(roles, self.raw_pair_check.isChecked())

    def _registration(self):
        box = self._tab('配准与回放')
        row = QHBoxLayout()
        for label, command in (('自动全局配准', 'auto'), ('重绘补盲地图', 'clear')):
            button = QPushButton(label)
            button.clicked.connect(lambda _checked, value=command: self.runtime.command(value))
            row.addWidget(button)
        self.coarse_lock = QPushButton('车前同向快锁')
        self.coarse_lock.clicked.connect(self._coarse_lock)
        row.insertWidget(1, self.coarse_lock)
        box.addLayout(row)
        row = QHBoxLayout()
        self.adjust = tuple(self._spin(-20, 20, .1, 0) for _ in range(3)) + (self._spin(-180, 180, 1, 0),)
        for name, spin in zip(('Δx m', 'Δy m', 'Δz m', 'Δyaw °'), self.adjust):
            row.addWidget(QLabel(name))
            row.addWidget(spin)
        self.apply_adjustment = QPushButton('应用微调')
        self.apply_adjustment.clicked.connect(self._apply_adjustment)
        row.addWidget(self.apply_adjustment)
        box.addLayout(row)
        self.force_lock = QCheckBox('强制锁定手动位姿')
        self.force_lock.setToolTip('快锁或微调时固定用户给定的位姿，跳过几何准入和自动纠偏')
        box.addWidget(self.force_lock)
        legacy = QCheckBox('旧协议静止台架测试')
        legacy.setToolTip('仅用于确实静止且无里程计的旧版机载数据；运动实验保持关闭')
        legacy.toggled.connect(lambda checked: self.runtime.command('stationary', checked))
        box.addWidget(legacy)
        row = QHBoxLayout()
        self.record = QPushButton('开始录制')
        replay = QPushButton('离线回放')
        self.record.clicked.connect(self._record)
        replay.clicked.connect(self._replay)
        row.addWidget(self.record)
        row.addWidget(replay)
        self.record_status = QLabel()
        row.addWidget(self.record_status, 1)
        box.addLayout(row)
        box.addStretch()

    def _coarse_lock(self):
        self.runtime.command('coarse', self.force_lock.isChecked())

    def _apply_adjustment(self):
        for spin in self.adjust:
            spin.interpretText()
        delta = tuple(spin.value() for spin in self.adjust)
        self.runtime.command('adjust', (delta, self.force_lock.isChecked()))
        for spin in self.adjust:
            spin.setValue(0.)

    def _tracks(self):
        self.track_table = QTableWidget(0, 8)
        self.track_table.setObjectName('airGroundTargets')
        self.track_table.setHorizontalHeaderLabels(('ID', '识别来源', '类别', '车 / 机模态', '距离 m', '方位 °', '速度 m/s', '置信度'))
        self.track_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.track_table.setSelectionBehavior(QTableWidget.SelectRows)
        self.track_table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.track_table.verticalHeader().hide()
        self.track_table.cellClicked.connect(self._select)
        self.tabs.addTab(self.track_table, '目标态势')

    def _select(self, row, _column):
        item = self.track_table.item(row, 0)
        self.selected = item.data(Qt.UserRole) if item else None
        if self.saved_snapshot:
            self.present(self.saved_snapshot)

    def _choose_xsim(self):
        path, _ = QFileDialog.getOpenFileName(self, '现有 XSIM 结果', str(ROOT / 'data'), 'JSONL (*.jsonl)')
        if path:
            if self.xsim_toggle.isChecked():
                self.xsim_toggle.setChecked(False)
            self.runtime.command('xsim', path)

    def _choose_key(self):
        path, _ = QFileDialog.getOpenFileName(self, 'SSH 私钥', str(Path.home() / '.ssh'))
        if path:
            self.key.setText(path)

    def _record(self):
        if self._recording:
            self.runtime.command('record', None)
            self.record.setText('开始录制')
            self._recording = False
            return
        directory = self._record_root / datetime.now().strftime('%Y%m%d-%H%M%S-%f')
        self.runtime.command('record', directory)
        self.record_status.setText(directory.name)
        self.record.setText('停止录制')
        self._recording = True

    def _replay(self):
        directory = QFileDialog.getExistingDirectory(self, '空地录制目录', str(self._record_root))
        if directory:
            self.runtime.command('connect', ReplayUavClient(directory))

    def _ceiling(self):
        active = self.cut.isChecked()
        self.ceiling.setEnabled(active)
        self.runtime.command('ceiling', self.ceiling.value() if active else None)

    def connect_uav(self):
        options = SshOptions(self.host.text().strip(), self.port.value(), self.user.text().strip(),
                             self.key.text().strip(),
                             os.environ.get('AIR_GROUND_KNOWN_HOSTS', SshOptions.known_hosts))
        self.runtime.command('connect', self.client_factory(options))

    def showEvent(self, event):
        super().showEvent(event)
        if not self._closed:
            self.runtime.start()
            self.timer.start()

    def hideEvent(self, event):
        self.timer.stop()
        super().hideEvent(event)

    def refresh(self):
        snapshot = self.runtime.latest.read()
        if snapshot is not None:
            if snapshot is not self.saved_snapshot or self.xsim_toggle.isChecked():
                self.present(snapshot)

    def _update_align_bar(self, snapshot):
        progress = getattr(snapshot, 'progress', None)
        uav_state = snapshot.uav.state
        show = progress is not None and (progress.active or uav_state in ('connecting', 'connected', 'error'))
        self.align_bar.setVisible(show)
        if not show:
            return
        tone = progress.tone
        if tone != self._align_tone:
            self._align_tone = tone
            palette = {
                'locked': ('#2ee59d', '#199a64'),
                'warn': ('#ff922b', '#c96a12'),
                'working': ('#2ea8ff', '#1b72c2'),
            }
            border, chunk = palette.get(tone, ('#557799', '#395775'))
            self.align_bar.setStyleSheet(
                f'QProgressBar {{ background:#0d1a2a; color:#eaf4ff; border:1px solid {border}; '
                f'border-radius:4px; text-align:center; font-size:11px; font-weight:600; }}'
                f'QProgressBar::chunk {{ background:{chunk}; border-radius:3px; }}'
            )
        pct = int(np.clip(progress.percent, 0, 100))
        self.align_bar.setValue(pct)
        if snapshot.registration_state == 'LOCKED' and uav_state == 'connected':
            self.align_bar.setFormat('已对齐 100%')
        elif progress.step_index > 0:
            self.align_bar.setFormat(f'对齐 {progress.step_index}/{progress.total_steps} · {pct}%')
        else:
            self.align_bar.setFormat(f'基准图 {pct}%')
        self.align_bar.setToolTip('\n'.join(filter(None, (progress.title, progress.detail))))

    def present(self, snapshot):
        self.saved_snapshot = snapshot
        self.map_view.update_scene(snapshot, self.selected)
        self._update_align_bar(snapshot)
        counts = {name: 0 for name in LABELS}
        for target in snapshot.targets:
            counts[target.role] += 1
        for name, chip in self.counts.items():
            chip.set_state(str(len(snapshot.targets) if name == 'total' else counts[name]))
        progress = getattr(snapshot, 'progress', None)
        status = STATES.get(snapshot.registration_state, snapshot.registration_state)
        if snapshot.alignment is not None:
            if snapshot.alignment.mode == 'forced':
                status = '手动位姿强制锁定 · 跳过几何校验'
            else:
                if snapshot.alignment.mode == 'guided':
                    status = '手动引导锁定'
                status += f' · 残差 {snapshot.alignment.residual_m * 100:.1f} cm · 内点 {snapshot.alignment.inlier_ratio:.0%}'
        elif progress is not None and progress.active and snapshot.registration_state != 'LOCKED':
            status = ' · '.join(filter(None, (progress.title, progress.detail)))
        self.status.setText(' · '.join(filter(None, (status, snapshot.diagnostic, snapshot.uav.message))))

        sources = list(snapshot.vehicle.available)
        if not snapshot.vehicle_cloud_enabled:
            sources.insert(0, '点云流已暂停')
        xsim_running, xsim_note = self.xsim_service.status_summary()
        if self.xsim_toggle.isChecked() and not xsim_running and '异常' in xsim_note:
            previous = self.xsim_toggle.blockSignals(True)
            self.xsim_toggle.setChecked(False)
            self.xsim_toggle.setText('启动车端3D检测')
            self.xsim_toggle.blockSignals(previous)
        if xsim_running or '异常' in xsim_note:
            sources.append(xsim_note)
        self.device_state.setText(' · '.join(sources) or ('点云流已暂停' if not snapshot.vehicle_cloud_enabled else '等待 AT128 完整帧'))
        self.device_state.setToolTip(snapshot.vehicle.diagnostic)

        state = snapshot.uav.state
        connected = state == 'connected'
        self.connect_button.setEnabled(state not in ('connecting', 'connected'))
        self.disconnect_button.setEnabled(state in ('connecting', 'connected'))
        for widget in (self.start, self.stop, self.model, self.threshold, self.rgb_threshold):
            widget.setEnabled(connected)
        statuses = snapshot.uav.statuses or {}
        models = all(statuses.get(name, {}).get('state') == 'running' for name in ('rgb', 'lidar'))
        locked = connected and snapshot.registration_state == 'LOCKED'
        self.state_changed.emit(('配准锁定 · 双模型' if models else '配准锁定 · 预览') if locked
                                else '预览中' if connected else '连接中' if state == 'connecting'
                                else '连接失败' if state == 'error' else '未连接',
                                'ok' if connected else 'warn' if state == 'error' else 'neutral')
        self._show_targets(snapshot)
        self._show_cameras(snapshot)

    def _show_targets(self, snapshot):
        self.track_table.setRowCount(len(snapshot.targets))
        for row, target in enumerate(snapshot.targets):
            modes = ' / '.join(x.modality if x else '—' for x in (target.vehicle, target.uav))
            values = (str(target.identity), LABELS[target.role], CLASSES.get(target.category, target.category), modes,
                      f'{target.distance_m:.2f}', f'{target.bearing_deg:.1f}', f'{target.speed_mps:.2f}',
                      f'{target.confidence:.2f}')
            for col, value in enumerate(values):
                item = self.track_table.item(row, col)
                if item is None:
                    item = QTableWidgetItem()
                    self.track_table.setItem(row, col, item)
                item.setText(value)
                item.setData(Qt.UserRole, target.identity)
                if col == 1:
                    item.setForeground(QColor(COLORS[target.role]))
            if target.identity == self.selected:
                self.track_table.selectRow(row)

    def _show_cameras(self, snapshot):
        vehicle = snapshot.vehicle
        camera = self.camera_choice.currentText()
        selected_camera = vehicle.camera == camera
        raw = vehicle.image if selected_camera else None
        serial = vehicle.image_serial if raw is not None else None
        if raw is None and self.raw_frame:
            raw = self.raw_frame(camera)
            if isinstance(raw, tuple):
                raw, serial = raw
        exchange_image = raw is not None and raw is vehicle.image and selected_camera
        calibrated_image = (selected_camera and isinstance(raw, np.ndarray)
                            and raw.shape[1::-1] == vehicle.projection_size
                            and (serial is None or vehicle.camera_serial in (None, serial)))
        rectangles = [(bbox, f'[CAR] {label} {distance:.1f} m' if distance is not None else f'[CAR] {label}',
                       COLORS[VEHICLE_ONLY], False) for bbox, label, distance, _ in vehicle.detections if exchange_image]

        def _proj_label(identity, role, distance):
            if role == UAV_BLIND_SPOT:
                return f'[UAV] #{identity} UAV 透视补盲 {distance:.1f} m'
            if role == CO_OBSERVED:
                return f'[CAR+UAV] #{identity} 空地共视 {distance:.1f} m'
            return f'[CAR] #{identity} 车端3D {distance:.1f} m'

        projected = [(identity, *value, COLORS[role], _proj_label(identity, role, distance),
                      identity == self.selected) for identity, role, distance, value in snapshot.vehicle_projections
                     if calibrated_image]
        for target in snapshot.targets:
            if (target.identity == self.selected and target.vehicle and target.vehicle.camera == vehicle.camera
                    and target.vehicle.bbox and exchange_image):
                rectangles.append((target.vehicle.bbox, f'[CAR] #{target.identity}', '#fff4cf', True))
        self.vehicle_view.set_view(raw, rectangles, projected)
        uav = snapshot.uav
        rgb = uav.rgb if uav.state == 'connected' else None
        cloud = uav.cloud if uav.state == 'connected' else None
        boxes = [(row[:4], f'[UAV] person {row[4]:.2f}', COLORS[UAV_BLIND_SPOT], False)
                 for row in rgb.metadata.get('boxes_2d', ())] if rgb else []
        uav_projections = []
        for source_id, shape in snapshot.uav_projections:
            selected = any(target.identity == self.selected and target.uav
                           and target.uav.source_id == source_id for target in snapshot.targets)
            uav_projections.append((source_id, *shape, '#fff4cf' if selected else COLORS[UAV_BLIND_SPOT],
                                    f'[UAV] 机载3D #{source_id}', selected))
        for target in snapshot.targets:
            if target.identity == self.selected and target.uav and target.uav.bbox:
                boxes.append((target.uav.bbox, f'[UAV] #{target.identity}', '#fff4cf', True))
        pose = cloud.metadata.get('pose', {}) if cloud else {}
        hud = (f'离地 {pose["uav_height_m"]:.2f} m  横滚 {pose["roll_deg"]:.1f}°  俯仰 {pose["pitch_deg"]:.1f}°'
               if pose else '')
        self.uav_view.set_view(rgb.value if rgb else None, boxes, uav_projections, hud)

    def shutdown(self):
        if not self._closed:
            self.timer.stop()
            self._closed = True
            self.xsim_service.stop()
            self.runtime.close()

    def closeEvent(self, event):
        self.shutdown()
        super().closeEvent(event)
