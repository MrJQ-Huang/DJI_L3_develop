"""The AirGround workbench, using immutable worker snapshots only."""

from datetime import datetime
import os
from pathlib import Path

import numpy as np
from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QImage, QPainter, QPen
from PyQt5.QtWidgets import (
    QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog, QGridLayout, QHBoxLayout, QHeaderView,
    QLabel, QLineEdit, QPushButton, QScrollArea, QSizePolicy, QSpinBox, QSplitter, QTabWidget,
    QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget,
)

from calibration_system.ui.components import Panel, StatusChip, ViewportLayout
from .gl_map_view import BACKGROUND, MapViewport
from .object_fusion import BOX_EDGES, COLORS, CO_OBSERVED, LABELS, UAV_BLIND_SPOT, VEHICLE_ONLY
from .recorder import ReplayUavClient
from .runtime import FusionRuntime
from .uav_client import SshOptions, UavStreamClient
from .vehicle_inputs import CAMERAS, VehicleObservationCollector


ROOT = Path(__file__).resolve().parents[2]
STATES = {
    'WAITING': '等待车端基准图', 'SEARCHING': '全局搜索中', 'LOCKED': '配准锁定',
    'RELOCALIZING': '重新定位', 'DEGRADED': '位姿不可用',
}
CLASSES = {'person': '行人', 'vehicle': '车辆', 'cyclist': '骑行者'}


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
                self.frame = QImage(pixels.tobytes(), width, height, width*3, QImage.Format_BGR888).copy()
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
        ratio = min(self.width()/self.frame.width(), self.height()/self.frame.height())
        w, h = self.frame.width()*ratio, self.frame.height()*ratio
        offset = (self.width()-w)/2, (self.height()-h)/2
        painter.drawImage(QRectF(*offset, w, h), self.frame)
        painter.setClipRect(QRectF(*offset, w, h))
        def pixel(x, y):
            return QPointF(x*ratio+offset[0], y*ratio+offset[1])
        for bbox, label, color, bold in self.rectangles:
            painter.setPen(QPen(QColor(color), 3 if bold else 1.4))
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
            painter.drawText(QPointF(offset[0]+7, offset[1]+16), self.hud)


class AirGroundPage(QWidget):
    state_changed = pyqtSignal(str, str)
    layout_requested = pyqtSignal(bool)
    vehicle_requested = pyqtSignal(str)
    perception_requested = pyqtSignal()

    def __init__(self, runtime_dir, session_path=None, prediction_path=None, bev_path=None,
                 parent=None, runtime=None, raw_frame=None):
        super().__init__(parent)
        self.setObjectName('airGroundPage')
        self.runtime = runtime or FusionRuntime(VehicleObservationCollector(
            runtime_dir, session_path, prediction_path=prediction_path, bev_path=bev_path))
        self.client_factory = UavStreamClient
        self.raw_frame = raw_frame
        self.selected = None
        self.saved_snapshot = None
        self._recording = False
        self._closed = False
        self._drawer_before_demo = True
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
        for key, title in (('total', '全局目标'), (VEHICLE_ONLY, '车端自见'), (CO_OBSERVED, '空地共视'),
                           (UAV_BLIND_SPOT, 'UAV 补盲')):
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
        self.cut = QCheckBox('隐藏天花板')
        self.ceiling = self._spin(.5, 12, .1, 2.15)
        self.ceiling.setSuffix(' m')
        self.ceiling.setEnabled(False)
        self.cut.toggled.connect(self._ceiling)
        self.ceiling.valueChanged.connect(self._ceiling)
        self.clear_map = QPushButton('清空 UAV 体素')
        self.clear_map.clicked.connect(lambda: self.runtime.command('clear'))
        for col, control in enumerate((self.view_choice, self.colors, self.cut, self.ceiling, self.clear_map)):
            controls.addWidget(control, 0, col)
        left_layout.addLayout(controls)
        left_layout.addWidget(self.map_view, 1)
        right = Panel(split)
        right_layout = QVBoxLayout(right)
        right_layout.setContentsMargins(6, 6, 6, 6)
        header = QHBoxLayout()
        header.addWidget(QLabel('车端可见光'))
        header.addStretch(1)
        self.camera_choice = QComboBox()
        self.camera_choice.addItems(CAMERAS)
        self.camera_choice.currentTextChanged.connect(lambda camera: self.runtime.command('camera', camera))
        header.addWidget(self.camera_choice)
        right_layout.addLayout(header)
        self.vehicle_view = CameraView('等待车端相机')
        self.uav_view = CameraView('等待 UAV D435i')
        right_layout.addWidget(self.vehicle_view, 1)
        right_layout.addWidget(QLabel('UAV D435i'))
        right_layout.addWidget(self.uav_view, 1)
        split.setStretchFactor(0, 65)
        split.setStretchFactor(1, 35)
        layout.addWidget(split, 1)
        toggle = QHBoxLayout()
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
        self.tabs.setMaximumHeight(223)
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
        row = QHBoxLayout()
        self.host = QLineEdit('192.168.1.11')
        self.host.setPlaceholderText('UAV IP')
        self.port = QSpinBox()
        self.port.setRange(1, 65535)
        self.port.setValue(22)
        self.user = QLineEdit('amov')
        self.user.setMaximumWidth(95)
        self.key = QLineEdit(os.environ.get('AIR_GROUND_SSH_KEY', SshOptions.key_path))
        self.key.setPlaceholderText('SSH 私钥路径')
        choose = QPushButton('选密钥')
        choose.clicked.connect(self._choose_key)
        self.connect_button = QPushButton('连接飞机')
        self.disconnect_button = QPushButton('断开')
        self.connect_button.clicked.connect(self.connect_uav)
        self.disconnect_button.clicked.connect(lambda: self.runtime.command('disconnect'))
        for item in (self.host, self.port, self.user, self.key, choose, self.connect_button, self.disconnect_button):
            row.addWidget(item)
        box.addLayout(row)
        row = QHBoxLayout()
        self.start = QPushButton('启动机载感知')
        self.stop = QPushButton('停止机载感知')
        self.model = QComboBox()
        self.model.addItem('CenterPoint', 'centerpoint')
        self.model.addItem('PointPillars', 'pointpillars')
        self.threshold = self._spin(.1, .8, .02, .28)
        self.rgb_threshold = self._spin(.15, .85, .02, .40)
        self.start.clicked.connect(lambda: self.runtime.command('uav', 'start'))
        self.stop.clicked.connect(lambda: self.runtime.command('uav', 'stop'))
        self.model.currentIndexChanged.connect(lambda: self.runtime.command(
            'uav', {'cmd':'set_config', 'lidar_backend':self.model.currentData()}))
        self.threshold.valueChanged.connect(lambda value: self.runtime.command(
            'uav', {'cmd':'set_config', 'lidar_conf':value}))
        self.rgb_threshold.valueChanged.connect(lambda value: self.runtime.command(
            'uav', {'cmd': 'set_config', 'rgb_conf': value}))
        for item in (self.start, self.stop, self.model, QLabel('点云阈值'), self.threshold,
                     QLabel('可见光阈值'), self.rgb_threshold):
            row.addWidget(item)
        box.addLayout(row)
        row = QHBoxLayout()
        sensor = QPushButton('启停已有 AT128 链路')
        perception = QPushButton('启停已有车端感知')
        sensor.clicked.connect(lambda: self.vehicle_requested.emit('AT128'))
        perception.clicked.connect(self.perception_requested)
        self.device_state = QLabel('等待传感器')
        row.addWidget(sensor)
        row.addWidget(perception)
        xsim = QPushButton('订阅 XSIM 结果')
        xsim.clicked.connect(self._choose_xsim)
        row.addWidget(xsim)
        row.addWidget(self.device_state, 1)
        box.addLayout(row)
        box.addStretch()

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
        self.track_table.setHorizontalHeaderLabels(('ID','协同状态','类别','车 / 机模态','距离 m','方位 °','速度 m/s','置信度'))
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
            self.runtime.command('xsim', path)

    def _choose_key(self):
        path, _ = QFileDialog.getOpenFileName(self, 'SSH 私钥', str(Path.home()/'.ssh'))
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
        if snapshot is not None and snapshot is not self.saved_snapshot:
            self.present(snapshot)

    def present(self, snapshot):
        self.saved_snapshot = snapshot
        self.map_view.update_scene(snapshot, self.selected)
        counts = {name:0 for name in LABELS}
        for target in snapshot.targets:
            counts[target.role] += 1
        for name, chip in self.counts.items():
            chip.set_state(str(len(snapshot.targets) if name == 'total' else counts[name]))
        status = STATES.get(snapshot.registration_state, snapshot.registration_state)
        if snapshot.alignment is not None:
            if snapshot.alignment.mode == 'forced':
                status = '手动位姿强制锁定 · 跳过几何校验'
            else:
                if snapshot.alignment.mode == 'guided':
                    status = '手动引导锁定'
                status += f' · 残差 {snapshot.alignment.residual_m*100:.1f} cm · 内点 {snapshot.alignment.inlier_ratio:.0%}'
        self.status.setText(' · '.join(filter(None, (status, snapshot.diagnostic, snapshot.uav.message))))
        self.device_state.setText(' · '.join(snapshot.vehicle.available) or '等待 AT128 完整帧')
        self.device_state.setToolTip(snapshot.vehicle.diagnostic)
        state = snapshot.uav.state
        connected = state == 'connected'
        self.connect_button.setEnabled(state not in ('connecting','connected'))
        self.disconnect_button.setEnabled(state in ('connecting','connected'))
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
            modes = ' / '.join(x.modality if x else '—' for x in (target.vehicle,target.uav))
            values = (str(target.identity), LABELS[target.role], CLASSES.get(target.category,target.category), modes,
                      f'{target.distance_m:.2f}', f'{target.bearing_deg:.1f}', f'{target.speed_mps:.2f}',
                      f'{target.confidence:.2f}')
            for col, value in enumerate(values):
                item = self.track_table.item(row,col)
                if item is None:
                    item = QTableWidgetItem()
                    self.track_table.setItem(row,col,item)
                item.setText(value)
                item.setData(Qt.UserRole,target.identity)
                if col == 1:
                    item.setForeground(QColor(COLORS[target.role]))
            if target.identity == self.selected:
                self.track_table.selectRow(row)

    def _show_cameras(self,snapshot):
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
        rectangles = [(bbox, f'{label} {distance:.1f} m' if distance is not None else label,
                       '#4da3ff', False) for bbox,label,distance,_ in vehicle.detections if exchange_image]
        projected = [(identity, *value, COLORS[role], f'# {identity} UAV 透视补盲 {distance:.1f} m'
                      if role == UAV_BLIND_SPOT else f'#{identity} 空地共视',
                      identity == self.selected) for identity,role,distance,value in snapshot.vehicle_projections
                     if calibrated_image]
        for target in snapshot.targets:
            if (target.identity == self.selected and target.vehicle and target.vehicle.camera == vehicle.camera
                    and target.vehicle.bbox and exchange_image):
                rectangles.append((target.vehicle.bbox,f'#{target.identity}','#fff4cf',True))
        self.vehicle_view.set_view(raw, rectangles, projected)
        uav = snapshot.uav
        rgb = uav.rgb if uav.state == 'connected' else None
        cloud = uav.cloud if uav.state == 'connected' else None
        boxes = [(row[:4], f'person {row[4]:.2f}', '#3ad97a', False)
                 for row in rgb.metadata.get('boxes_2d', ())] if rgb else []
        uav_projections = []
        for source_id, shape in snapshot.uav_projections:
            selected = any(target.identity == self.selected and target.uav
                           and target.uav.source_id == source_id for target in snapshot.targets)
            uav_projections.append((source_id, *shape, '#fff4cf' if selected else '#7cc4d8',
                                    f'机载 #{source_id}', selected))
        for target in snapshot.targets:
            if target.identity == self.selected and target.uav and target.uav.bbox:
                boxes.append((target.uav.bbox,f'#{target.identity}','#fff4cf',True))
        pose = cloud.metadata.get('pose', {}) if cloud else {}
        hud = (f'离地 {pose["uav_height_m"]:.2f} m  横滚 {pose["roll_deg"]:.1f}°  俯仰 {pose["pitch_deg"]:.1f}°'
               if pose else '')
        self.uav_view.set_view(rgb.value if rgb else None, boxes, uav_projections, hud)

    def shutdown(self):
        if not self._closed:
            self.timer.stop()
            self._closed = True
            self.runtime.close()

    def closeEvent(self, event):
        self.shutdown()
        super().closeEvent(event)
