"""Standalone AT128 / XSIM PointPillars live inspection workbench."""
import argparse
import json
import math
import os
from pathlib import Path
import sys
import time

import numpy as np
from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer, QUrl
from PyQt5.QtGui import QColor, QDesktopServices, QFont, QPen
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QFormLayout, QGroupBox, QHBoxLayout,
    QHeaderView, QLabel, QMainWindow, QPlainTextEdit, QPushButton, QScrollArea,
    QSizePolicy, QSlider, QSplitter, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget)

from calibration_system.integrated_calibration.lidar.view import PointCloudView
from .gui_runtime import (BASE, InferenceWorker, SnapshotWriter, default_precision,
                          driver_port_in_use, timestamp, visible_indices)
from .inputs import CLASSES, rigid_transform
from .visualize import box_corners

COLORS = {1: '#52e0a0', 2: '#ffbf58', 3: '#6eb8ff'}
NAMES = {1: '车辆', 2: '行人', 3: '骑行者'}
EDGES = ((0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7),
         (7, 4), (0, 4), (1, 5), (2, 6), (3, 7))


class DetectionView(PointCloudView):
    CANVAS_COLORS = dict(PointCloudView.CANVAS_COLORS, canvas='#101c2b',
        plot_outline='#29394f', plot_grid='#1c2a3b', plot_grid_major='#304259',
        canvas_title='#e0edf9', canvas_text='#9ab0c8',
        axis_x='#ff7979', axis_y='#64ddaa', axis_z='#7fb5ff')
    PROJECTION_Y = .56

    def __init__(self):
        self.annotations = []
        self.selected = None
        self.banner = '待启动'
        super().__init__()
        self.setMinimumSize(300, 240)
        self.set_source_label('LIVE', 'at128_lidar / model FLU')

    @staticmethod
    def _point_colors(values):
        # Uniform bright neutral points distinguish the three class colors.
        return np.tile(np.array([166, 194, 218, 255], np.uint8), (len(values), 1))

    def _draw_points(self, painter, pixels, intensity):
        if len(pixels):
            self._draw_batch(painter, pixels, intensity)

    def _draw_overlay(self, painter):
        for index, box, label, score in self.annotations:
            projected = self.project(box_corners(box))
            color = QColor('#ffffff' if self.selected == index else COLORS[int(label)])
            painter.setPen(QPen(color, 3 if self.selected == index else 1.7))
            for a, b in EDGES:
                painter.drawLine(QPointF(*projected[a]), QPointF(*projected[b]))
            anchor = projected[np.argmin(projected[:, 1])]
            text = f'{NAMES[int(label)]} {score:.2f}'
            metrics = painter.fontMetrics()
            bounds = QRectF(float(anchor[0]), float(anchor[1])-22, metrics.horizontalAdvance(text)+12, 20)
            painter.fillRect(bounds, QColor('#e6101c2b'))
            painter.drawText(bounds.adjusted(6, 0, -4, 0), Qt.AlignVCenter, text)
        if self.banner:
            rect = QRectF(12, self.height()-56, self.width()-24, 22)
            painter.fillRect(rect, QColor('#d9101c2b'))
            painter.setPen(QColor('#ffcf75' if self._stream_state != 'online' else '#b5c8dc'))
            painter.drawText(rect.adjusted(6, 0, -4, 0), Qt.AlignVCenter,
                             painter.fontMetrics().elidedText(self.banner, Qt.ElideRight, int(rect.width()-12)))

    def top_down(self):
        self.yaw = self.pitch = math.pi/2
        self.pan = QPointF()
        self._fit_to_points()
        self.update()


def number(value, suffix='', digits=1):
    return '—' if value is None else f'{value:.{digits}f}{suffix}'


class Workbench(QMainWindow):
    def __init__(self, container='agps', transform=None, worker_factory=InferenceWorker, precision=None):
        super().__init__()
        self.container = container
        self.transform = rigid_transform(transform)
        self.worker_factory = worker_factory
        self.initial_precision = precision or default_precision()
        self.worker = self.writer = None
        self.frame = None
        self.displayed_sequence = 0
        self.closing = False
        self.last_failure = None
        self.output = None
        self.setWindowTitle('XSIM 实时点云检测 · AT128')
        self.resize(1400, 900)
        self.setMinimumSize(800, 600)
        self._build()
        self.timer = QTimer(self)
        self.timer.setInterval(100)
        self.timer.timeout.connect(self.poll)
        self.timer.start()

    def _build(self):
        root = QWidget()
        self.setCentralWidget(root)
        layout = QVBoxLayout(root)
        layout.setContentsMargins(14, 12, 14, 12)
        heading = QHBoxLayout()
        title = QLabel('XSIM  /  实时点云检测')
        title.setObjectName('title')
        self.state = QLabel('待启动')
        self.state.setObjectName('state')
        self.state.setMaximumWidth(290)
        self.state.setWordWrap(True)
        heading.addWidget(title)
        heading.addStretch()
        heading.addWidget(self.state)
        layout.addLayout(heading)
        self.subtitle = QLabel('AT128  ·  PointPillars / epoch 70  ·  模型坐标：X 前 / Y 左 / Z 上，单位 m')
        self.subtitle.setWordWrap(True)
        layout.addWidget(self.subtitle)
        split = QSplitter(Qt.Horizontal)
        layout.addWidget(split, 1)
        settings = QWidget()
        side = QVBoxLayout(settings)
        side.setContentsMargins(4, 4, 12, 4)
        source_group = QGroupBox('采集与推理')
        source_layout = QVBoxLayout(source_group)
        self.mode = QComboBox()
        self.mode.addItem('启动 AT128 驱动并推理', True)
        self.mode.addItem('订阅已有 AT128 采集', False)
        if driver_port_in_use():
            self.mode.setCurrentIndex(1)
        source_layout.addWidget(self.mode)
        self.coordinate_confirm = QCheckBox('确认坐标：X 前 / Y 左 / Z 上')
        self.coordinate_confirm.setChecked(True)
        self.coordinate_confirm.setToolTip('沿用已提供的 1.8 m 水平安装条件；仍需现场核对左右轴。若不符请使用 --transform。')
        if not np.array_equal(self.transform, np.eye(4)):
            self.coordinate_confirm.setText('使用命令行提供的 model_from_input 矩阵')
            self.coordinate_confirm.setEnabled(False)
        source_layout.addWidget(self.coordinate_confirm)
        self.record = QCheckBox('记录逐帧预测 JSON')
        self.record.setChecked(True)
        self.record.setToolTip('原始点云仅在保存快照时写盘；慢消费者跳过旧帧，不等同于网络丢包。')
        source_layout.addWidget(self.record)
        self.precision = QComboBox()
        for label, mode in [('FP32 · 原始精度基线', 'fp32'),
                            ('TF32 · GPU 加速', 'tf32'),
                            ('FP16 · GPU 混合精度', 'fp16')]:
            self.precision.addItem(label, mode)
        self.precision.setCurrentIndex(self.precision.findData(self.initial_precision))
        self.precision.setToolTip('改变卷积与矩阵计算精度；权重和模型网格不变，FP16 后处理仍为 FP32。停止后可切换。')
        source_layout.addWidget(self.precision)
        region = QLabel('检测：前方 0～10 m，左右各 4 m\n点云显示范围保持不变')
        region.setWordWrap(True)
        source_layout.addWidget(region)
        buttons = QHBoxLayout()
        self.start = QPushButton('▶ 启动')
        self.start.setObjectName('primary')
        self.stop = QPushButton('■ 停止')
        self.stop.setEnabled(False)
        self.start.clicked.connect(self.start_run)
        self.stop.clicked.connect(self.stop_run)
        buttons.addWidget(self.start)
        buttons.addWidget(self.stop)
        source_layout.addLayout(buttons)
        side.addWidget(source_group)
        group = QGroupBox('显示设置')
        form = QFormLayout(group)
        form.setFieldGrowthPolicy(QFormLayout.AllNonFixedFieldsGrow)
        self.threshold = QSlider(Qt.Horizontal)
        self.threshold.setRange(10, 99)
        self.threshold.setValue(10)
        self.threshold_value = QLabel('0.10')
        row = QHBoxLayout()
        row.addWidget(self.threshold, 1)
        row.addWidget(self.threshold_value)
        form.addRow('显示分数', row)
        self.threshold.setToolTip('只筛选当前画面和表格；原生分数 0.1、NMS 0.7 不变，快照保存所有原始预测。')
        self.classes = {}
        for key, name in NAMES.items():
            check = QCheckBox(name+' / '+CLASSES[key])
            check.setChecked(True)
            check.setStyleSheet(f'color: {COLORS[key]}; background: #17283b; border-radius: 4px; padding: 4px;')
            form.addRow('', check)
            self.classes[key] = check
            check.toggled.connect(self.redraw)
        self.cloud_mode = QComboBox()
        self.cloud_mode.addItem('训练视场内点云', 'model')
        self.cloud_mode.addItem('全部有效点（模型坐标）', 'transformed')
        form.addRow('点云范围', self.cloud_mode)
        self.ratio = QComboBox()
        for value in (100, 80, 60, 40, 20):
            self.ratio.addItem(f'{value}%', value)
        form.addRow('显示点数', self.ratio)
        self.ratio.setToolTip('仅对渲染均匀抽样，不影响推理和快照中的完整点云。')
        self.point_size = QSlider(Qt.Horizontal)
        self.point_size.setRange(1, 6)
        self.point_size.setValue(2)
        self.size_value = QLabel('2 px')
        row = QHBoxLayout()
        row.addWidget(self.point_size, 1)
        row.addWidget(self.size_value)
        form.addRow('点大小', row)
        self.pause = QCheckBox('暂停画面（后台推理继续）')
        form.addRow(self.pause)
        side.addWidget(group)
        self.threshold.valueChanged.connect(self.redraw)
        self.cloud_mode.currentIndexChanged.connect(self.redraw)
        self.ratio.currentIndexChanged.connect(self.redraw)
        self.point_size.valueChanged.connect(self.change_size)
        self.pause.toggled.connect(self.poll)
        self.snapshot = QPushButton('保存当前帧快照')
        self.snapshot.setEnabled(False)
        self.snapshot.clicked.connect(self.save_current)
        side.addWidget(self.snapshot)
        open_folder = QPushButton('打开本次结果目录')
        open_folder.clicked.connect(self.open_output)
        side.addWidget(open_folder)
        self.telemetry = QLabel('等待数据')
        self.telemetry.setWordWrap(True)
        side.addWidget(self.telemetry)
        self.sensor = QLabel('SN  AT37CB509C33CD54\nIP  192.168.1.202\nframe  at128_lidar\n双回波；传感器内部时钟尚未对齐主机')
        self.sensor.setWordWrap(True)
        self.sensor.setObjectName('muted')
        side.addWidget(self.sensor)
        side.addStretch()
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setFrameShape(QScrollArea.NoFrame)
        scroll.setWidget(settings)
        scroll.setMinimumWidth(290)
        scroll.setMaximumWidth(330)
        split.addWidget(scroll)
        right = QWidget()
        content = QVBoxLayout(right)
        content.setContentsMargins(4, 0, 0, 0)
        toolbar = QHBoxLayout()
        for text, method in [('三维视图', lambda: self.view.reset_view()),
                             ('俯视图', lambda: self.view.top_down()),
                             ('适应点云', lambda: self.fit_view())]:
            button = QPushButton(text)
            button.clicked.connect(method)
            toolbar.addWidget(button)
        toolbar.addStretch()
        content.addLayout(toolbar)
        self.view = DetectionView()
        content.addWidget(self.view, 1)
        self.table = QTableWidget(0, 5)
        self.table.setHorizontalHeaderLabels(['类别', '分数', 'X / m', 'Y / m', 'Z / m'])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.verticalHeader().hide()
        self.table.setSelectionBehavior(QTableWidget.SelectRows)
        self.table.setSelectionMode(QTableWidget.SingleSelection)
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.table.setMinimumHeight(70)
        self.table.setMaximumHeight(150)
        self.table.itemSelectionChanged.connect(self.select_box)
        content.addWidget(self.table)
        self.detail = QLabel('选择检测框查看尺寸和朝向；类别与分数为模型预测。')
        self.detail.setWordWrap(True)
        content.addWidget(self.detail)
        split.addWidget(right)
        split.setStretchFactor(1, 1)
        split.setSizes([310, 1050])
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(250)
        self.log.setMaximumHeight(75)
        self.log.setMinimumHeight(45)
        layout.addWidget(self.log)
        self.statusBar().showMessage('左键旋转 · 右键平移 · 滚轮缩放')
        self.setStyleSheet('''
            QMainWindow, QWidget { background: #edf2f7; color: #23364d; }
            QLabel#title { color: #163f60; font-size: 21px; font-weight: 700; }
            QLabel#state { color: #086d66; font-weight: 700; padding: 6px; }
            QLabel#muted { color: #64778b; }
            QGroupBox { border: 1px solid #cad6e3; border-radius: 7px; margin-top: 14px; padding: 12px 8px 8px; font-weight: 600; }
            QGroupBox::title { subcontrol-origin: margin; left: 10px; }
            QPushButton { background: #fff; border: 1px solid #b9cadd; border-radius: 5px; padding: 6px 9px; }
            QPushButton:hover { background: #dcecf9; }
            QPushButton#primary { background: #1776b6; color: white; border-color: #1776b6; }
            QPushButton:disabled { color: #9aa9b6; background: #e3e9ef; }
            QComboBox { background: white; border: 1px solid #b9cadd; border-radius: 4px; padding: 4px; }
            QComboBox QAbstractItemView { background: white; selection-background-color: #b7d9f3; }
            QTableWidget, QPlainTextEdit { background: white; border: 1px solid #cad6e3; border-radius: 4px; }
            QHeaderView::section { background: #dce7f0; padding: 3px; border: none; }
            QSlider::groove:horizontal { height: 5px; background: #c8d6e4; border-radius: 2px; }
            QSlider::handle:horizontal { width: 13px; margin: -4px 0; background: #1776b6; border-radius: 6px; }
        ''')
        self.note('模型阈值 0.10 / NMS 0.70。显示筛选不会更改推理；检测准确性需现场核验。')

    def note(self, text):
        self.log.appendPlainText(time.strftime('%H:%M:%S')+'  '+str(text))

    def start_run(self):
        if self.worker is not None or self.closing:
            return
        if not self.coordinate_confirm.isChecked():
            self.note('请先确认当前雷达坐标方向；若不符，使用 --transform 提供已核验矩阵。')
            return
        self.output = BASE/'gui_runs'/timestamp()
        self.frame = None
        self.displayed_sequence = 0
        self.last_failure = None
        self.pause.setChecked(False)
        self.table.setRowCount(0)
        self.view.annotations = []
        self.view.set_points(np.empty((0, 3)))
        self.view.set_stream_state('waiting')
        self.view.banner = '正在加载模型…'
        self.detail.setText('等待新一轮采集结果')
        self.snapshot.setEnabled(False)
        self.worker = worker = self.worker_factory(self.output,
            start_driver=bool(self.mode.currentData()), container=self.container,
            transform=self.transform, record_predictions=self.record.isChecked(),
            precision=self.precision.currentData())
        worker.status.connect(lambda text: self.worker_status(worker, text))
        worker.failed.connect(lambda text: self.worker_failed(worker, text))
        worker.finished.connect(lambda: self.worker_finished(worker))
        self.start.setEnabled(False)
        self.stop.setEnabled(True)
        self.mode.setEnabled(False)
        self.record.setEnabled(False)
        self.precision.setEnabled(False)
        self.state.setText('启动中')
        self.note('结果目录：'+str(self.output))
        worker.start()

    def worker_status(self, worker, text):
        if self.worker is worker:
            self.note(text)
            if not self.last_failure and not worker.stop_event.is_set():
                self.state.setText(text)

    def worker_failed(self, worker, text):
        if self.worker is worker:
            self.last_failure = text
            self.state.setText('运行异常')
            self.view.set_stream_state('error')
            self.note('错误：'+text)

    def stop_run(self):
        if self.worker is not None:
            self.worker.request_stop()
            self.stop.setEnabled(False)
            self.state.setText('正在停止…')

    def worker_finished(self, worker):
        if self.worker is not worker:
            return
        self.worker = None
        self.start.setEnabled(not self.closing)
        self.stop.setEnabled(False)
        self.mode.setEnabled(True)
        self.record.setEnabled(True)
        self.precision.setEnabled(True)
        self.state.setText('运行异常' if self.last_failure else '已停止')
        self.view.set_stream_state('error' if self.last_failure else 'offline')
        self.note('采集与推理已退出。'+('详情见运行日志。' if self.last_failure else '可再次启动。'))
        worker.deleteLater()
        self.poll()
        self.maybe_close()

    def poll(self):
        latest = self.worker.latest.read() if self.worker else None
        if latest is not None and latest.sequence != self.displayed_sequence and not self.pause.isChecked():
            self.frame = latest
            self.displayed_sequence = latest.sequence
            self.redraw()
        if self.frame is not None:
            age = max(0., time.monotonic()-self.frame.record['source']['received_monotonic'])
            running = self.worker is not None and not self.worker.stop_event.is_set()
            state = ('error' if self.last_failure else
                     'offline' if not running else 'stale' if age > 2 else 'online')
            self.view.set_stream_state(state)
            if not running:
                prefix = '已停止 · 保留最后显示帧'
            elif self.pause.isChecked():
                prefix = '画面已暂停 · 后台推理继续'
            elif age > 2:
                prefix = '数据已过期 · 等待新帧'
            else:
                prefix = '实时画面'
            self.view.banner = f'{prefix} · 源帧 {self.frame.sequence} · 接收至当前 {age*1000:.0f} ms'
            self.view.update()
            metrics_frame = latest if latest is not None else self.frame
            t = metrics_frame.record['timings']
            c = metrics_frame.record['counts']
            self.telemetry.setText(
                f'源帧率 {number(t.get("source_hz"), " Hz")}  /  推理 {number(t.get("inference_hz"), " Hz")}\n'
                f'模型 {number(t.get("total_ms"), " ms")}\n'
                f'接收→预测 {number(t.get("receive_to_prediction_ms"), " ms")}\n'
                f'接收→显示 {number(getattr(self, "display_latency", None), " ms")}\n'
                f'原始 {c["raw"]:,} → 模型 {c["final"]:,}\n'
                f'画面 {len(self.view.points):,} 点 / {len(self.view.annotations)} 框\n'
                f'最新帧策略累计跳过 {t.get("source_skipped", 0)} 帧')
            mode = metrics_frame.record.get('model_identity', {}).get('precision', 'FP32')
            self.subtitle.setText(f'AT128 · PointPillars / epoch 70 / {mode} · X 前 / Y 左 / Z 上，单位 m')
            meta = self.frame.record['source']
            clock = (meta.get('sensor_time') or {}).get('agrees_with_host_publish_within_5s')
            self.sensor.setText('SN '+meta['identity']['serial']+'\nframe '+meta['frame_id']+
                '\nIP '+meta['identity'].get('device_ip', '192.168.1.202')+
                '\n回波 '+meta.get('return_mode_probe', {}).get('mode', 'unknown')+
                '\n时钟 '+('仅粗检接近主机时间，未验收同步' if clock else '未对齐主机 / 状态未知'))
            self.statusBar().showMessage('左键旋转 · 右键平移 · 滚轮缩放 · '+self.view.renderer_name)
        self.snapshot.setEnabled(self.frame is not None and self.writer is None and not self.closing)

    def redraw(self, *_):
        self.threshold_value.setText(f'{self.threshold.value()/100:.2f}')
        if self.frame is None:
            return
        f = self.frame
        # "model" in the existing selector means the original training FOV,
        # whereas frame.model now contains only the requested detection area.
        points = (f.display if self.cloud_mode.currentData() == 'model' and f.display is not None
                  else getattr(f, self.cloud_mode.currentData()))
        count = int(len(points)*self.ratio.currentData()/100)
        selected = np.linspace(0, len(points)-1, count, dtype=np.int64) if count else np.empty(0, np.int64)
        self.view.set_points(points[selected])
        keys = {k for k, check in self.classes.items() if check.isChecked()}
        indices = visible_indices(f.prediction, self.threshold.value()/100, keys)
        self.view.selected = None
        self.view.annotations = [(int(i), f.prediction['pred_boxes'][i],
            int(f.prediction['pred_labels'][i]), float(f.prediction['pred_scores'][i])) for i in indices]
        self.table.blockSignals(True)
        self.table.setRowCount(len(indices))
        self.table.clearSelection()
        for row, i in enumerate(indices):
            label = int(f.prediction['pred_labels'][i])
            values = [NAMES[label], f'{f.prediction["pred_scores"][i]:.2f}',
                      *(f'{v:.2f}' for v in f.prediction['pred_boxes'][i, :3])]
            for column, value in enumerate(values):
                item = QTableWidgetItem(value)
                item.setData(Qt.UserRole, int(i))
                if column == 0:
                    item.setForeground(QColor(COLORS[label]).darker(190))
                self.table.setItem(row, column, item)
        self.table.blockSignals(False)
        self.detail.setText('当前无满足显示条件的框' if not len(indices) else '选择一行高亮对应框并查看尺寸、朝向。')
        self.display_latency = (time.monotonic()-f.record['source']['received_monotonic'])*1000
        self.view.update()

    def select_box(self):
        row = self.table.currentRow()
        if self.frame is None or row < 0 or self.table.item(row, 0) is None:
            return
        index = self.table.item(row, 0).data(Qt.UserRole)
        self.view.selected = index
        box = self.frame.prediction['pred_boxes'][index]
        self.detail.setText(f'框 #{index} · 尺寸 {box[3]:.2f} × {box[4]:.2f} × {box[5]:.2f} m'
                            f' · yaw {math.degrees(box[6]):.1f}° · 中心距离 {np.linalg.norm(box[:3]):.2f} m')
        self.view.update()

    def change_size(self, value):
        self.size_value.setText(f'{value} px')
        self.view.set_point_size(value)

    def fit_view(self):
        self.view._fit_to_points()
        self.view.update()

    def save_current(self):
        if self.frame is None or self.writer is not None:
            return
        folder = self.output/'snapshots'/f'{timestamp()}_frame{self.frame.sequence:08d}'
        display = dict(threshold=self.threshold.value()/100,
            classes=[k for k, c in self.classes.items() if c.isChecked()],
            cloud=self.cloud_mode.currentData(), percentage=self.ratio.currentData(),
            point_size=self.point_size.value(), paused=self.pause.isChecked(),
            display_receive_to_submit_ms=self.display_latency,
            frame_age_at_snapshot_ms=(time.monotonic()-self.frame.record['source']['received_monotonic'])*1000,
            model_arrays_filtered_for_display=False, yaw=self.view.yaw, pitch=self.view.pitch,
            span=self.view.span, center=self.view.center.tolist())
        # Grab exactly the selected GUI frame in the GUI thread; disk work stays off-thread.
        image = (self.view.grabFramebuffer() if hasattr(self.view, 'grabFramebuffer')
                 else self.view.grab().toImage()).copy()
        writer = self.writer = SnapshotWriter(folder, self.frame, display, image)
        writer.saved.connect(lambda path: self.note('快照已保存：'+path))
        writer.failed.connect(lambda text: self.note('快照保存失败：'+text))
        writer.finished.connect(lambda: self.snapshot_finished(writer))
        self.snapshot.setEnabled(False)
        writer.start()

    def snapshot_finished(self, writer):
        if self.writer is writer:
            self.writer = None
        writer.deleteLater()
        self.poll()
        self.maybe_close()

    def open_output(self):
        path = self.output or BASE/'gui_runs'
        if not path.exists():
            path = BASE/'gui_runs'
            path.mkdir(parents=True, exist_ok=True)
        QDesktopServices.openUrl(QUrl.fromLocalFile(str(path)))

    def closeEvent(self, event):
        if self.worker is not None or self.writer is not None:
            self.closing = True
            self.start.setEnabled(False)
            self.stop_run()
            self.state.setText('正在释放资源并保存…')
            event.ignore()
        else:
            self.timer.stop()
            event.accept()

    def maybe_close(self):
        if self.closing and self.worker is None and self.writer is None:
            QTimer.singleShot(0, self.close)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--container', default='agps')
    parser.add_argument('--precision', choices=['fp32', 'tf32', 'fp16'],
                        help='Override the locally validated default; fp32 restores baseline precision')
    parser.add_argument('--transform', type=Path, help='Verified model_from_input 4x4 JSON, metres')
    args = parser.parse_args()
    transform = json.loads(args.transform.read_text()) if args.transform else None
    # OpenCV's bundled Qt plugin path cannot be used with the system Qt binding.
    import cv2  # noqa: F401
    os.environ['QT_QPA_PLATFORM_PLUGIN_PATH'] = '/usr/lib/aarch64-linux-gnu/qt5/plugins'
    if 'cv2' in os.environ.get('QT_QPA_FONTDIR', ''):
        os.environ.pop('QT_QPA_FONTDIR', None)
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling)
    app = QApplication(sys.argv[:1])
    app.setFont(QFont('Noto Sans CJK SC', 10))
    window = Workbench(container=args.container, transform=transform, precision=args.precision)
    window.show()
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
