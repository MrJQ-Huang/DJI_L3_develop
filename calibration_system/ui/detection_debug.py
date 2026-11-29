"""Camera-debug controls for the single shared overview inference service."""
import time

from PyQt5.QtCore import QTimer, Qt
from PyQt5.QtWidgets import (QCheckBox, QComboBox, QDoubleSpinBox, QGridLayout,
                            QHBoxLayout, QLabel, QPushButton, QWidget)
from calibration_system.perception.runtime.exchange import read_json
from calibration_system.perception.runtime.settings import read_settings, write_settings, DEFAULT_CLASSES


class _StatusLabel(QLabel):
    def setText(self, text):
        super().setText(text)
        self.setToolTip(text)


class DetectionDebugPanel(QWidget):
    def __init__(self, window):
        super().__init__(window)
        self.host = window
        self.revision = 0
        self.requested_revision = 0
        self.initialized = False
        grid = QGridLayout(self)
        grid.setContentsMargins(12, 8, 12, 8)
        grid.setHorizontalSpacing(12)
        grid.setVerticalSpacing(6)
        actions = QHBoxLayout()
        actions.setSpacing(12)
        self.enabled = QCheckBox('启用目标检测')
        self.overlay = QCheckBox('调试画面显示框'); self.overlay.setChecked(True)
        actions.addWidget(self.enabled); actions.addWidget(self.overlay); actions.addStretch(1)
        self.display_settings = QPushButton('显示设置')
        self.display_settings.setToolTip('检测刷新频率、结果有效期和通信目录')
        self.display_settings.clicked.connect(lambda: self.host.overview_page.transport_settings())
        actions.addWidget(self.display_settings)
        grid.addLayout(actions, 0, 0, 1, 2)
        self.conf = QDoubleSpinBox(); self.conf.setRange(.01, .95); self.conf.setSingleStep(.05); self.conf.setValue(.30)
        self.conf.setToolTip('低阈值更易检出，也可能增加误检；不会恢复模型未检出的目标')
        self.iou = QDoubleSpinBox(); self.iou.setRange(.05, .95); self.iou.setSingleStep(.05); self.iou.setValue(.70)
        self.iou.setToolTip('重复框抑制的交并比阈值；数值越低抑制越强')
        self.imgsz = QComboBox()
        for size, title in ((640, '640 · 速度优先'), (960, '960 · 小目标'), (1280, '1280 · 更多细节')):
            self.imgsz.addItem(title, size)
        self.classes = QComboBox(); self.classes.addItem('人和车辆', list(DEFAULT_CLASSES)); self.classes.addItem('仅人', [0])
        label_widths = (self.fontMetrics().horizontalAdvance('重叠抑制 IoU'),
                        self.fontMetrics().horizontalAdvance('推理尺寸'))
        for row, entries in enumerate(((('置信度', self.conf), ('推理尺寸', self.imgsz)),
                                        (('重叠抑制 IoU', self.iou), ('目标类别', self.classes))), 1):
            for col, (title, control) in enumerate(entries):
                line = QHBoxLayout(); line.setSpacing(8)
                label = QLabel(title); label.setMinimumWidth(label_widths[col])
                line.addWidget(label, 0, Qt.AlignVCenter)
                line.addWidget(control, 1); grid.addLayout(line, row, col)
        bottom = QHBoxLayout()
        bottom.setSpacing(8)
        self.status = _StatusLabel('共享十路检测参数；先启动推理后端。'); self.status.setWordWrap(True)
        self.status.setObjectName('panelHint')
        bottom.addWidget(self.status, 1)
        self.reload = QPushButton('读取当前'); self.reload.clicked.connect(self.load_values)
        self.apply = QPushButton('应用到十路'); self.apply.setObjectName('primaryButton'); self.apply.clicked.connect(self.apply_values)
        bottom.addWidget(self.reload); bottom.addWidget(self.apply)
        grid.addLayout(bottom, 3, 0, 1, 2)
        note = QLabel('左右两路使用相同检测参数。较大推理尺寸有助于小目标，但帧率可能降低；不改变采集/保存分辨率和标定参数。')
        note.setWordWrap(True); note.setObjectName('panelHint'); grid.addWidget(note, 4, 0, 1, 2)
        self.enabled.toggled.connect(lambda checked: self.host.overview_page.perception_toggle.setChecked(checked))
        self.timer = QTimer(self); self.timer.setInterval(500); self.timer.timeout.connect(self.refresh_status); self.timer.start()
        self.host.camera_tasks.currentChanged.connect(self._update_tab_geometry)

    def _update_tab_geometry(self, _index):
        self.updateGeometry()
        self.host.camera_tasks.updateGeometry()

    def sizeHint(self):
        size = super().sizeHint()
        if self.host.camera_tasks.currentWidget() is not self:
            size.setHeight(0)
        return size

    def minimumSizeHint(self):
        size = super().minimumSizeHint()
        if self.host.camera_tasks.currentWidget() is not self:
            size.setHeight(0)
        return size

    def heightForWidth(self, width):
        # QTabWidget otherwise reserves the tallest page even when it is hidden,
        # squeezing previews and adding scrollbars to the original camera tabs.
        if self.host.camera_tasks.currentWidget() is not self:
            return 0
        return super().heightForWidth(width)

    @property
    def page(self):
        return self.host.overview_page

    def health(self):
        return read_json(self.page._perception_runtime / 'health.json') or {}

    def load_values(self):
        try:
            persisted = read_settings(self.page._perception_runtime)
            health = self.health()
            values = health.get('effective_settings') or persisted
            self.revision = persisted['revision'] if persisted else 0
            self.requested_revision = self.revision
            self.page.require_settings_revision(self.revision)
            if values:
                self.conf.setValue(values['conf']); self.iou.setValue(values['iou'])
                index = self.imgsz.findData(values['imgsz'])
                if index < 0:
                    self.imgsz.addItem(str(values['imgsz']), values['imgsz']); index = self.imgsz.count()-1
                self.imgsz.setCurrentIndex(index)
                self.classes.setCurrentIndex(1 if values['classes'] == [0] else 0)
            self.initialized = bool(values)
            self.refresh_status()
        except (OSError, ValueError, KeyError) as exc:
            self.status.setText('读取参数失败：' + str(exc))

    def apply_values(self):
        try:
            self.requested_revision = write_settings(self.page._perception_runtime, dict(
                conf=self.conf.value(), iou=self.iou.value(), imgsz=self.imgsz.currentData(),
                classes=self.classes.currentData()), expected_revision=self.revision)
            self.revision = self.requested_revision
            self.page.require_settings_revision(self.revision)
            self.refresh_status()
        except (OSError, ValueError) as exc:
            self.status.setText('未应用：' + str(exc) + '；请读取当前参数后重试。')

    def refresh_status(self):
        if not hasattr(self.host, 'overview_page'):
            return
        checked = self.page.perception_toggle.isChecked()
        self.enabled.blockSignals(True); self.enabled.setChecked(checked); self.enabled.blockSignals(False)
        self.enabled.setEnabled(self.page.perception_toggle.isEnabled())
        health = self.health()
        fresh = 0 <= time.monotonic()-health.get('updated_monotonic', 0) < 8
        supported = health.get('settings_supported') is True
        self.apply.setEnabled(fresh and supported)
        if not fresh:
            self.status.setText('推理后端未运行，参数尚未应用。')
        elif not supported:
            self.status.setText('当前后端尚未支持参数调整；请重启系统加载新版。')
        elif health.get('settings_error'):
            self.status.setText('参数未应用，仍使用上次有效值：' + str(health['settings_error']))
        elif health.get('settings_revision', 0) < self.requested_revision:
            self.status.setText(f'等待后端应用参数 v{self.requested_revision}…')
        else:
            values = health.get('effective_settings', {})
            self.status.setText(f"当前 v{health.get('settings_revision', 0)} · 置信度 {values.get('conf', '—')} · "
                                f"尺寸 {values.get('imgsz', '—')} · 十路共享")
        if not self.initialized and health.get('effective_settings'):
            self.initialized = True
            self.load_values()
