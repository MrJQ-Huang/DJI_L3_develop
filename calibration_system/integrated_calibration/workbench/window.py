"""Copied calibration controller and native five-step full-application UI."""
import json
import os
from pathlib import Path
import signal
import sys
import time
import uuid

import numpy as np
from PyQt5.QtCore import Qt, QThread, QTimer, QProcess, QProcessEnvironment, QSettings, pyqtSignal
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout,
    QFormLayout, QSplitter, QTabWidget, QTableWidget, QTableWidgetItem, QHeaderView,
    QAbstractItemView, QLabel, QPushButton, QComboBox, QCheckBox, QDoubleSpinBox,
    QLineEdit, QPlainTextEdit, QFileDialog, QMessageBox, QToolBar, QStyle, QScrollArea,
    QSizePolicy, QDialog, QInputDialog, QToolButton,
)

from calibration_system.integrated_calibration.camera.hikrobot_capture import DEFAULT_MVS, load_sdk, enumerate_cameras, check
from calibration_system.integrated_calibration.camera.runtime import CameraWorker
from calibration_system.integrated_calibration.camera.intrinsic_calibration import MIN_TRAINING_VIEWS
from calibration_system.integrated_calibration.camera.stereo_calibration import MIN_STEREO_TRAINING_PAIRS
from calibration_system.integrated_calibration.lidar.controller import LidarController
from calibration_system.integrated_calibration.lidar.view import PointCloudView
from calibration_system.integrated_calibration.lidar.devices import device_defaults, read_identity
from .session import Session, CAMERAS, EDGES, LASER_EDGES, ROOT, DEFAULT_SESSION_ROOT, atomic_json, read_json
from .dataset import groups, remove_group, restore_group, toggle_group, recover_transactions, operation_lock
from .capture import save_snapshots
from .geometry import relative
from .lidar_jobs import all_poses, profile_snapshot, MIN_LIDAR_TRAINING_SCENES, MIN_LIDAR_TEST_SCENES
from .vision import MIN_INTRINSIC_VALIDATION_VIEWS, MIN_STEREO_VALIDATION_PAIRS
from .export import compare, export_bundle
from .widgets import CONTROL_HEIGHT, ImageView, PreviewPanel, CollapsiblePanel, ElidedLabel, tool, field_group, polish_calibration_controls
from .flow import FlowLayout
from .device_discovery import probe_lidars
from .data_actions import DataActions
from .display_cache import DisplayCache
from .session_catalog import session_title, set_session_title, _validated_title
from .laser_preview import LaserPreviewActions
from ..paths import DATA_ROOT, require_owned_session


class Task(QThread):
    completed = pyqtSignal(object)
    failed = pyqtSignal(str)

    def __init__(self, function, parent):
        super().__init__(parent)
        self.function = function

    def run(self):
        try:
            self.completed.emit(self.function())
        except Exception as exc:
            self.failed.emit(str(exc))


def spin(low, high, value, decimals=3):
    widget = QDoubleSpinBox()
    widget.setRange(low, high)
    widget.setDecimals(decimals)
    widget.setValue(value)
    return widget


def table(headers):
    widget = QTableWidget(0, len(headers))
    widget.setHorizontalHeaderLabels(headers)
    widget.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
    widget.verticalHeader().hide()
    widget.setSelectionBehavior(QAbstractItemView.SelectRows)
    widget.setSelectionMode(QAbstractItemView.SingleSelection)
    widget.setEditTriggers(QAbstractItemView.NoEditTriggers)
    widget.setAlternatingRowColors(True)
    widget.setMinimumWidth(0)
    return widget


def row_values(widget, rows):
    selected = widget.currentRow()
    widget.blockSignals(True)
    widget.setRowCount(len(rows))
    for i, row in enumerate(rows):
        for j, value in enumerate(row):
            item = QTableWidgetItem(str(value))
            item.setToolTip(str(value))
            widget.setItem(i, j, item)
    if rows:
        widget.selectRow(max(0, min(selected, len(rows) - 1)))
    widget.blockSignals(False)


class WorkbenchWindow(LaserPreviewActions, DataActions, QWidget):
    status = pyqtSignal(str)
    log_message = pyqtSignal(str)
    devices_enumerated = pyqtSignal(list)
    active_changed = pyqtSignal(bool)
    presentation_changed = pyqtSignal()
    def __init__(self, session=None, parent=None):
        super().__init__(parent)
        self.setObjectName("integratedCalibrationPage")
        self.setMinimumSize(0, 0)
        self.host = parent
        self._handoff = None
        self._shutdown = False
        self.session = None
        self._display_cache = DisplayCache()
        self._visual_selection = None
        self.sdk = None
        self.devices = []
        self.devices_refreshed = False
        self.camera_discovery_error = ""
        self.lidar_discovered = {}
        self._laser_preview_mode = False
        self._laser_preview_wanted = False
        self._pending_laser_preview_camera = None
        self._snapshot_thread = None
        self._snapshot_input = None
        self.workers = {}
        self.last_keys = {}
        self._camera_errors = {}
        self.thread = None
        self.process = None
        self._process_job = None
        self.busy = False
        self.pending_capture = None
        self._session_lock = None
        self._stdout_tail = ""
        self._job_context = None
        self._laser_versions = []
        self.visual_groups = []
        self.scene_paths = []
        self.measure_mounts = None
        self.lidar_model = None
        self.settings = QSettings("AGPS", "IntegratedCalibration")
        self.lidar = LidarController(self)
        self.lidar.frame.connect(self.lidar_frame)
        self.lidar.status.connect(self.notice)
        self.lidar.log.connect(self.log)
        self.lidar.active_changed.connect(self.controls)
        self._build()
        self.timer = QTimer(self)
        self.timer.setInterval(100)
        self.timer.timeout.connect(self.refresh_frames)
        self.timer.start()
        self.job_timer = QTimer(self)
        self.job_timer.setInterval(500)
        self.job_timer.timeout.connect(self.update_job_progress)
        self.job_timer.start()
        self.data_refresh_timer = QTimer(self)
        self.data_refresh_timer.setInterval(1500)
        self.data_refresh_timer.timeout.connect(self.refresh_changed_data)
        self.data_refresh_timer.start()
        self.controls()
        if session:
            self.open_session(session)

    def action(self, function):
        try:
            function()
        except Exception as exc:
            self.notice(str(exc))
            self.log(str(exc))
            QMessageBox.warning(self, "任务未完成", str(exc))

    def button(self, text, callback, parent_layout):
        value = QPushButton(text)
        if text in ("采集一组", "求解", "确认视觉结果并继续"):
            value.setObjectName("primaryButton")
        value.clicked.connect(lambda: self.action(callback))
        parent_layout.addWidget(value)
        return value

    def icon(self, title, icon, callback, layout):
        value = tool(self, title, icon, lambda: self.action(callback))
        layout.addWidget(value)
        return value

    def _build(self):
        from PyQt5.QtWidgets import QFrame
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        header = QFrame()
        header.setObjectName("workbenchToolbar")
        bar = QGridLayout(header)
        self.new_button = QPushButton("新建会话")
        self.new_button.clicked.connect(lambda: self.action(self.new_session))
        self.open_button = QPushButton("打开会话")
        self.open_button.clicked.connect(lambda: self.action(self.choose_session))
        import_button = QPushButton("导入会话副本")
        import_button.clicked.connect(lambda: self.action(self.import_session_copy))
        self.cancel_button = QPushButton("停止任务")
        self.cancel_button.clicked.connect(self.cancel_job)
        for i, button in enumerate((self.new_button, self.open_button, import_button, self.cancel_button)):
            bar.addWidget(button, 0, i)
        self.session_label = QLabel("未选择会话")
        self.session_label.setMinimumWidth(0)
        self.session_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        bar.addWidget(self.session_label, 1, 0, 1, 2)
        session_tools = QHBoxLayout()
        session_tools.addStretch()
        self.rename_session_button = QPushButton("会话名称")
        self.rename_session_button.setToolTip("修改会话显示名，保留历史文件路径和引用")
        self.rename_session_button.clicked.connect(lambda: self.action(self.rename_session))
        self.catalog_button = QPushButton("数据与参数")
        self.catalog_button.setToolTip("按相机、配对和类别查找原始采集、内外参及验证报告")
        self.catalog_button.clicked.connect(lambda: self.action(self.open_catalog))
        session_tools.addWidget(self.rename_session_button)
        session_tools.addWidget(self.catalog_button)
        bar.addLayout(session_tools, 1, 2, 1, 2)
        layout.addWidget(header)
        self.guide = QLabel()
        self.guide.setObjectName("panelHint")
        self.guide.setWordWrap(True)
        layout.addWidget(self.guide)
        self.tabs = QTabWidget()
        self.tabs.setObjectName("workbenchTabs")
        self.tabs.setUsesScrollButtons(True)
        self.tabs.setElideMode(Qt.ElideRight)
        self.tabs.setMinimumSize(0, 0)
        self.tabs.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Ignored)
        layout.addWidget(self.tabs, 1)
        self.build_devices()
        self.build_vision()
        self.vision_page = self.tabs.widget(1)
        self.tabs.removeTab(1)
        self.vision_hosts = []
        for label in ("2 相机内参", "3 相机间外参"):
            holder = QWidget()
            holder_layout = QVBoxLayout(holder)
            holder_layout.setContentsMargins(0, 0, 0, 0)
            self.vision_hosts.append(holder)
            self.tabs.addTab(holder, label)
        self.vision_hosts[0].layout().addWidget(self.vision_page)
        self.vision_mode.hide()
        self.build_laser()
        self.build_validation()
        self.tabs.setTabText(0, "1 会话与设备")
        self.tabs.setTabText(3, "4 相机与雷达")
        self.tabs.setTabText(4, "5 验证与导出")
        self.task_progress = QLabel()
        self.task_progress.setObjectName("panelHint")
        self.task_progress.setWordWrap(True)
        self.task_progress.hide()
        layout.addWidget(self.task_progress)
        self.status_label = QLabel("请选择会话，设备按需手动连接")
        self.status_label.setWordWrap(True)
        self.status_label.setObjectName("panelHint")
        layout.addWidget(self.status_label)
        self.logs = QPlainTextEdit()
        self.logs.setReadOnly(True)
        self.logs.setMaximumBlockCount(2000)
        self.logs.hide()  # Diagnostics are forwarded to the application's shared log.
        self.tabs.currentChanged.connect(self.step_changed)
        polish_calibration_controls(self)
        self.step_changed(0)

    def resizeEvent(self,event):
        super().resizeEvent(event)
        if hasattr(self,"laser_preview_splitter"):
            QTimer.singleShot(0,self.update_laser_preview_layout)
        if hasattr(self,"visual_main_splitter"):
            QTimer.singleShot(0,self.update_visual_preview_layout)

    def update_visual_preview_layout(self):
        """Stack complete camera panels on narrow screens, preserving canvas area."""
        stacked = self.vision_mode.currentIndex() == 1 and self.visual_previews.width() < 500
        direction = QHBoxLayout.TopToBottom if stacked else QHBoxLayout.LeftToRight
        self.visual_preview_layout.setDirection(direction)
        self.visual_splitter.setMinimumHeight(780 if stacked else 480)

    def visual_records_key(self):
        kind = "intrinsic" if self.vision_mode.currentIndex() == 0 else "stereo"
        return f"calibration/records/{kind}/expanded"

    def restore_visual_records_state(self, *_):
        self.restore_records_state(self.visual_records_panel, self.visual_records_key())

    def restore_records_state(self, panel, key):
        previous = panel.blockSignals(True)
        try:
            panel.set_expanded(self.settings.value(key, True, type=bool))
        finally:
            panel.blockSignals(previous)

    def save_visual_records_state(self, expanded):
        self.settings.setValue(self.visual_records_key(), expanded)

    def step_changed(self, index):
        if hasattr(self,"laser_camera_view") and index!=3 and self._laser_preview_mode:
            self._laser_preview_wanted=False
            self._pending_laser_preview_camera=None
            self.disconnect_cameras()
            self._laser_preview_mode=False
        if index==3 and self.workers and not self._laser_preview_mode:
            self.disconnect_cameras()
        if index in (1, 2):
            self.vision_hosts[index - 1].layout().addWidget(self.vision_page)
            self.vision_page.show()
            # Route once, explicitly. The combo's signal used to synchronously
            # rebuild every page, including expensive invisible laser QA.
            previous = self.vision_mode.blockSignals(True)
            self.vision_mode.setCurrentIndex(index - 1)
            self.vision_mode.blockSignals(previous)
            self.restore_visual_records_state()
            # Reparenting repolishes the stylesheet, restoring its content-based
            # minimum heights. Reapply the control geometry after that polish;
            # fallback fonts otherwise shrink the combo and gain fields to 32px.
            polish_calibration_controls(self.vision_page)
        if index in (1, 2):
            self.change_visual_task()
        else:
            self.refresh_tables()
        self.update_guide()
        if index==3:QTimer.singleShot(0,self.update_laser_preview_layout)
        if index in (1,2):QTimer.singleShot(0,self.update_visual_preview_layout)

    def update_guide(self):
        if not self.session:
            self.guide.setText("打开已导入的会话，或新建会话。设备按需连接，不会自动启动采集。")
            return
        hints = [
            "先刷新设备并核对cam编号；当前会话和所有新数据均保存在集成系统自己的目录。",
            "选择cam → 连接 → 摆板并停稳 → 采集12张训练图 → 求解 → 采集4张独立图并验证。",
            "选择相邻连接 → 两台共同看板并停稳 → 6组训练求解 → 2组独立验证 → 确认视觉结果并继续。",
            "选择相机和雷达 → 摆稳四孔板后采集 → 确认板面 → 6组训练求解、2组独立测试；新结果不自动替换当前外参。",
            "查看验证状态、投影和人工测量对比；推导结果继承输入误差，导出包保留未验收标记。",
        ]
        hint = hints[self.tabs.currentIndex()]
        if self.tabs.currentIndex() in (1, 2) and hasattr(self, "tasks"):
            camera = self.selected_cameras()[0]
            pair = self.vision_mode.currentIndex() == 1
            name = "_".join(self.selected_cameras())
            role = self.role.currentData()
            folder = self.session.root / ("edges" if pair else "intrinsics") / name / role
            if pair:
                folder /= CAMERAS[camera]
            count = len(list(folder.glob("frame_*.png")))
            if role == "validation":
                poses = ["新的中心位置，改变距离", "新的侧向倾斜位置", "新的上部位置", "新的下部位置"]
            elif pair:
                poses = ["公共视野中心，近处正对", "中心位置，左右倾斜", "公共视野左侧", "公共视野右侧",
                         "较高位置，上下倾斜", "改变距离并斜放"]
            else:
                poses = ["中心位置，棋盘尽量占较大面积", "中心，左右倾斜", "中心，上下倾斜", "左上区域", "右上区域",
                         "左下区域", "右下区域", "左边缘附近", "右边缘附近", "上边缘附近", "下边缘附近", "改变距离并斜放"]
            hint += f" 下一组建议：{poses[count % len(poses)]}；保留完整棋盘与白边，固定对焦，不移动传感器。"
        self.guide.setText(hint)

    def add_step(self, page, label):
        page.layout().setContentsMargins(12, 12, 12, 12)
        page.layout().setSpacing(10)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setMinimumSize(0, 0)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setWidget(page)
        self.tabs.addTab(scroll, label)

    def build_devices(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        actions = FlowLayout()
        self.icon("刷新设备", QStyle.SP_BrowserReload, self.refresh_devices, actions)
        self.button("打开会话目录", self.open_folder, actions)
        actions.addStretch()
        self.square = spin(.01, 1000, 50)
        actions.addWidget(field_group("棋盘格距 (mm)", self.square))
        self.button("保存格距", self.save_board, actions)
        layout.addLayout(actions)
        paths = QFormLayout()
        self.save_root = QLineEdit(str(self.settings.value("session_root", str(DEFAULT_SESSION_ROOT))))
        self.save_root.setReadOnly(True)
        self.save_root.setMinimumWidth(0)
        self.save_root.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        root_row = QHBoxLayout()
        root_row.addWidget(self.save_root, 1)
        self.icon("更改新会话保存根目录", QStyle.SP_DialogOpenButton, self.choose_save_root, root_row)
        paths.addRow("新会话根目录", root_row)
        self.session_path = QLineEdit()
        self.session_path.setReadOnly(True)
        self.session_path.setMinimumWidth(0)
        self.session_path.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        paths.addRow("当前会话", self.session_path)
        # QFormLayout caps label height using font metrics even when the field
        # is taller. Give these single-line captions the same row height as the
        # editors so their vertical centers do not depend on the installed font.
        for field in (root_row, self.session_path):
            paths.labelForField(field).setFixedHeight(CONTROL_HEIGHT)
        self.session_storage = QWidget()
        self.session_storage.setLayout(paths)
        self.session_storage.hide()
        storage_toggle=QToolButton()
        storage_toggle.setText("会话存储设置")
        storage_toggle.setCheckable(True)
        storage_toggle.setToolButtonStyle(Qt.ToolButtonTextBesideIcon)
        storage_toggle.setArrowType(Qt.RightArrow)
        storage_toggle.toggled.connect(lambda checked:(self.session_storage.setVisible(checked),storage_toggle.setArrowType(Qt.DownArrow if checked else Qt.RightArrow)))
        layout.addWidget(storage_toggle)
        layout.addWidget(self.session_storage)
        self.device_table = table(["设备", "完整序列号", "设备 IP", "状态"])
        self.device_table.hideColumn(1)
        layout.addWidget(self.device_table)
        self.board_readout = QLabel("棋盘10×7方格 / 9×6内角点 · 四孔板1400×1000 mm · 孔径240 mm · ArUco 200 mm")
        self.board_readout.setWordWrap(True)
        layout.addWidget(self.board_readout)
        self.add_step(page, "会话与设备")

    def build_vision(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        actions = FlowLayout()
        self.vision_mode = QComboBox()
        self.vision_mode.addItems(["相机内参", "相邻相机外参"])
        self.vision_mode.setToolTip(
            f"相机内参：至少{MIN_TRAINING_VIEWS}张有效训练图；至少{MIN_INTRINSIC_VALIDATION_VIEWS}张独立验证图，平均RMS≤0.5 px\n"
            f"相邻相机外参：至少{MIN_STEREO_TRAINING_PAIRS}组训练、{MIN_STEREO_VALIDATION_PAIRS}组独立验证；每组两台各一张，验证平均RMS≤1 px")
        self.vision_mode.currentIndexChanged.connect(self.change_visual_task)
        actions.addWidget(self.vision_mode)
        self.role = QComboBox()
        self.role.addItem("训练", "train")
        self.role.addItem("独立验证", "validation")
        self.role.currentIndexChanged.connect(self.update_guide)
        actions.addWidget(self.role)
        self.connect_button = self.button("连接相机", self.connect_selected, actions)
        self.disconnect_button = self.button("断开相机", self.disconnect_cameras, actions)
        self.capture_button = self.button("采集一组", self.capture_visual, actions)
        self.capture_button.setToolTip("内参：保存当前相机一张完整棋盘图；相机间外参：保存两台相机各一张，组成同组。只采集，不自动求解。")
        still_hint = QLabel("摆稳标定板后采集，采集期间保持不动")
        still_hint.setObjectName("panelHint")
        actions.addWidget(still_hint)
        actions.addStretch()
        layout.addLayout(actions)
        operations = FlowLayout()
        self.button("求解", self.solve_visual, operations)
        self.button("导入结果", self.import_visual, operations)
        self.button("留出验证", self.validate_visual, operations)
        self.icon("查看最近一次棋盘检测失败原图", QStyle.SP_FileDialogContentsView,
                  self.show_failed_board, operations)
        operations.addStretch()
        layout.addLayout(operations)
        splitter = QSplitter(Qt.Horizontal)
        splitter.setChildrenCollapsible(False)
        splitter.setHandleWidth(8)
        self.tasks = table(["相机 / 连接", "训练", "验证", "结果"])
        self.tasks.itemSelectionChanged.connect(self.change_visual_task)
        self.visual_tasks_panel = PreviewPanel("标定任务", self.tasks)
        splitter.addWidget(self.visual_tasks_panel)
        previews = QWidget()
        pv = QHBoxLayout(previews)
        self.visual_previews = previews
        self.visual_preview_layout = pv
        self.visual_main_splitter = splitter
        splitter.splitterMoved.connect(lambda *_: self.update_visual_preview_layout())
        pv.setContentsMargins(0, 0, 0, 0)
        pv.setSpacing(8)
        pv.setProperty("stretchPanels", True)
        self.camera_views = []
        self.camera_labels = []
        self.gains = []
        self.preview_panels = []
        for index in range(2):
            label = ElidedLabel("未连接")
            gain = spin(0, 100, 12, 2)
            gain.setFixedWidth(96)
            gain.setToolTip("实际增益")
            gain.valueChanged.connect(lambda value, i=index: self.write_gain(i, value))
            view = ImageView()
            view.setMinimumHeight(220)
            panel = PreviewPanel(label, view, (QLabel("增益"), gain))
            pv.addWidget(panel, 1)
            self.preview_panels.append(panel)
            self.camera_views.append(view)
            self.camera_labels.append(label)
            self.gains.append(gain)
        self.preview_panels[1].hide()
        splitter.addWidget(previews)
        splitter.setSizes([400, 800])
        visual_splitter = QSplitter(Qt.Vertical)
        self.visual_splitter = visual_splitter
        visual_splitter.setChildrenCollapsible(False)
        visual_splitter.setHandleWidth(8)
        visual_splitter.addWidget(splitter)
        self.visual_count = ElidedLabel(preferred_width=560)
        self.visual_count.setObjectName("panelHint")
        self.visual_records_panel = CollapsiblePanel("采集记录", self.visual_count)
        self.visual_data_panel = self.visual_records_panel
        browser_layout = self.visual_records_panel.body_layout
        self.visual_data_table = table(["用途","类别 / 设备 / 编号","状态"])
        self.visual_data_table.setMinimumHeight(90)
        self.visual_data_table.cellDoubleClicked.connect(lambda *_: self.action(self.preview_visual_group))
        browser_layout.addWidget(self.visual_data_table,1)
        actions = FlowLayout()
        for title,callback in (("查看所选组",self.preview_visual_group),("查看最近一组",self.preview_latest_visual),
                               ("删除所选组",self.delete_visual_group),("撤销删除",self.undo_group_delete),
                               ("排除 / 恢复",self.toggle_visual_group)):
            self.button(title,callback,actions)
        browser_layout.addLayout(actions)
        visual_splitter.addWidget(self.visual_records_panel)
        self.visual_records_panel.expandedChanged.connect(self.save_visual_records_state)
        self.vision_mode.currentIndexChanged.connect(self.restore_visual_records_state)
        self.restore_visual_records_state()
        visual_splitter.setSizes([430,180])
        visual_splitter.setMinimumHeight(480)
        visual_splitter.setSizePolicy(QSizePolicy.Expanding,QSizePolicy.Ignored)
        layout.addWidget(visual_splitter,1)
        self.graph_panel = QWidget()
        graph = FlowLayout(self.graph_panel)
        self.graph_state = QLabel("视觉网络未求解")
        self.graph_state.setWordWrap(True)
        graph.addWidget(self.graph_state, 1)
        graph_button = self.button("高级：重建视觉网络", lambda: self.run_vision("graph"), graph)
        graph_button.setToolTip("将已求解的相机间外参组合到cam1参考系；单边结果更新后使用。重建会生成待验收的新网络，需再次确认；不重新采图，也不删除历史单边结果。已有冻结结果无需重建。")
        self.button("确认视觉结果并继续", lambda: self.run_vision("prepare"), graph)
        layout.addWidget(self.graph_panel)
        self.graph_panel.hide()
        self.add_step(page, "视觉标定")

    def build_laser(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        actions = FlowLayout()
        self.laser_camera = QComboBox()
        for camera,serial in CAMERAS.items():
            self.laser_camera.addItem(camera,camera)
            self.laser_camera.setItemData(self.laser_camera.count()-1,serial,Qt.ToolTipRole)
        self.laser_model_choice = QComboBox()
        for model in ("AT128","QT128"): self.laser_model_choice.addItem(model,model)
        self.laser_mode = QComboBox()
        self.laser_mode.addItem("独立标定","primary")
        self.laser_mode.addItem("检查现有外参","check")
        for title,field in (("相机",self.laser_camera),("雷达",self.laser_model_choice),("操作",self.laser_mode)):
            actions.addWidget(field_group(title, field))
        # Hidden adapter for historical scripted UI entry points.
        self.laser_edge = QComboBox(self)
        legacy=[("cam1","AT128","primary"),("cam1","QT128","primary"),
                ("cam10","AT128","check"),("cam5","QT128","check"),
                ("cam9","QT128","check"),("cam10","QT128","check")]
        for camera,model,kind in legacy+[e for e in LASER_EDGES if e not in legacy]:
            self.laser_edge.addItem(f"{camera} - {model}",(camera,model,kind))
        self.laser_edge.hide()
        self.laser_edge.currentIndexChanged.connect(self.select_legacy_laser)
        self.laser_role = QComboBox()
        self.laser_role.addItem("训练", "train")
        self.laser_role.addItem("独立测试", "validation")
        self.laser_role.setToolTip(f"每条主连接：至少{MIN_LIDAR_TRAINING_SCENES}组有效训练全部参与求解，另采至少{MIN_LIDAR_TEST_SCENES}组独立测试；测试不参与拟合")
        self.laser_role.currentIndexChanged.connect(self.refresh_laser_context)
        actions.addWidget(self.laser_role)
        self.button("启动预览", self.start_lidar, actions).setToolTip("启动所选雷达，并打开当前相机预览")
        self.button("停止预览", self.stop_laser_previews, actions)
        self.laser_camera_button=self.button("连接相机", self.toggle_laser_camera_preview, actions)
        self.laser_capture_button = self.button("采集一组", self.capture_laser, actions)
        actions.addStretch()
        layout.addLayout(actions)
        still_hint = QLabel("摆稳四孔板后采集，采集期间保持不动；原图与完整点云自动保存")
        still_hint.setObjectName("panelHint")
        still_hint.setWordWrap(True)
        layout.addWidget(still_hint)
        splitter = QSplitter(Qt.Horizontal)
        self.laser_main_splitter=splitter
        left_scroll = QScrollArea()
        left_scroll.setMinimumWidth(270)
        left_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        left_scroll.setWidgetResizable(True)
        config = QWidget()
        cfg = QVBoxLayout(config)
        self.laser_camera_info = ElidedLabel(preferred_width=220)
        self.laser_camera_info.setMinimumWidth(0)
        self.laser_camera_info.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Fixed)
        self.laser_camera_info.setTextInteractionFlags(Qt.TextSelectableByMouse)

        self.laser_intrinsic_info = QLineEdit()
        self.laser_intrinsic_info.setReadOnly(True)
        self.laser_intrinsic_info.setMinimumWidth(0)
        self.laser_intrinsic_info.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        self.laser_intrinsic_status=ElidedLabel("尚未载入内参", preferred_width=180)
        self.laser_intrinsic_status.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Fixed)

        self.laser_visual_info = QLabel()
        self.laser_visual_info.setWordWrap(True)
        self.laser_visual_info.setMinimumWidth(0)

        self.laser_output = QLineEdit()
        self.laser_output.setReadOnly(True)
        self.laser_output.setMinimumWidth(0)
        self.laser_output.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        output_row = QHBoxLayout()
        output_row.addWidget(self.laser_output, 1)
        self.icon("查看所选组相机原图", QStyle.SP_FileDialogContentsView,
                  lambda: self.show_file(self.selected_scene() / "image.png"), output_row)
        self.icon("查看所选组完整点云", QStyle.SP_FileDialogDetailedView, self.load_scene_cloud, output_row)

        form = QFormLayout()
        form.setRowWrapPolicy(QFormLayout.WrapLongRows)
        form.setFieldGrowthPolicy(QFormLayout.AllNonFixedFieldsGrow)
        self.profile_fields = {}
        self.profile_file_buttons = {}
        for key, title in [("device_ip", "设备IP"), ("host_ip", "主机IP"), ("serial", "设备SN"),
                           ("port", "接收端口"), ("source_port", "源端口"), ("topic", "点云话题"),
                           ("frame", "点云坐标系"), ("correction", "角度校正"), ("firetimes", "发射时序校正")]:
            field = QLineEdit()
            field.setMinimumWidth(0)
            field.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
            if key == "serial":
                field.setReadOnly(True)
                field.setPlaceholderText("自动读取")
                row = QHBoxLayout()
                row.addWidget(field, 1)
                self.icon("读取雷达设备信息", QStyle.SP_BrowserReload, self.read_lidar_identity, row)
                form.addRow(title, row)
            elif key in ("correction", "firetimes"):
                row = QHBoxLayout()
                row.addWidget(field, 1)
                self.profile_file_buttons[key] = self.icon("选择" + title, QStyle.SP_DialogOpenButton,
                    lambda f=field: self.browse_file(f), row)
                form.addRow(title, row)
            else:
                form.addRow(title, field)
            self.profile_fields[key] = field
        self.profile_panel = QWidget()
        profile_layout = QVBoxLayout(self.profile_panel)
        profile_layout.setContentsMargins(0, 0, 0, 0)
        profile_layout.addLayout(form)
        self.profile_panel.hide()
        self.lidar_identity_status = QLabel("未刷新设备；以下为已保存配置")
        self.lidar_identity_status.setWordWrap(True)
        profile_layout.insertWidget(0,self.lidar_identity_status)
        self.profile_confirmed = QCheckBox("使用已保存校正文件")
        profile_layout.addWidget(self.profile_confirmed)
        self.button("保存雷达配置", self.save_profile, profile_layout)
        hint = QLabel(f"每条主连接{MIN_LIDAR_TRAINING_SCENES}组训练＋{MIN_LIDAR_TEST_SCENES}组独立测试。训练全部参与求解，测试只验证固定外参。采集后查看红色候选板面并确认，无需填写XYZ范围。")
        hint.setWordWrap(True)

        self.roi_toggle = QToolButton()
        self.roi_toggle.setText("设备与标定设置")
        self.profile_toggle=self.roi_toggle
        self.roi_toggle.setCheckable(True)
        self.roi_toggle.setToolButtonStyle(Qt.ToolButtonTextBesideIcon)
        self.roi_toggle.setArrowType(Qt.RightArrow)
        summary=FlowLayout()
        summary.addWidget(field_group("当前相机", self.laser_camera_info))
        summary.addWidget(field_group("内参", self.laser_intrinsic_status))
        summary.addWidget(self.roi_toggle)
        layout.addLayout(summary)
        self.roi_panel = QWidget()
        roi_form = QFormLayout(self.roi_panel)
        roi_form.setRowWrapPolicy(QFormLayout.WrapAllRows)
        roi_form.setContentsMargins(0, 0, 0, 0)
        self.roi_fields = {}
        for axis in "xyz":
            line = QHBoxLayout()
            for suffix, initial in (("min", -2 if axis != "y" else .5), ("max", 2 if axis != "y" else 8)):
                field = spin(-1000, 1000, initial)
                self.roi_fields[f"{axis}_{suffix}"] = field
                line.addWidget(field)
            roi_form.addRow(axis.upper() + "范围 (m)", line)
        self.roi_reviewed = QCheckBox("已核对所选组板面ROI")
        roi_form.addRow(self.roi_reviewed)
        self.button("保存手动范围", self.save_roi, roi_form)
        self.laser_settings = QWidget()
        settings_layout=QVBoxLayout(self.laser_settings)
        settings_layout.setContentsMargins(0,0,0,0)
        path_form=QFormLayout()
        path_form.setRowWrapPolicy(QFormLayout.WrapLongRows)
        path_form.addRow("内参文件",self.laser_intrinsic_info)
        path_form.addRow("保存位置",output_row)
        settings_layout.addWidget(self.laser_visual_info)
        settings_layout.addWidget(hint)
        settings_layout.addLayout(path_form)
        settings_layout.addWidget(QLabel("雷达设备与校正"))
        settings_layout.addWidget(self.profile_panel)
        roi_hint=QLabel("板面范围修正（自动提取失败时使用）")
        roi_hint.setWordWrap(True)
        settings_layout.addWidget(roi_hint)
        settings_layout.addWidget(self.roi_panel)
        self.laser_settings.hide()
        cfg.addWidget(self.laser_settings)
        self.roi_panel.hide()
        self.roi_toggle.toggled.connect(self.toggle_roi_panel)
        cfg.addStretch()
        left_scroll.setWidget(config)
        self.laser_config_scroll=left_scroll
        splitter.addWidget(left_scroll)
        left_scroll.hide()
        right = QWidget()
        right_layout = QVBoxLayout(right)
        right_layout.setContentsMargins(0, 0, 0, 0)
        right_layout.setSpacing(10)
        self.pointcloud = PointCloudView()
        self.pointcloud.setMinimumSize(160, 240)
        self.laser_preview_splitter=QSplitter(Qt.Horizontal)
        self.laser_preview_splitter.setChildrenCollapsible(False)
        self.laser_preview_splitter.setHandleWidth(8)
        self.laser_camera_label=ElidedLabel("相机未连接")
        self.laser_gain=spin(0,100,12,2)
        self.laser_gain.setFixedWidth(96)
        self.laser_gain.valueChanged.connect(lambda value:self.write_gain(0,value))
        self.laser_camera_view=ImageView()
        self.laser_camera_view.setMinimumHeight(240)
        self.laser_camera_view.setText("先刷新设备，再启动预览")
        self.laser_camera_panel=PreviewPanel(self.laser_camera_label, self.laser_camera_view,
                                           (QLabel("增益"), self.laser_gain))
        self.laser_cloud_label=ElidedLabel("激光雷达 · 点云预览")
        # Retain the attribute for UI adapters; the canvas owns its interaction hint.
        self.laser_cloud_hint=QLabel("拖动旋转 · 滚轮缩放", self)
        self.laser_cloud_hint.setObjectName("panelHint")
        self.laser_cloud_hint.hide()
        self.laser_cloud_panel=PreviewPanel(self.laser_cloud_label, self.pointcloud)
        self.laser_preview_splitter.addWidget(self.laser_camera_panel)
        self.laser_preview_splitter.addWidget(self.laser_cloud_panel)
        self.laser_preview_splitter.setSizes([500,500])
        self.laser_preview_splitter.splitterMoved.connect(lambda *_: self.update_laser_preview_layout())
        self.laser_records_splitter = QSplitter(Qt.Vertical)
        self.laser_data_splitter = self.laser_records_splitter
        self.laser_records_splitter.setChildrenCollapsible(False)
        self.laser_records_splitter.setHandleWidth(8)
        self.laser_records_splitter.addWidget(self.laser_preview_splitter)
        self.scenes_table = table(["角色", "场景", "板面", "采集"])
        self.scenes_table.setMinimumHeight(60)
        self.scenes_table.itemSelectionChanged.connect(self.select_scene)
        self.scenes_table.cellDoubleClicked.connect(lambda *_: self.action(self.preview_scene))
        self.scene_count = ElidedLabel(preferred_width=560)
        self.scene_count.setObjectName("panelHint")
        self.laser_records_panel = CollapsiblePanel("采集记录", self.scene_count)
        self.laser_data_panel = self.laser_records_panel
        self.laser_records_panel.body_layout.addWidget(self.scenes_table, 1)
        data_operations = FlowLayout()
        self.laser_records_panel.body_layout.addLayout(data_operations)
        self.laser_records_splitter.addWidget(self.laser_records_panel)
        self.laser_records_splitter.handle(1).setToolTip("上下拖动调整预览与采集记录高度")
        self.laser_records_splitter.setStretchFactor(0, 1)
        self.laser_records_splitter.setStretchFactor(1, 1)
        self.laser_records_splitter.setSizes([400, 200])
        right_layout.addWidget(self.laser_records_splitter, 1)
        self.laser_records_panel.expandedChanged.connect(
            lambda expanded: self.settings.setValue("calibration/records/laser/expanded", expanded))
        self.restore_records_state(self.laser_records_panel, "calibration/records/laser/expanded")
        operations = FlowLayout()
        for i, (label, callback) in enumerate([
                ("刷新场景", self.refresh_scenes), ("提取并确认板面", self.prepare_selected_board),
                ("FAST求解所选组合", lambda: self.run_laser("solve")),
                ("独立测试 / 固定外参验证", lambda: self.run_laser("validate")),
                ("生成投影图", lambda: self.run_laser("project")),
                ("排除 / 恢复所选组", self.toggle_scene),
                ("查看所选组",self.preview_scene),("查看最近一组",self.preview_latest_scene),
                ("删除所选组",self.delete_scene),("撤销删除",self.undo_group_delete),
                ("查看标定结果",self.show_laser_result),("设为当前雷达标定",self.activate_laser_candidate)]):
            button = QPushButton(label)
            button.clicked.connect(lambda checked=False, cb=callback: self.action(cb))
            if label == "生成投影图":
                button.setToolTip("生成全场景、已确认激光板面单独投影及放大图；使用照片时间最近的点云帧，固定外参不重新拟合")
            data_labels = {"刷新场景", "排除 / 恢复所选组", "查看所选组", "查看最近一组", "删除所选组", "撤销删除"}
            (data_operations if label in data_labels else operations).addWidget(button)
        # Match the vision pages: keep actions outside the resizable preview /
        # records splitter so its children cannot paint across the toolbar.
        layout.addLayout(operations)
        version_row=QHBoxLayout()
        version_row.addWidget(QLabel("结果版本"))
        self.laser_version = QComboBox()
        self.laser_version.setMinimumWidth(0)
        self.laser_version.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Fixed)
        version_row.addWidget(self.laser_version,1)
        self.laser_version.currentIndexChanged.connect(self.refresh_laser_context)
        self.laser_diagnostic = QCheckBox("允许诊断激活")
        self.laser_diagnostic.setToolTip("仅显式开启时可激活未通过数值门槛的结果；不会修改验证结论")
        version_row.addWidget(self.laser_diagnostic)
        layout.addLayout(version_row)
        splitter.addWidget(right)
        splitter.setSizes([280,990])
        splitter.setMinimumHeight(430)
        splitter.setSizePolicy(QSizePolicy.Expanding,QSizePolicy.Ignored)
        layout.addWidget(splitter, 1)
        self.add_step(page, "激光接入")
        for field in (self.laser_camera,self.laser_model_choice,self.laser_mode):
            field.currentIndexChanged.connect(self.change_laser_task)

    def build_validation(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        self.quality_table = table(["连接", "验证状态", "两组RMS（毫米 / 像素）"])
        layout.addWidget(self.quality_table, 2)
        self.measure_toggle = QCheckBox("展开人工测量与机械基准对比")
        layout.addWidget(self.measure_toggle)
        self.measure_panel = QWidget()
        measure_layout = QVBoxLayout(self.measure_panel)
        measure_layout.setContentsMargins(0, 0, 0, 0)
        inputs = QVBoxLayout()
        distance_fields = FlowLayout()
        self.measure_target, self.measure_source = QComboBox(), QComboBox()
        for field in (self.measure_target, self.measure_source):
            field.addItems([*CAMERAS, "AT128", "QT128"])
            field.currentTextChanged.connect(lambda _: setattr(self, "measure_mounts", None))
        self.measure_source.setCurrentText("cam2")
        self.measured_distance = spin(0, 100000, 1000)
        self.distance_tolerance = spin(.001, 10000, 20)
        self.measure_note = QLineEdit()
        self.measure_note.setPlaceholderText("基准点、坐标轴、测量工具及精度")
        for label, widget in [("目标系", self.measure_target), ("来源系", self.measure_source),
                ("实测距离 (mm)", self.measured_distance), ("距离容差 (mm)", self.distance_tolerance)]:
            distance_fields.addWidget(field_group(label, widget))
        inputs.addLayout(distance_fields)
        inputs.addWidget(self.measure_note)
        self.measure_rotation = QComboBox()
        for label, code in [("仅距离", "none"), ("偏航 yaw", "yaw"), ("俯仰 pitch", "pitch"), ("横滚 roll", "roll"), ("完整RPY XYZ", "full")]:
            self.measure_rotation.addItem(label, code)
        self.measure_rotation.setToolTip("角度采用同一参考轴下的XYZ欧拉角，单位度")
        rotation_fields = FlowLayout()
        rotation_fields.addWidget(field_group("旋转对比", self.measure_rotation))
        self.rpy = [spin(-180, 180, 0) for _ in range(3)]
        for name, widget in zip(("roll", "pitch", "yaw"), self.rpy):
            rotation_fields.addWidget(field_group(name + " (度)", widget))
            widget.setToolTip(name + " (度)")
        inputs.addLayout(rotation_fields)
        self.angle_tolerance = spin(.001, 180, 1)
        measurement_actions = FlowLayout()
        measurement_actions.addWidget(field_group("旋转容差 (度)", self.angle_tolerance))
        self.measure_preview = QPushButton("计算并记录对照")
        self.measure_preview.clicked.connect(lambda: self.action(self.compare_measurement))
        measurement_actions.addWidget(self.measure_preview)
        inputs.addLayout(measurement_actions)
        measure_layout.addLayout(inputs)
        self.measurements_table = table(["设备对", "计算距离 mm", "人工距离 mm", "差 mm", "角差 °", "粗比较"])
        measure_layout.addWidget(self.measurements_table, 1)
        layout.addWidget(self.measure_panel)
        self.measure_panel.hide()
        self.measure_toggle.toggled.connect(self.measure_panel.setVisible)
        actions = FlowLayout()
        self.button("查看当前结果", self.show_results, actions)
        self.button("打开验证报告", lambda: self.open_folder("reports"), actions)
        self.icon("导入两端机械基准变换", QStyle.SP_DialogOpenButton, self.load_mounts, actions)
        self.button("离线双色点云", self.show_dual_cloud, actions)
        actions.addStretch()
        self.button("导出完整结果包", self.export_results, actions)
        layout.addLayout(actions)
        self.result_text = QPlainTextEdit()
        self.result_text.setReadOnly(True)
        layout.addWidget(self.result_text, 1)
        self.add_step(page, "验证与导出")

    def notice(self, text):
        self.status_label.setText(str(text))
        self.status_label.setToolTip(str(text))
        self.status.emit(str(text))

    def log(self, text):
        self.logs.appendPlainText(str(text))
        self.log_message.emit(str(text))

    def open_folder(self, suffix=""):
        if self.session:
            path = self.session.root / suffix
            path.mkdir(parents=True, exist_ok=True)
            filename, _ = QFileDialog.getOpenFileName(self, "会话文件", str(path),
                "图像与报告 (*.png *.jpg *.jpeg *.json *.yaml *.txt);;所有文件 (*)")
            if filename:
                self.show_file(filename)

    def show_file(self, filename):
        path = Path(filename)
        dialog = QDialog(self)
        dialog.setWindowTitle(path.name)
        dialog.resize(1000, 700)
        layout = QVBoxLayout(dialog)
        if path.suffix.lower() in (".png", ".jpg", ".jpeg"):
            import cv2
            image = cv2.imread(str(path))
            if image is None:
                raise ValueError("图像无法读取")
            view = ImageView()
            view.show_image(image)
        else:
            if path.stat().st_size > 2 * 1024 * 1024:
                raise ValueError("文本报告超过2 MB，请用编辑器打开")
            view = QPlainTextEdit()
            view.setReadOnly(True)
            view.setPlainText(path.read_text(encoding="utf-8"))
        layout.addWidget(view)
        dialog.show()
        self.file_dialog = dialog

    def new_session(self):
        root = Path(self.save_root.text()).expanduser()
        number = 1
        while (root / f"十相机双激光标定_{number:03d}").exists():
            number += 1
        name, accepted = QInputDialog.getText(self, "新建标定会话", "会话名称（也用于新文件夹名）",
                                             text=f"十相机双激光标定_{number:03d}")
        if not accepted:
            return
        name = _validated_title(name)
        if name in (".", "..") or name.endswith((".", " ")):
            raise ValueError("会话文件夹名无效")
        if (root / name).exists():
            raise ValueError("此会话名称已存在，请打开已有会话或使用新的名称")
        self.open_session(root / name, create=True)

    def rename_session(self):
        if self.session is None:
            raise ValueError("请先打开会话")
        name, accepted = QInputDialog.getText(self, "会话名称", "设置易读名称（历史文件路径保留）",
                                             text=session_title(self.session))
        if accepted:
            name = set_session_title(self.session, name)
            self.session_label.setText(name)
            self.notice("会话名称已保存")

    def open_catalog(self):
        if self.session is None:
            raise ValueError("请先打开会话")
        from .catalog_dialog import CatalogDialog
        previous = getattr(self, "catalog_dialog", None)
        if previous is not None:
            previous.close()
        self.catalog_dialog = CatalogDialog(self.session, self.show_file, self)
        self.catalog_dialog.show()

    def choose_save_root(self):
        path = QFileDialog.getExistingDirectory(self, "选择新会话保存根目录", self.save_root.text())
        if path:
            path = str(Path(path).expanduser().resolve())
            require_owned_session(Path(path) / "new-session")
            self.save_root.setText(path)
            self.save_root.setToolTip(path)
            self.settings.setValue("session_root", path)

    def choose_session(self):
        path = QFileDialog.getExistingDirectory(self, "选择含session.json的会话目录", self.save_root.text())
        if path:
            self.open_session(path)

    def restore_session(self, path=None):
        path = path or self.settings.value("last_session", "")
        if not path:
            self.notice("请打开已有会话，或新建会话开始标定")
            return False
        try:
            self.open_session(path)
        except (OSError, ValueError, KeyError) as exc:
            message = f"无法载入会话 {path}：{exc}。请使用顶栏文件夹打开已有会话。"
            self.notice(message)
            self.log(message)
            return False
        return True

    def open_session(self, path, create=False):
        import fcntl
        if self.busy or self.workers or self.lidar.active or self._handoff is not None or self.pending_capture is not None or self._snapshot_thread is not None:
            raise ValueError("先停止当前任务和设备再切换会话")
        session = Session(path, create=create)
        lock = (session.root / ".workbench.lock").open("a")
        try:
            fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            lock.close()
            raise ValueError("该会话已被另一工作台打开")
        if self._session_lock:
            self._session_lock.close()
        self._session_lock = lock
        for name in ("group_dialog","board_dialog","result_dialog","cloud_window","catalog_dialog"):
            dialog=getattr(self,name,None)
            if dialog:dialog.close()
        self.session = session
        self._display_cache.clear()
        self._visual_selection = None
        recover_transactions(session)
        self.session_label.setText(session_title(self.session))
        self.session_label.setToolTip(str(self.session.root))
        self.session_path.setText(str(self.session.root))
        self.session_path.setToolTip(str(self.session.root))
        self.square.setValue(self.session.data["board"]["square_mm"])
        self.load_profile()
        self.refresh_tables()
        self.update_guide()
        self.settings.setValue("last_session", str(session.root))
        self.settings.sync()
        self.notice("会话已载入")

    def save_board(self):
        if not self.session:
            raise ValueError("请先新建或打开会话")
        if self.session.data["intrinsics"] or any((self.session.root / "intrinsics").rglob("*.png")):
            raise ValueError("已有图像或结果，格距更改请新建会话")
        self.session.data["board"]["square_mm"] = self.square.value()
        self.session.save()
        self.notice("格距已保存")

    def controls(self, *_):
        workflow_busy=self.busy or self._snapshot_thread is not None
        self.tabs.setEnabled(self.session is not None and not workflow_busy)
        # Device discovery remains available before a session is created.
        if self.session is None:
            self.tabs.setEnabled(True)
            for i in range(1, self.tabs.count()):
                self.tabs.setTabEnabled(i, False)
        else:
            for i in range(self.tabs.count()):
                self.tabs.setTabEnabled(i, True)
        self.new_button.setEnabled(not workflow_busy)
        self.open_button.setEnabled(not workflow_busy)
        self.rename_session_button.setEnabled(self.session is not None and not workflow_busy)
        self.catalog_button.setEnabled(self.session is not None and not workflow_busy)
        self.cancel_button.setEnabled(self.process is not None)
        self.capture_button.setEnabled(self.visual_capture_ready())
        self.laser_edge.setEnabled(not self.busy)
        self.laser_camera.setEnabled(not self.busy)
        self.laser_mode.setEnabled(not self.busy)
        self.laser_model_choice.setEnabled(not self.busy and not self.lidar.active)
        provider_running=self._snapshot_thread is not None
        self.laser_capture_button.setEnabled(self.session is not None and not self.busy and not provider_running and self.lidar.active and bool(self.lidar.received) and self.laser_preview_ready())
        laser_owned=self._laser_preview_mode and bool(self.workers)
        self.laser_camera_button.setText("断开相机" if laser_owned else "连接相机")
        self.laser_camera_button.setEnabled(not self.busy and self._handoff is None and not provider_running and self.session is not None and self.devices_refreshed)

    def refresh_devices(self):
        if self.workers:
            raise ValueError("先断开本工作台相机再刷新")
        from .session import lidar_defaults
        profiles=dict(self.session.data["lidar"]) if self.session else lidar_defaults()
        def discover():
            sdk=self.sdk
            camera_error=""
            try:
                sdk=sdk or load_sdk(DEFAULT_MVS)
                if self.sdk is None:check(sdk.MvCamera.MV_CC_Initialize(),"initialize MVS")
                cameras=enumerate_cameras(sdk)
            except (RuntimeError,OSError) as exc:
                sdk=self.sdk
                cameras=[]
                camera_error=str(exc)
            return sdk,cameras,probe_lidars(profiles),camera_error
        def done(result):
            self.sdk,self.devices,self.lidar_discovered,self.camera_discovery_error=result
            self.devices_refreshed=True
            self.devices_enumerated.emit(self.devices)
            self.refresh_tables()
            count=sum(bool(v.get("found")) for v in self.lidar_discovered.values())
            self.notice(f"刷新完成：相机 {len(self.devices)} 台，激光雷达 {count} 台"+("；相机枚举失败："+self.camera_discovery_error if self.camera_discovery_error else ""))
        self.notice("正在枚举相机并核验两台激光雷达…")
        self.run_thread(discover,done)

    def refresh_changed_data(self):
        # Also notice external edits while the user stays on a page. Avoid any
        # reads of a partially written capture or an in-flight device handoff.
        if (self._shutdown or not self.session or not self.isVisible() or self.busy or
                self._snapshot_thread is not None or self.pending_capture is not None or
                self._handoff is not None):
            return
        try:
            changed = self._display_cache.check(self.session)
        except (OSError, ValueError, TypeError):
            changed = True
        if changed:
            self.refresh_tables()

    def refresh_tables(self):
        if self.session and not self.busy:
            from .session import digest
            try:
                if digest(self.session.path) != self.session._disk_sha:
                    updated = Session(self.session.root)
                    # External profile/result changes must not leave a delayed
                    # connection or a running device bound to the old inputs.
                    self._laser_preview_wanted = False
                    self._pending_laser_preview_camera = None
                    if self.workers or self._handoff is not None:
                        self.disconnect_cameras()
                    if self.lidar.active:
                        self.lidar.stop()
                    self.session = updated
                    self._display_cache.clear()
                    self.load_profile()
                    self.notice("会话文件已由外部更新，已重新载入；请核对设备和结果")
            except (OSError, ValueError, KeyError) as exc:
                self._display_cache.clear()
                self._laser_preview_wanted = False
                self._pending_laser_preview_camera = None
                if self.workers or self._handoff is not None:
                    self.disconnect_cameras()
                if self.lidar.active:
                    self.lidar.stop()
                row_values(self.tasks, [])
                row_values(self.quality_table, [])
                self.visual_groups = []
                self.scene_paths = []
                row_values(self.visual_data_table, [])
                row_values(self.scenes_table, [])
                row_values(self.measurements_table, [])
                self.graph_state.setText("会话文件异常·需重新打开")
                self.visual_count.setText("会话文件异常·需重新打开")
                self.scene_count.setText("会话文件异常·需重新打开")
                self.notice("会话文件异常，请重新打开会话：" + str(exc))
                self.controls()
                return
        found={entry["serial"]:entry for entry in self.devices} if self.devices_refreshed else {}
        rows=[]
        for camera,serial in CAMERAS.items():
            entry=found.get(serial)
            rows.append([camera,serial,entry.get("ip","—") if entry else "—",
                         "已发现" if entry else "枚举失败" if self.camera_discovery_error else "未发现" if self.devices_refreshed else "未刷新"])
        if self.session:
            for model,profile in self.session.data["lidar"].items():
                observed=self.lidar_discovered.get(model)
                current=bool(observed and observed.get("configured_ip")==profile["device_ip"] and observed.get("serial")==profile.get("serial"))
                online=bool(current and observed.get("found"))
                status="采集中" if online and self.lidar.active and self.lidar_model==model else "已发现" if online else "未发现" if current else "未刷新"
                rows.append([model,profile.get("serial","待核对"),observed["device_ip"] if online else "—",status])
        row_values(self.device_table, rows)
        for i, row in enumerate(rows):
            model = found.get(str(row[1]), {}).get("model", "MV-CS023-10GC" if row[0] in CAMERAS else row[0])
            self.device_table.item(i, 0).setToolTip(f"{row[0]} · {model}\n{row[1]}\nIP: {row[2]}")
        if not self.session:
            return
        # Presentation-only caches. Numerical operations keep using the real
        # Session and the existing SHA/revision/QA checks in their workers.
        index = self.tabs.currentIndex()
        try:
            self.refresh_page_tables(index, found)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            self._display_cache.clear()
            if index in (1, 2):
                names = list(CAMERAS) if index == 1 else [f"{a} - {b}" for a, b in EDGES]
                row_values(self.tasks, [[name, "—", "—", "文件异常·需重新检查"] for name in names])
                self.visual_groups = []
                row_values(self.visual_data_table, [])
                self.visual_count.setText("文件异常·需重新检查")
            elif index == 3:
                self.scene_paths = []
                row_values(self.scenes_table, [])
                self.scene_count.setText("文件异常·需重新检查")
            elif index == 4:
                row_values(self.quality_table, [["会话数据", "文件异常·需重新检查", str(exc)]])
            self.notice("刷新失败，原始数据已保留：" + str(exc))
            self.log(str(exc))
        self.graph_state.setText(self.visual_status())
        self.update_guide()
        self.controls()

    def refresh_page_tables(self, index, found):
        if index != 0:
            self._display_cache.check(self.session)
        if index in (1, 2):
            self.refresh_visual_tasks(found)
            self.refresh_visual_groups()
        elif index == 3:
            self.refresh_scenes()
            self.refresh_laser_versions()  # also refreshes the selected context
        elif index == 4:
            from .quality import reports, laser_states
            rows = self._display_cache.get("laser_quality", lambda:
                laser_states(self.session, reports(self.session)))
            row_values(self.quality_table, rows)
            row_values(self.measurements_table, [[f"{m['target']} ← {m['source']}", f"{m['distance_mm']:.2f}",
                m["measured_distance_mm"], f"{m['distance_difference_mm']:.2f}",
                f"{m.get('rotation_difference_deg', m.get('angle_difference_deg')):.3f}" if "rotation_difference_deg" in m or "angle_difference_deg" in m else "—",
                "范围内" if m["distance_within_tolerance"] and m.get("rotation_within_tolerance", True) else "需核对"]
                for m in self.session.data["measurements"]])

    def visual_task_rows(self):
        from .quality import reports, visual_state
        history = reports(self.session)
        rows = []
        if self.vision_mode.currentIndex() == 0:
            for c in CAMERAS:
                items = groups(self.session, "intrinsics", c, diagnostics=False)
                counts = [sum(g["role"]==role and not g["excluded"] and g["status"]=="完整" for g in items) for role in ("train", "validation")]
                rows.append([c, *counts, visual_state(self.session, c, history=history)])
        else:
            for a, b in EDGES:
                key = f"{a}_{b}"
                items = groups(self.session, "edges", key, diagnostics=False)
                counts = [sum(g["role"]==role and not g["excluded"] and g["status"]=="完整" for g in items) for role in ("train", "validation")]
                state = visual_state(self.session, key, pair=True, history=history)
                rows.append([f"{a} - {b}", *counts, state])
        return rows

    def refresh_visual_tasks(self, found):
        rows = self._display_cache.get(("visual_tasks", self.vision_mode.currentIndex()), self.visual_task_rows)
        row_values(self.tasks, rows)
        for i, row in enumerate(rows):
            names = [list(CAMERAS)[i]] if self.vision_mode.currentIndex() == 0 else EDGES[i]
            self.tasks.item(i, 0).setToolTip("\n".join(
                f"{c}: {CAMERAS[c]} · {found.get(CAMERAS[c], {}).get('model', 'MV-CS023-10GC')} · {found.get(CAMERAS[c], {}).get('ip', '未发现')}" for c in names))

    def visual_status(self):
        visual = self.session.data.get("visual") if self.session else None
        if not visual:
            return "视觉网络待求解 / 验收"
        status = "已冻结" if visual["frozen"] else "待验收冻结"
        if visual.get("topology") == "tree":
            missing = "、".join(visual["missing_edges"])
            return f"视觉网络{status} · 九边模式；{missing}未实测，独立闭环未验证"
        return f"视觉网络{status}"

    def selected_cameras(self):
        index = max(0, self.tasks.currentRow())
        return [list(CAMERAS)[index]] if self.vision_mode.currentIndex() == 0 else list(EDGES[index])

    def change_visual_task(self, *_):
        selection = (self.vision_mode.currentIndex(), tuple(self.selected_cameras()))
        if selection != self._visual_selection:
            # Stopping/cancelling happens synchronously even on a cache hit.
            # A delayed handoff must not connect the previous selection either.
            if self.workers or self._handoff is not None:
                self.disconnect_cameras()
            self._visual_selection = selection
        if self.session:
            self.refresh_tables()
        self.preview_panels[1].setVisible(self.vision_mode.currentIndex() == 1)
        self.graph_panel.setVisible(self.vision_mode.currentIndex() == 1)

    def connect_selected(self):
        labels,views,gains=self.preview_widgets()
        if self.workers:
            raise ValueError("上一次连接尚未释放")
        if not self.sdk:
            raise ValueError("请先在设备页刷新设备")
        for camera in self.preview_cameras():
            selected = next((d for d in self.devices if d["serial"] == CAMERAS[camera]), None)
            if selected is None:
                raise ValueError(f"{camera} 未发现")
            worker = CameraWorker(self.sdk, selected, self, preview_fps=30.)
            self.workers[camera] = worker
            self._camera_errors.pop(camera,None)
            self.last_keys.pop(camera,None)
            slot=self.preview_cameras().index(camera)
            labels[slot].setText(f"{camera} · 正在连接")
            views[slot].setText("正在连接相机…")
            worker.stream_started.connect(lambda serial, w=worker: self.started_camera(w))
            worker.stream_error.connect(lambda serial, message, w=worker: self.camera_stream_error(w, message))
            worker.finished.connect(lambda w=worker, c=camera: self.finished_camera(c, w))
            worker.start()
        self.controls()

    def started_camera(self, worker):
        labels,views,gains=self.preview_widgets()
        if not worker.active or getattr(worker, "stopping", False) is True or worker not in self.workers.values():
            return
        self.notice(f"已连接 {worker.serial}")
        for i, c in enumerate(self.preview_cameras()):
            if CAMERAS[c] == worker.serial:
                low, high, value = worker.gain()
                gains[i].blockSignals(True)
                gains[i].setRange(low, high)
                gains[i].setValue(value)
                gains[i].blockSignals(False)
                labels[i].setText(f"{c} · 已连接，等待首帧")
                views[i].setText("已连接，等待完整图像…")
        self.controls()

    def visual_capture_ready(self):
        if self._laser_preview_mode:return False
        if self.session is None or self.busy or self._handoff is not None or self.pending_capture is not None:
            return False
        now=time.monotonic()
        for camera in self.preview_cameras():
            worker=self.workers.get(camera)
            if worker is None or not worker.active or getattr(worker,"stopping",False) is True:
                return False
            shot=worker.latest_frame()
            if (shot is None or shot.serial!=CAMERAS[camera] or shot.generation!=worker.generation
                    or now-shot.received_monotonic>1 or shot.info.get("lost_packets",0)):
                return False
        return True

    def camera_stream_error(self, worker, message):
        labels,views,gains=self.preview_widgets()
        camera=next((c for c,w in self.workers.items() if w is worker),None)
        if camera is None:return
        self._camera_errors[camera]=str(message)
        self.notice(f"{camera} 采集异常：{message}")
        self.log(f"{camera} / {worker.serial}: {message}")
        for i,c in enumerate(self.preview_cameras()):
            if c==camera:
                labels[i].setText(f"{camera} · 采集异常")
                views[i].show_image(None)
                views[i].setText(f"相机采集异常\n{message}")
        self.controls()

    def finished_camera(self, camera, worker):
        labels,views,gains=self.preview_widgets()
        if self.workers.get(camera) is worker:
            self.workers.pop(camera)
            self.last_keys.pop(camera,None)
            for i,c in enumerate(self.preview_cameras()):
                if c==camera and camera not in self._camera_errors:
                    labels[i].setText(f"{camera} · 未连接")
                    views[i].show_image(None)
                    views[i].setText("相机已断开")
        worker.deleteLater()
        self.controls()
        if not self.workers and self.pending_capture:
            callback, self.pending_capture = self.pending_capture, None
            callback()
        elif not self.workers:
            QTimer.singleShot(0,self.resume_laser_preview)

    def disconnect_cameras(self):
        self._handoff = None
        labels,views,gains=self.preview_widgets()
        for worker in self.workers.values():
            # request_stop marks stopping synchronously; keep ownership until
            # finished, but do not reissue it on another tab/explicit disconnect.
            if getattr(worker, "stopping", False) is not True:
                worker.request_stop()
        for view in views:
            view.show_image(None)
        for label in labels:
            label.setText("未连接")
        self.last_keys.clear()

    def write_gain(self, index, value):
        cameras = self.preview_cameras()
        if index < len(cameras) and cameras[index] in self.workers:
            self.workers[cameras[index]].request_gain(value)

    def refresh_frames(self):
        labels,views,gains=self.preview_widgets()
        if not self.isVisible():
            return
        import time
        for i, camera in enumerate(self.preview_cameras()):
            worker = self.workers.get(camera)
            shot = worker.latest_frame() if worker else None
            if shot is not None and (shot.serial != CAMERAS[camera] or shot.generation != worker.generation):
                self.last_keys.pop(camera,None)
                views[i].show_image(None)
                views[i].setText("画面身份或连接代次不符，等待当前相机图像")
                continue
            if shot is None or time.monotonic() - shot.received_monotonic > 2:
                if worker:
                    self.last_keys.pop(camera,None)
                    views[i].show_image(None)
                    if camera in self._camera_errors:
                        text=f"采集异常：{self._camera_errors[camera]}"
                    elif worker.stopping:
                        text="正在断开相机…"
                    else:
                        text=f"等待完整图像；取帧超时 {worker.stats()['read_errors']} 次"
                    labels[i].setText(f"{camera} · {'连接中' if not worker.active else '等待画面'}")
                    views[i].setText(text)
                continue
            if shot.key != self.last_keys.get(camera):
                self.last_keys[camera] = shot.key
                self._camera_errors.pop(camera,None)
                views[i].show_image(shot.image)
                labels[i].setText(f"{camera} · {shot.image.shape[1]}×{shot.image.shape[0]}")
                labels[i].setToolTip(f"{camera} · {shot.serial}\n{worker.selected.get('model', '')} · {worker.selected.get('ip', '')}")
        ready=self.visual_capture_ready()
        laser_ready=bool(not self.busy and self.lidar.active and self.lidar.received and self.laser_preview_ready())
        if self.capture_button.isEnabled()!=ready or self.laser_capture_button.isEnabled()!=laser_ready:
            self.controls()

    def capture_visual(self):
        if self._laser_preview_mode:raise ValueError("请从内参或相机间外参页采集视觉标定图")
        cameras = self.selected_cameras()
        shots = {}
        for camera in cameras:
            worker = self.workers.get(camera)
            if not worker or not worker.active:
                raise ValueError("所选相机尚未连接")
            shot = worker.latest_frame()
            if shot is None or shot.generation != worker.generation:
                raise ValueError("尚无本次连接的完整画面")
            shots[camera] = shot
        role = self.role.currentData()
        session=self.session
        def completed(result):
            self._visual_select_id=(result.get("id",f"frame_{result['group']:06d}"),role)
            self.notice("采集完成；下方可双击查看或删除本组")
        self.run_thread(lambda: save_snapshots(session, cameras, shots, role, len(cameras) == 2),completed)

    def show_failed_board(self):
        root = self.session.root / "diagnostics/chessboard"
        files = sorted(p for camera in self.selected_cameras()
                       for p in root.glob(f"*/*_{CAMERAS[camera]}.png"))
        if not files:
            raise ValueError("当前相机没有保存的棋盘检测失败原图")
        latest = files[-1].parent
        failed = [p for p in files if p.parent == latest and not read_json(p.with_suffix(".json"))["detected"]]
        self.show_file(failed[0] if failed else files[-1])

    def solve_visual(self):
        self.run_vision("intrinsic" if self.vision_mode.currentIndex() == 0 else "stereo")

    def validate_visual(self):
        self.run_vision("validate_intrinsic" if self.vision_mode.currentIndex() == 0 else "validate_stereo")

    def run_vision(self, operation):
        cameras = self.selected_cameras()
        self.run_process("calibration_system.integrated_calibration.workbench.vision", [operation, "--session", str(self.session.root),
            "--first", cameras[0], "--second", cameras[-1]])

    def import_visual(self):
        path, _ = QFileDialog.getOpenFileName(self, "导入当前任务结果", "", "JSON (*.json)")
        if path:
            cameras = self.selected_cameras()
            if len(cameras) == 1:
                self.session.import_intrinsic(cameras[0], path)
            else:
                self.session.import_stereo(*cameras, path)
            self.refresh_tables()

    def laser_selection(self):
        return self.laser_camera.currentData(),self.laser_model_choice.currentData(),self.laser_mode.currentData()

    def select_legacy_laser(self, *_):
        camera,model,mode = self.laser_edge.currentData()
        if self.busy:return
        if self.lidar.active and self.lidar_model != model:
            self.notice("请先停止当前雷达，再切换另一台雷达")
            return
        for field,value in ((self.laser_camera,camera),(self.laser_model_choice,model),(self.laser_mode,mode)):
            field.blockSignals(True);field.setCurrentIndex(field.findData(value));field.blockSignals(False)
        self.change_laser_task()

    def change_laser_task(self, *_):
        if self.busy:return
        self.load_profile()
        if self.session and not self.lidar.active:
            self.pointcloud.set_points([])
            self.pointcloud.set_source_label("LIVE", self.session.data["lidar"][self.laser_selection()[1]]["frame"])
        if self.laser_selection()[2] == "check":
            self.laser_role.setCurrentIndex(1)
        self.laser_role.setEnabled(self.laser_selection()[2] == "primary")
        if self.tabs.currentIndex() == 3:
            self.refresh_scenes()
            self.refresh_laser_versions()
        if self._laser_preview_mode and self._laser_preview_wanted and set(self.workers)!={self.laser_selection()[0]}:
            self._pending_laser_preview_camera=self.laser_selection()[0]
            if self.workers:self.disconnect_cameras()
            else:QTimer.singleShot(0,self.resume_laser_preview)

    def load_profile(self):
        if not self.session:
            return
        profile = self.session.data["lidar"][self.laser_selection()[1]]
        for key, field in self.profile_fields.items():
            value = profile.get(key, "") or (device_defaults(self.laser_selection()[1])["serial"] if key == "serial" else "")
            field.setText(str(value))
            field.setToolTip(str(value))
            field.setCursorPosition(0)
        evidence = self.session.data.get("lidar_identity", {}).get(self.laser_selection()[1])
        self.lidar_identity_status.setText(
            f"上次实测SN {evidence['serial']} · {evidence['read_at']}" if evidence and
            evidence["device_ip"] == profile["device_ip"] and evidence["host_ip"] == profile["host_ip"]
            else "登记设备 · 启动时自动核验SN")
        if not self.lidar.active and not len(self.pointcloud.points):
            self.pointcloud.set_source_label("LIVE", profile["frame"])
        qt = self.laser_selection()[1] == "QT128"
        self.profile_fields["firetimes"].setEnabled(qt or bool(profile.get("firetimes")))
        self.profile_file_buttons["firetimes"].setEnabled(qt or bool(profile.get("firetimes")))
        self.profile_fields["firetimes"].setPlaceholderText("QT128必需，已带入原上位机文件" if qt else "AT128当前配置无需此文件")
        self.profile_fields["firetimes"].setToolTip(
            "激光束发射时序校正文件，不是采集时间或保存文件" if qt else "AT128沿用原上位机配置，默认留空")
        self.profile_confirmed.setChecked(bool(profile.get("confirmed")))
        self.refresh_laser_context()

    def refresh_laser_context(self, *_):
        if not self.session or not hasattr(self, "laser_camera_info"):
            return
        camera, model, _ = self.laser_selection()
        self.laser_cloud_label.setText(f"{model} · 点云预览")
        serial = CAMERAS[camera]
        found = next((d for d in self.devices if d["serial"] == serial), None)
        details = f"{camera} · {serial}"
        if found:
            details += f" · {found['ip']}"
        try:
            path = self.session.intrinsic(camera)
            data = read_json(path)
            details += f" · {data['image_width']}×{data['image_height']}"
            self.laser_intrinsic_info.setText(str(path))
            self.laser_intrinsic_info.setToolTip(str(path))
            self.laser_intrinsic_status.setText(f"已载入 · {data['image_width']}×{data['image_height']}")
            self.laser_intrinsic_status.setToolTip(f"{camera} · {serial}\n双击采集组查看图像；完整内参文件见设备与标定设置")
        except (ValueError, OSError, KeyError):
            self.laser_intrinsic_info.setText("尚未登记本轮内参")
            self.laser_intrinsic_status.setText("尚未登记本轮内参")
        self.laser_camera_info.setText(camera + (f" · {found['ip']}" if found else ""))
        self.laser_camera_info.setToolTip(details)
        self.laser_camera.setToolTip(details)
        self.laser_model_choice.setToolTip(f"{model} · {self.session.data['lidar'][model].get('serial','未核验')} · {self.session.data['lidar'][model].get('frame','')}")
        self.laser_edge.setToolTip(f"{camera}: {serial} · {model}\n雷达SN: {self.session.data['lidar'][model]['serial']}")
        self.laser_visual_info.setText(self.visual_status() + ("；局部独立标定无需冻结整圈视觉网络" if self.laser_selection()[2]=="primary" else "；检查使用当前激活结果，不重新拟合"))
        output = self.session.root / "laser" / f"{camera}_{model}" / self.laser_role.currentData()
        self.laser_output.setText(str(output))
        self.laser_output.setToolTip(str(output))

    def browse_file(self, field):
        path, _ = QFileDialog.getOpenFileName(self, "选择设备文件", field.text())
        if path:
            field.setText(path)

    def save_profile(self, require_confirmation=True):
        import ipaddress
        import re
        if self.lidar.active:
            raise ValueError("先停止本工作台雷达再修改配置")
        if require_confirmation and not self.profile_confirmed.isChecked():
            raise ValueError("请确认使用该雷达已配置的校正文件")
        profile = {key: field.text().strip() for key, field in self.profile_fields.items()}
        model = self.laser_selection()[1]
        old = self.session.data["lidar"][model]
        profile["serial"] = old.get("serial") or device_defaults(model)["serial"]
        if not old.get("serial") and any((self.session.root / "laser").glob(f"*_{model}/*/scene_*")):
            raise ValueError("旧会话已有缺少雷达SN的场景，请保留原数据并新建会话，不自动改写身份")
        for key in ("device_ip", "host_ip"):
            ipaddress.IPv4Address(profile[key])
        for key in ("port", "source_port"):
            profile[key] = int(profile[key])
            if not 0 <= profile[key] <= 65535 or (key == "port" and profile[key] == 0):
                raise ValueError("端口范围无效")
        if not re.fullmatch(r"[a-zA-Z][a-zA-Z0-9_/]*", profile["frame"]) or not re.fullmatch(r"/[a-zA-Z][a-zA-Z0-9_/]*", profile["topic"]):
            raise ValueError("话题或frame格式无效")
        if model == "QT128" and not profile["firetimes"]:
            raise ValueError("QT128缺少发射时序校正文件，请恢复原上位机的设备配置")
        profile["confirmed"] = self.profile_confirmed.isChecked()
        profile_snapshot(profile)
        self.session.data["lidar"][model] = profile
        self.session.save()
        self.notice("雷达配置已保存")

    def read_lidar_identity(self, start=False):
        if self.lidar.active:
            raise ValueError("先停止本工作台正在使用的雷达")
        self.save_profile(require_confirmation=start)
        model = self.laser_selection()[1]
        profile = dict(self.session.data["lidar"][model])
        self.lidar_identity_status.setText("正在读取设备信息")
        self.run_thread(lambda: read_identity(model, profile),
            lambda value: self.apply_lidar_identity(model, value, start))

    def apply_lidar_identity(self, model, identity, start=False):
        from .session import stamp
        identity = dict(identity, read_at=stamp())
        self.lidar_discovered[model]=dict(found=True,identity=identity,device_ip=identity["device_ip"],
            configured_ip=identity["device_ip"],serial=identity["serial"])
        self.session.data.setdefault("lidar_identity", {})[model] = identity
        self.session.save()
        self.load_profile()
        if start:
            self.start_lidar_profile(model)

    def start_lidar(self):
        if not self.devices_refreshed:raise ValueError("请先刷新设备，核对相机和激光雷达")
        self.read_lidar_identity(start=True)

    def start_lidar_profile(self, model):
        p = self.session.data["lidar"][model]
        self.lidar_model = model
        self.pointcloud.set_source_label("LIVE", p["frame"])
        self.lidar.start(p["device_ip"], p["host_ip"], p["port"], p["source_port"], p["correction"],
            model=model, firetimes=p["firetimes"], topic=p["topic"], frame_id=p["frame"],
            node_name="calibration_" + model.lower())
        self._laser_preview_wanted=True
        QTimer.singleShot(0,self.auto_start_laser_camera)

    def lidar_frame(self, frame):
        self.pointcloud.set_points(frame.get("points", []))
        self.pointcloud.set_stream_state("stale" if frame.get("stale") else "online")

    def capture_laser(self):
        if not self.lidar.active or self.lidar_model != self.laser_selection()[1] or not self.lidar.received:
            raise ValueError("请先启动并接收到当前雷达点云")
        camera,model,_ = self.laser_selection()
        self.session.intrinsic(camera, require_current=True)
        if self._laser_preview_mode and self.laser_preview_ready():
            self.run_laser("capture")
        elif self.workers:
            self.pending_capture = lambda: self.action(lambda: self.run_laser("capture"))
            self.disconnect_cameras()
        else:
            self.run_laser("capture")

    def run_laser(self, operation, *, all_scenes=False, only_validation=False):
        camera, model, kind = self.laser_selection()
        if operation == "solve" and self.laser_selection()[2] != "primary":
            raise ValueError("检查连接只允许固定外参验证，不写入主链")
        if operation in ("solve", "validate"):
            pending = self.pending_boards(only_validation=operation == "validate")
            if pending:
                self.notice("先自动提取未确认板面，逐组确认后再次求解或验证")
                self.run_laser("roi", all_scenes=True, only_validation=operation == "validate")
                return
        args = [operation, "--session", str(self.session.root), "--camera", camera, "--model", model,
                "--role", self.laser_role.currentData()]
        selected_version=self.laser_version.currentData()
        local_candidate=kind=="primary" and selected_version!="__active__"
        if operation=="capture" and self._laser_preview_mode and self.laser_preview_ready():
            folder=self.new_snapshot_input()
            args.extend(["--snapshot-input",str(folder)])
        mode = ("solve" if operation=="solve" else
                "candidate" if local_candidate else "active" if operation=="project" else "check")
        if operation in ("solve","validate","project"):
            args.extend(["--mode",mode])
            version=self.laser_version.currentData()
            if version and version!="__active__" and mode=="candidate":args.extend(["--version",version])
        if operation == "project" or (operation == "roi" and not all_scenes):
            args.extend(["--scene", str(self.selected_scene())])
        if only_validation:
            args.append("--validation-only")
        self.run_process("calibration_system.integrated_calibration.workbench.lidar_jobs", args)

    def toggle_roi_panel(self, expanded):
        self.laser_config_scroll.setVisible(expanded)
        self.laser_settings.setVisible(expanded)
        self.profile_panel.setVisible(expanded)
        self.roi_panel.setVisible(expanded)
        if expanded:
            # The paired ROI editors must fit at their natural width, including
            # signed values and decimals. A fixed 270px sidebar is too narrow
            # with fallback fonts. Reserve the vertical scrollbar as well so
            # opening it cannot clip the right endpoint or force hidden overflow.
            scroll = self.laser_config_scroll
            content_width = scroll.widget().minimumSizeHint().width()
            scroll.setMinimumWidth(max(270, content_width +
                                       scroll.verticalScrollBar().sizeHint().width() +
                                       2 * scroll.frameWidth()))
        self.roi_toggle.setArrowType(Qt.DownArrow if expanded else Qt.RightArrow)

    def board_status(self, scene):
        from .roi_jobs import load_proposals, validate_confirmed
        camera, model, _ = self.laser_selection()
        try:
            capture = scene / "capture_result.json"
            from .dataset import _display_read
            if not capture.exists() or _display_read(capture).get("status") != "CAPTURE_OK_NOT_CALIBRATED":
                return "采集未完成"
            path = scene / "fast_calib_roi.json"
            if path.exists() and read_json(path).get("reviewed"):
                validate_confirmed(self.session, camera, model, scene, read_json(path))
                return "已确认"
            if (scene / "board_detection.json").exists():
                report, _, _ = load_proposals(self.session, camera, model, scene)
                return "待确认" if report["candidates"] else "未检出"
        except FileNotFoundError:
            return "文件缺失"
        except (OSError, ValueError, KeyError, IndexError, TypeError) as exc:
            self._board_errors = getattr(self,"_board_errors",{})
            self._board_errors[str(scene)]=str(exc)
            return "输入版本变化" if any(t in str(exc) for t in ("变化","版本","来源")) else "文件或检测异常"
        return "待提取"

    def pending_boards(self, *, only_validation=False):
        result = []
        for scene in self.scene_paths:
            if only_validation and scene.parent.name != "validation":
                continue
            if ((scene / "selection.json").exists() and read_json(scene / "selection.json").get("excluded")):
                continue
            if self.board_status(scene) != "已确认":
                result.append(scene)
        return result

    def prepare_selected_board(self):
        from .roi_jobs import load_proposals
        scene = self.selected_scene()
        if self.board_status(scene) == "采集未完成":
            raise ValueError("所选组采集未完成，不能提取板面。原始文件已保留，请查看采集列/日志并重新采集完整组。")
        camera, model, _ = self.laser_selection()
        try:
            load_proposals(self.session, camera, model, scene)
        except (OSError, ValueError, KeyError, IndexError, TypeError):
            self.run_laser("roi")
            return
        self.review_board(scene)

    def review_board(self, scene):
        from .board_review import BoardReview, load_review
        camera, model, _ = self.laser_selection()
        def show(data):
            self.board_dialog = BoardReview(self.session, camera, model, scene, data, self)
            self.board_dialog.accepted.connect(self.refresh_scenes)
            self.board_dialog.show()
        self.run_thread(lambda: load_review(self.session, camera, model, scene), show)

    def refresh_scenes(self):
        old = None
        if self.scene_paths and 0<=self.scenes_table.currentRow()<len(self.scene_paths):
            old=self.scene_paths[self.scenes_table.currentRow()]
        self.scene_paths = []
        if not self.session:return
        camera,model,_=self.laser_selection()
        items=groups(self.session,"laser",f"{camera}_{model}")
        rows=[]
        valid = {"train": 0, "validation": 0}
        pending = excluded = 0
        for item in items:
            scene=self.session.root/item["paths"][0]
            self.scene_paths.append(scene)
            self._board_errors = getattr(self, "_board_errors", {})
            self._board_errors.pop(str(scene), None)
            state = self.board_status(scene)
            if item["excluded"]:
                excluded += 1
            elif state == "已确认":
                valid[item["role"]] += 1
            else:
                pending += 1
            rows.append(["训练" if item["role"]=="train" else "独立测试",item.get("label",item["id"]),
                         state,("已排除 · " if item["excluded"] else "")+item["status"]])
        row_values(self.scenes_table,rows)
        if old in self.scene_paths:self.scenes_table.selectRow(self.scene_paths.index(old))
        for i,scene in enumerate(self.scene_paths):
            self.scenes_table.item(i,1).setToolTip(str(scene))
            reason=items[i]["error"] or getattr(self,"_board_errors",{}).get(str(scene),"")
            if reason:
                self.scenes_table.item(i,2).setToolTip(reason)
                self.scenes_table.item(i,3).setToolTip(reason)
        self.scene_count.setText(f"已确认训练 {valid['train']}/6 · 独立测试 {valid['validation']}/2 · 待处理 {pending} · 已排除 {excluded}")

    def selected_scene(self):
        index = self.scenes_table.currentRow()
        if index < 0 or index >= len(self.scene_paths):
            raise ValueError("请选择一组已采集场景")
        return self.scene_paths[index]

    def select_scene(self):
        if self.scenes_table.currentRow()<0:return
        self.roi_reviewed.setChecked(False)
        path=self.selected_scene()/"fast_calib_roi.json"
        if path.exists():
            try:
                roi=read_json(path)
                if not isinstance(roi,dict):raise ValueError("ROI文件不是JSON对象")
                for name,field in self.roi_fields.items():
                    if name in roi:field.setValue(float(roi[name]))
            except (ValueError,OSError,TypeError) as exc:
                self.notice("板面元信息异常，可查看或删除本组："+str(exc))

    def save_roi(self):
        if not self.roi_reviewed.isChecked():
            raise ValueError("请先核对板面ROI")
        roi = {key: field.value() for key, field in self.roi_fields.items()}
        if any(roi[f"{a}_min"] >= roi[f"{a}_max"] for a in "xyz"):
            raise ValueError("ROI最大值必须大于最小值")
        roi["reviewed"] = True
        from .roi_jobs import save_roi
        save_roi(self.selected_scene(), dict(roi, method="manual_bounds"))
        self.refresh_scenes()

    def toggle_scene(self):
        self.mutate_group(toggle_group,self.scene_group())

    def load_scene_cloud(self):
        if self.lidar.active:
            raise ValueError("先停止实时雷达，再查看离线场景")
        scene = self.selected_scene()
        model = self.laser_selection()[1]
        def load():
            from .cloud_compare import read_cloud
            xyz = read_cloud(self.session, next((scene / "pointcloud").glob("*.db3")), model)
            return np.column_stack([xyz, np.full(len(xyz), 150)]).tolist()
        self.pointcloud.set_source_label("PLAYBACK", self.session.data["lidar"][model]["frame"])
        self.run_thread(load, lambda points: self.lidar_frame(dict(points=points)))

    def compare_measurement(self):
        mode = self.measure_rotation.currentData()
        result = compare(self.session, self.measure_target.currentText(), self.measure_source.currentText(),
            self.measured_distance.value(), self.measure_note.text(), self.distance_tolerance.value(),
            [w.value() for w in self.rpy] if mode != "none" else None,
            self.angle_tolerance.value() if mode != "none" else None, mode, self.measure_mounts)
        self.result_text.setPlainText(json.dumps(result, indent=2, ensure_ascii=False))
        self.refresh_tables()

    def load_mounts(self):
        path, _ = QFileDialog.getOpenFileName(self, "选择机械基准变换JSON", "", "JSON (*.json)")
        if not path:
            return
        data = read_json(path)
        if data["target"] != self.measure_target.currentText() or data["source"] != self.measure_source.currentText():
            raise ValueError("机械基准文件设备对不符")
        from .geometry import transform
        for name in ("target_mount", "source_mount"):
            transform(data[name])
        self.measure_mounts = data
        self.notice("已载入机械基准；平移单位米")

    def show_results(self):
        self.result_text.setPlainText(json.dumps(dict(poses=all_poses(self.session),
            laser=self.session.data["laser"], visual=self.session.data["visual"]), indent=2, ensure_ascii=False))

    def show_dual_cloud(self):
        first, _ = QFileDialog.getOpenFileName(self, "选择AT场景内的db3", str(self.session.root), "ROS bag (*.db3)")
        if not first:
            return
        second, _ = QFileDialog.getOpenFileName(self, "选择QT场景内的db3", str(self.session.root), "ROS bag (*.db3)")
        if not second:
            return
        from .cloud_compare import compare_clouds
        poses = all_poses(self.session)
        self.run_thread(lambda: compare_clouds(self.session, first, second, relative(poses, "QT128", "AT128")), self.open_cloud_comparison)

    def open_cloud_comparison(self, result):
        from .cloud_compare import CloudComparison
        self.cloud_window = CloudComparison(result, self)
        self.cloud_window.show()

    def export_results(self):
        self.run_thread(lambda: export_bundle(self.session), lambda path: self.notice("已导出待验收结果包：" + path))

    def run_thread(self, function, done=None):
        if self.busy:
            raise ValueError("已有任务运行中")
        self.busy = True
        thread = Task(function, self)
        self.thread = thread
        self._thread_context = dict(id=uuid.uuid4().hex,session=str(self.session.root) if self.session else None,started=time.monotonic())
        thread.completed.connect(lambda result: self.thread_done(result, done) if self.thread is thread else None)
        thread.failed.connect(lambda message: self.thread_failed(message) if self.thread is thread else None)
        thread.finished.connect(self.thread_finished)
        self.controls()
        thread.start()

    def thread_done(self, result, done):
        if done:
            self.action(lambda: done(result))
        else:
            self.log(json.dumps(result, ensure_ascii=False, default=str))

    def thread_failed(self, message):
        self.log(message)
        self.notice(message)
        self._visual_select_latest=True
        if self.lidar_identity_status.text() == "正在读取设备信息":
            self.lidar_identity_status.setText("设备信息读取失败，检查供电和PTC网络后重试")

    def thread_finished(self):
        thread, self.thread = self.thread, None
        self.busy = False
        self._thread_context = None
        thread.deleteLater()
        self.refresh_tables()
        self.controls()

    def run_process(self, module, arguments):
        if self.busy or self._snapshot_thread is not None:
            raise ValueError("已有任务运行中")
        self.busy = True
        self._job_context = dict(id=uuid.uuid4().hex,session=str(self.session.root),
            laser=self.laser_selection(),role=self.laser_role.currentData(),started=time.monotonic())
        self._stdout_tail = ""
        self._process_job = (module, list(arguments))
        self.process = QProcess(self)
        self.process.setProcessChannelMode(QProcess.MergedChannels)
        self.process.setWorkingDirectory(str(ROOT))
        env = QProcessEnvironment.systemEnvironment()
        env.insert("OPENBLAS_NUM_THREADS", "1")
        env.insert("LD_LIBRARY_PATH", ":".join(p for p in env.value("LD_LIBRARY_PATH").split(":") if "/MVS" not in p))
        self.process.setProcessEnvironment(env)
        self.process.readyReadStandardOutput.connect(self.read_process)
        process=self.process
        self.process.finished.connect(lambda code,state: self.process_finished(code,state) if self.process is process else None)
        self.process.errorOccurred.connect(self.process_error)
        self.process.start("/usr/bin/setsid", [sys.executable, "-m", module, *arguments])
        self.notice("任务运行中；可从顶栏停止。激光录制约10秒，连接与板面提取另需时间")
        self.controls()

    def read_process(self):
        if self.process:
            text=bytes(self.process.readAllStandardOutput()).decode("utf-8", "replace")
            self.log(text)
            self._stdout_tail+=text
            lines=self._stdout_tail.split("\n")
            self._stdout_tail=lines.pop()[-8192:]
            for line in lines:
                if line.startswith("AGPS_PROGRESS "):
                    try:
                        value=json.loads(line[len("AGPS_PROGRESS "):])
                        stage={"waiting_cloud":"等待当前雷达点云","recording":"记录完整点云","image_requested":"采集当前相机原图","writing":"保存与校验文件","complete":"采集完成","failed":"采集未完成"}.get(value.get("stage"),"处理中")
                        self.task_progress.setText(f"{value.get('camera','')} / {value.get('model','')} · {stage} · {value.get('seconds',0):.1f}秒 · 点云 {value.get('frame_count',0)} 帧 · 原图{'已保存' if value.get('image_captured') else '等待中'}")
                        self.task_progress.show()
                        if value.get("stage")=="image_requested":
                            self.provide_capture_image(value)
                    except (ValueError,TypeError,OSError) as exc:
                        self.log("采集进度 / 相机应答异常："+str(exc))

    def update_job_progress(self):
        if not self.busy:
            self.task_progress.hide();return
        context=self._job_context if self.process is not None else getattr(self,"_thread_context",None)
        if context:
            elapsed=time.monotonic()-context["started"]
            self.task_progress.setToolTip(f"后台任务已运行 {elapsed:.1f} 秒；停止任务不会删除已保存的原始数据")
            if not self.task_progress.isVisible():
                self.task_progress.setText("后台处理中；采集、完整点云加载和计算期间请等待，可从顶栏停止采集任务")
                self.task_progress.show()

    def process_finished(self, code, *_):
        if self.process is None:
            return
        self.read_process()
        process, self.process = self.process, None
        job, self._process_job = self._process_job, None
        if job and job[1] and job[1][0]=="capture":
            self.cleanup_snapshot_input()
        context,self._job_context=self._job_context,None
        self.busy = False
        if context and self.session and str(self.session.root)!=context["session"]:
            if process:process.deleteLater()
            self.log("忽略其他会话的旧任务完成回调")
            self.controls()
            return
        if context:
            for field,value in zip((self.laser_camera,self.laser_model_choice,self.laser_mode),context["laser"]):
                field.blockSignals(True);field.setCurrentIndex(field.findData(value));field.blockSignals(False)
            self.laser_role.blockSignals(True)
            self.laser_role.setCurrentIndex(self.laser_role.findData(context["role"]))
            self.laser_role.blockSignals(False)
        if process:
            process.deleteLater()
        if self.session:
            self.session = Session(self.session.root)
        if code==0 and job and job[1] and job[1][0]=="solve":
            self._select_latest_candidate=True
        self.refresh_tables()
        self.controls()
        self.notice("任务完成，请查看结果与验收状态" if code == 0 else f"任务失败（{code}），请检查日志")
        if job and job[0] == "calibration_system.integrated_calibration.workbench.lidar_jobs":
            arguments = job[1]
            operation = arguments[0]
            if code != 0:
                if operation=="capture":
                    role=arguments[arguments.index("--role")+1]
                    captured=[p for p in self.scene_paths if p.parent.name==role]
                    if captured:self.scenes_table.selectRow(self.scene_paths.index(captured[-1]))
                    self.notice("采集未完成，已有数据保留；可查看最近一组或删除后重拍")
                return
            if operation == "capture":
                role = arguments[arguments.index("--role") + 1]
                captured = [p for p in self.scene_paths if p.parent.name == role]
                if captured:
                    self.scenes_table.selectRow(self.scene_paths.index(captured[-1]))
                    self.action(self.prepare_selected_board)
            elif operation == "roi":
                pending = self.pending_boards(only_validation="--validation-only" in arguments)
                scene = (Path(arguments[arguments.index("--scene") + 1]) if "--scene" in arguments
                         else next((p for p in pending if self.board_status(p) == "待确认"), None))
                self.notice("板面提取完成，请逐组查看并确认；尚未进行FAST求解")
                if scene is not None:
                    self.action(lambda: self.review_board(scene))
                elif pending:
                    self.notice("未检出可确认的完整四孔板，请选择未检出组查看原图和点云；尚未进行FAST求解")
            elif operation == "project":
                self.notice("投影完成，正在打开所选组；全场景点仍包含遮挡背景")
                self.action(self.preview_scene)

    def process_error(self, error):
        if self.process:
            self.log(self.process.errorString())
            if error == QProcess.FailedToStart:
                self.process_finished(-1)

    def cancel_job(self):
        if self.process and self.process.state() != QProcess.NotRunning:
            try:
                os.killpg(int(self.process.processId()), signal.SIGINT)
            except ProcessLookupError:
                pass
            process = self.process
            def force_stop():
                if self.process is process and process.state() != QProcess.NotRunning:
                    try:
                        os.killpg(int(process.processId()), signal.SIGKILL)
                    except ProcessLookupError:
                        pass
            QTimer.singleShot(5000, force_stop)

    def closeEvent(self, event):
        if self.busy or self._snapshot_thread is not None:
            self.notice("请先停止任务，等待文件和设备释放")
            event.ignore()
            return
        self.disconnect_cameras()
        for worker in list(self.workers.values()):
            if not worker.wait(2000):
                event.ignore()
                return
        self.lidar.shutdown()
        self.sdk = None
        if self._session_lock:
            self._session_lock.close()
            self._session_lock = None
        event.accept()
