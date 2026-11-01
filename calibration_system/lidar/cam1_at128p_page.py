"""Selectable-camera and AT128P FAST-Calib workflow page."""

from __future__ import annotations

import os
import json
import math
import shlex
import signal
from datetime import datetime
from pathlib import Path

import cv2
from PyQt5.QtCore import QProcess, QProcessEnvironment, QTimer, QUrl, Qt, pyqtSignal
from PyQt5.QtGui import QDesktopServices, QImage, QPixmap
from PyQt5.QtWidgets import (
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QSlider,
    QSpinBox,
    QSplitter,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from calibration_system.camera.hikrobot_capture import (
    DEFAULT_MVS,
    camera_metadata,
    check,
    enumerate_cameras,
    grab_frame,
    load_sdk,
    select_camera,
)
from calibration_system.lidar.controller import DRIVER_ROOT, LidarController
from calibration_system.lidar.view import PointCloudView
from calibration_system.lidar.presentation import lidar_status_presentation
from calibration_system.ui.components import Panel, SectionHeader, SharedLogProxy, ViewportLayout
from calibration_system.ui.shared_logging import LogLevel, LogSource
from tools.cam1_at128p.camera_identity import validate_capture_session, validate_session_identity


PROJECT_ROOT = Path(__file__).resolve().parents[2]
TOOL_DIR = PROJECT_ROOT / "tools" / "cam1_at128p"
DOC_PLAN = PROJECT_ROOT / "docs" / "calibration" / "cam1_AT128P_capture_plan_18_groups.md"
DOC_HANDOFF = (
    PROJECT_ROOT / "docs" / "calibration" /
    "cam1_AT128P_FASTCalib_handoff_20260922.md"
)
BASELINE_RESULT_DIR = PROJECT_ROOT / "data" / "lidar" / "cam1_at128p_FASTCalib_session02"
DEFAULT_ADAPTER = TOOL_DIR / "fast_calib_offline"
DEFAULT_DRIVER_SCRIPT = Path.home() / "lidar_radar_drive_ubuntu22.04" / "scripts" / "start.sh"
DEFAULT_CORRECTION = (
    DRIVER_ROOT / "SDK" / "correction" / "angle_correction" /
    "AT128P_192.168.1.202_Angle_Correction.dat"
)


class Cam1At128pCalibPage(QWidget):
    """Native Qt workflow; historical tool paths remain backward compatible."""

    status = pyqtSignal(str)
    active_changed = pyqtSignal(bool)
    camera_frame = pyqtSignal(str, object)
    presentation_changed = pyqtSignal()
    devices_enumerated = pyqtSignal(object)

    def __init__(self, parent=None, log_bus=None, initial_session=None):
        super().__init__(parent)
        self.setObjectName("camLidarPage")
        self.setMinimumSize(0, 0)
        self.log = SharedLogProxy(log_bus, LogSource.LIDAR) if log_bus else None
        self.preview_process = None
        self.operation_process = None
        self.solver_window_process = None
        self.preview_stopping = False
        self.operation_name = None
        self.result_path = None
        self._result_from_output = None
        self.camera_sdk = None
        self.owns_camera_sdk = False
        self.camera = None
        self.camera_devices = []
        self.camera_selected = None
        self._selection_serial = None
        self.camera_original_trigger_mode = None
        self.camera_gain_min = 0.0
        self.camera_gain_max = 1.0
        self.setting_camera_gain = False
        self.last_camera_gain_requested = None
        self.camera_timer = QTimer(self)
        self.camera_timer.setInterval(50)
        self.camera_timer.timeout.connect(self.update_camera_frame)
        self.lidar_controller = LidarController(self)
        self.lidar_active = False
        self._last_lidar_status = ""

        default_session = (
            Path(initial_session).expanduser() if initial_session else
            Path.home() / "camera_lidar_calibration" /
            ("session_" + datetime.now().strftime("%Y%m%d_%H%M%S"))
        )
        self.session = QLineEdit(str(default_session))
        self.intrinsics = QLineEdit()
        self.intrinsics.setPlaceholderText("选择与目标相机序列号匹配的内参 JSON")
        self.roi_source = QLineEdit(str(default_session / "calibration_results"))
        self.adapter = QLineEdit(str(DEFAULT_ADAPTER))
        self.driver_script = QLineEdit(str(DEFAULT_DRIVER_SCRIPT))
        for edit in (self.session, self.intrinsics, self.roi_source,
                     self.adapter, self.driver_script):
            edit.setCursorPosition(0)
        self.holdout = QSpinBox()
        self.holdout.setRange(0, 50)
        self.holdout.setValue(6)

        layout = ViewportLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(10)

        self._build_hero(layout)
        self._build_context_summary(layout)
        self._build_workspace(layout)
        self._connect_signals()
        self.refresh_summary()
        self._set_state("neutral", "外参工具就绪")
        self._update_buttons()
        QTimer.singleShot(0, self.refresh_camera_devices)

    def _build_hero(self, parent_layout):
        hero = Panel(self, "fastCalibHero")
        hero_layout = QHBoxLayout(hero)
        hero_layout.setContentsMargins(10, 4, 10, 4)
        hero_layout.setSpacing(10)

        detail = QLabel("相机 × AT128P")
        detail.setObjectName("fastCalibHint")
        hero_layout.addWidget(detail)

        self.state_label = QLabel()
        self.state_label.setObjectName("fastCalibState")
        self.state_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        self.state_label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        self._state_text = ""
        hero_layout.addWidget(self.state_label, 1)
        parent_layout.addWidget(hero)

    def _build_context_summary(self, parent_layout):
        """Build the at-a-glance calibration context used by the workbench.

        This row deliberately contains *descriptive state*, rather than another
        set of controls.  A calibration operator should be able to confirm the
        selected physical camera, scene, frame direction and quality before
        pressing an action button.  Values are updated by ``refresh_summary``
        and selection/stage signals, so the row remains truthful when no
        hardware is connected.
        """
        panel = Panel(self, "fastCalibContextPanel")
        panel.setMinimumSize(0, 0)
        layout = QGridLayout(panel)
        layout.setContentsMargins(10, 7, 10, 7)
        layout.setHorizontalSpacing(8)
        layout.setVerticalSpacing(4)

        self.context_values = {}
        self.context_details = {}
        context_specs = (
            ("camera", "当前相机", "未选择", "请从设备列表选择真实序列号"),
            ("scene", "当前场景", "未开始", "会话中暂无 scene_*"),
            ("frame", "坐标系", "LiDAR → Camera", "hesai_lidar → camera optical"),
            ("progress", "标定进度", "1/3 · 输入准备", "选择设备后开始采集"),
            ("quality", "质量状态", "待检查", "需完成设备、内参和采集检查"),
        )
        for index, (key, title, value, detail) in enumerate(context_specs):
            cell = QFrame(panel)
            cell.setObjectName("fastCalibContextCell")
            cell.setMinimumSize(0, 52)
            cell_layout = QVBoxLayout(cell)
            cell_layout.setContentsMargins(9, 5, 9, 5)
            cell_layout.setSpacing(1)
            title_label = QLabel(title)
            title_label.setObjectName("fastCalibContextTitle")
            value_label = QLabel(value)
            value_label.setObjectName("fastCalibContextValue")
            value_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
            value_label.setToolTip(value)
            detail_label = QLabel(detail)
            detail_label.setObjectName("fastCalibContextDetail")
            detail_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
            detail_label.setToolTip(detail)
            for label in (title_label, value_label, detail_label):
                label.setMinimumWidth(0)
                label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
                label.setWordWrap(True)
            cell_layout.addWidget(title_label)
            cell_layout.addWidget(value_label)
            cell_layout.addWidget(detail_label)
            self.context_values[key] = value_label
            self.context_details[key] = detail_label
            layout.addWidget(cell, 0, index)
            layout.setColumnStretch(index, 1)

        self.context_quality = self.context_values["quality"]
        self.workflow_stage_progress = QProgressBar(panel)
        self.workflow_stage_progress.setObjectName("fastCalibStageProgress")
        self.workflow_stage_progress.setRange(0, 3)
        self.workflow_stage_progress.setValue(1)
        self.workflow_stage_progress.setTextVisible(False)
        self.workflow_stage_progress.setFixedHeight(4)
        layout.addWidget(self.workflow_stage_progress, 1, 3)
        self.workflow_tabs_stage_hint = QLabel("按阶段完成输入、观测和求解")
        self.workflow_tabs_stage_hint.setObjectName("fastCalibContextHint")
        self.workflow_tabs_stage_hint.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        self.workflow_tabs_stage_hint.setMinimumWidth(0)
        self.workflow_tabs_stage_hint.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.workflow_tabs_stage_hint.setWordWrap(True)
        layout.addWidget(self.workflow_tabs_stage_hint, 1, 4)
        parent_layout.addWidget(panel)

    def _build_workspace(self, parent_layout):
        self.workflow_tabs = QTabWidget(self)
        self.workflow_tabs.setObjectName("workflowTabs")
        self.workflow_tabs.setDocumentMode(False)
        self.workflow_tabs.setMinimumSize(0, 0)
        self.workflow_tabs.currentChanged.connect(self._workflow_stage_changed)
        parent_layout.addWidget(self.workflow_tabs, 1)

        prepare, prepare_layout = self._workflow_stage("01  输入准备")
        prepare_layout.addWidget(self._build_config_panel(prepare))
        prepare_layout.addStretch(1)

        observe, observe_layout = self._workflow_stage("02  观测与采集", scrollable=False)
        live_content = QWidget(observe)
        live_layout = QVBoxLayout(live_content)
        live_layout.setContentsMargins(0, 0, 0, 0)
        self.live_splitter = QSplitter(Qt.Horizontal, observe)
        self.live_splitter.setObjectName("fastCalibLiveWorkspace")
        self.live_splitter.setChildrenCollapsible(False)
        self.live_splitter.setHandleWidth(8)
        self.camera_live_panel = self._build_camera_live_panel(self.live_splitter)
        self.lidar_live_panel = self._build_lidar_live_panel(self.live_splitter)
        self.live_splitter.setStretchFactor(0, 1)
        self.live_splitter.setStretchFactor(1, 1)
        self.live_splitter.setSizes([600, 600])
        self.live_tabs = QTabWidget(observe)
        self.live_tabs.setDocumentMode(False)
        self.live_tabs.hide()
        self._live_compact = False
        live_layout.addWidget(self.live_splitter, 1)
        live_layout.addWidget(self.live_tabs, 1)
        live_scroll = QScrollArea(observe)
        live_scroll.setFrameShape(QFrame.NoFrame)
        live_scroll.setWidgetResizable(True)
        live_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        live_scroll.setWidget(live_content)
        observe_layout.addWidget(live_scroll, 1)
        capture = Panel(observe)
        capture_layout = QHBoxLayout(capture)
        capture_layout.setContentsMargins(12, 8, 12, 8)
        self.preview_button = QPushButton("打开配对采集窗口")
        self.preview_button.setObjectName("fastCalibPrimaryButton")
        self.preview_stop_button = QPushButton("关闭采集窗口")
        self.preview_stop_button.setObjectName("fastCalibDangerButton")
        capture_layout.addWidget(self.preview_button)
        capture_layout.addWidget(self.preview_stop_button)
        hint = QLabel("本页用于实时观测；配对采集使用独立窗口，需先停止本页预览。")
        hint.setObjectName("mutedText")
        hint.setWordWrap(True)
        capture_layout.addWidget(hint, 1)
        observe_layout.addWidget(capture)

        solve, solve_layout = self._workflow_stage("03  ROI 与求解")
        solve_layout.addWidget(self._build_action_panel(solve))
        self._build_log(solve_layout)
        # The first stage documents the real input requirements. Switching stages
        # is purely a layout change and must never start or stop hardware.
        self.workflow_tabs.setCurrentIndex(0)
        QTimer.singleShot(0, self._adapt_live_layout)

    def _workflow_stage_changed(self, index):
        """Reflect the visible workflow stage without starting hardware."""
        names = ("输入准备", "观测与采集", "ROI 与求解")
        index = max(0, min(int(index), len(names) - 1))
        if not hasattr(self, "context_values"):
            return
        self.context_values["progress"].setText(f"{index + 1}/3 · {names[index]}")
        self.context_details["progress"].setText(
            ("选择设备后开始采集" if index == 0 else
             "保持同一设备序列号完成配对采集" if index == 1 else
             "检查 ROI、残差与留出验证后求解"))
        self.context_values["progress"].setToolTip(self.context_values["progress"].text())
        self.workflow_stage_progress.setValue(index + 1)

    def _workflow_stage(self, title, scrollable=True):
        content = QWidget()
        content.setMinimumSize(0, 0)
        layout = QVBoxLayout(content)
        layout.setContentsMargins(0, 10, 0, 0)
        layout.setSpacing(10)
        if scrollable:
            scroll = QScrollArea(self.workflow_tabs)
            scroll.setFrameShape(QFrame.NoFrame)
            scroll.setWidgetResizable(True)
            scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
            scroll.setWidget(content)
            self.workflow_tabs.addTab(scroll, title)
        else:
            self.workflow_tabs.addTab(content, title)
        return content, layout

    def resizeEvent(self, event):
        super().resizeEvent(event)
        QTimer.singleShot(0, self._refresh_state_text)
        self._adapt_live_layout()

    def _adapt_live_layout(self):
        if not hasattr(self, "live_tabs"):
            return
        compact = self.width() < 1120
        if compact == self._live_compact:
            return
        self._live_compact = compact
        if compact:
            self.live_tabs.addTab(self.camera_live_panel, "相机画面")
            self.live_tabs.addTab(self.lidar_live_panel, "AT128P 点云")
        else:
            self.live_splitter.addWidget(self.camera_live_panel)
            self.live_splitter.addWidget(self.lidar_live_panel)
            # QTabWidget hides its pages during reparenting. QSplitter does not
            # undo that explicit hidden state, especially while this workflow
            # is offscreen, so restore both existing widgets explicitly.
            self.camera_live_panel.show()
            self.lidar_live_panel.show()
            self.live_splitter.setSizes([600, 600])
        self.live_tabs.setVisible(compact)
        self.live_splitter.setVisible(not compact)

    def _build_camera_live_panel(self, parent):
        panel = Panel(parent, "fastCalibLivePanel")
        panel.setMinimumSize(0, 0)
        panel.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(12, 10, 12, 12)
        layout.setSpacing(8)

        header = QHBoxLayout()
        header.setContentsMargins(0, 0, 0, 0)
        self.camera_header = SectionHeader("相机实时画面", "请选择设备进行预览与配对采集")
        header.addWidget(self.camera_header)
        header.addStretch(1)
        self.camera_status = QLabel("相机未连接")
        self.camera_status.setObjectName("fastCalibReadout")
        self.camera_status.setToolTip("相机未连接")
        header.addWidget(self.camera_status)
        layout.addLayout(header)

        self.camera_preview = QLabel("选择设备后连接相机")
        self.camera_preview.setObjectName("fastCalibViewport")
        self.camera_preview.setAlignment(Qt.AlignCenter)
        self.camera_preview.setMinimumSize(240, 160)
        self.camera_preview.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Expanding)

        controls = QGridLayout()
        controls.setContentsMargins(0, 0, 0, 0)
        controls.setHorizontalSpacing(8)
        controls.setVerticalSpacing(6)
        self.camera_combo = QComboBox()
        self.camera_combo.setMinimumWidth(0)
        self.camera_combo.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.camera_combo.setMinimumContentsLength(12)
        self.camera_refresh_button = QPushButton("刷新")
        self.camera_connect_button = QPushButton("连接相机")
        self.camera_connect_button.setObjectName("fastCalibPrimaryButton")
        self.camera_gain_slider = QSlider(Qt.Horizontal)
        self.camera_gain_slider.setEnabled(False)
        self.camera_gain_spin = QDoubleSpinBox()
        self.camera_gain_spin.setDecimals(2)
        self.camera_gain_spin.setSingleStep(0.1)
        self.camera_gain_spin.setKeyboardTracking(False)
        self.camera_gain_spin.setEnabled(False)
        self.camera_apply_gain_button = QPushButton("应用增益")
        self.camera_apply_gain_button.setObjectName("fastCalibToolButton")
        self.camera_apply_gain_button.setEnabled(False)
        self.camera_gain_actual = QLabel("实际增益：未连接")
        self.camera_gain_actual.setObjectName("fastCalibReadout")
        for button in (
                self.camera_refresh_button, self.camera_connect_button,
                self.camera_apply_gain_button):
            button.setMinimumHeight(34)
        self.camera_refresh_button.setObjectName("fastCalibToolButton")
        camera_label = QLabel("设备")
        camera_label.setObjectName("fastCalibFieldLabel")
        gain_label = QLabel("增益")
        gain_label.setObjectName("fastCalibFieldLabel")
        controls.addWidget(camera_label, 0, 0)
        controls.addWidget(self.camera_combo, 0, 1, 1, 3)
        controls.addWidget(self.camera_refresh_button, 0, 4)
        controls.addWidget(self.camera_connect_button, 0, 5)
        gain_toggle = QPushButton("增益 ▸")
        gain_toggle.setCheckable(True)
        controls.addWidget(gain_toggle, 0, 6)
        controls.setColumnStretch(1, 1)
        controls.setColumnStretch(2, 1)
        layout.addLayout(controls)
        gain_panel = QWidget(panel)
        gain_controls = QGridLayout(gain_panel)
        gain_controls.setContentsMargins(0, 0, 0, 0)
        gain_controls.setHorizontalSpacing(8)
        gain_controls.setVerticalSpacing(6)
        gain_controls.addWidget(gain_label, 0, 0)
        gain_controls.addWidget(self.camera_gain_slider, 0, 1)
        gain_controls.addWidget(self.camera_gain_spin, 0, 2)
        gain_controls.addWidget(self.camera_apply_gain_button, 0, 3)
        gain_controls.addWidget(self.camera_gain_actual, 1, 0, 1, 4)
        gain_controls.setColumnStretch(1, 1)
        gain_panel.hide()
        gain_toggle.toggled.connect(gain_panel.setVisible)
        gain_toggle.toggled.connect(
            lambda expanded: gain_toggle.setText("增益 ▾" if expanded else "增益 ▸"))
        layout.addWidget(gain_panel)
        layout.addWidget(self.camera_preview, 1)
        return panel

    def _build_lidar_live_panel(self, parent):
        panel = Panel(parent, "fastCalibLivePanel")
        panel.setMinimumSize(0, 0)
        panel.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(12, 10, 12, 12)
        layout.setSpacing(8)

        header = QHBoxLayout()
        header.setContentsMargins(0, 0, 0, 0)
        header.addWidget(SectionHeader(
            "AT128P 实时点云", "复用激光雷达页画布，显示真实点云"))
        header.addStretch(1)
        self.lidar_status = QLabel("点云未启动")
        self.lidar_status.setObjectName("fastCalibReadout")
        self.lidar_status.hide()
        header.addWidget(self.lidar_status)
        layout.addLayout(header)

        self.lidar_view = PointCloudView()
        self.lidar_view.setObjectName("pointCloudView")
        self.lidar_view.set_source_label("LIVE", "hesai_lidar")
        self.lidar_view.setMinimumSize(240, 160)
        self.lidar_view.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

        controls = QGridLayout()
        controls.setContentsMargins(0, 0, 0, 0)
        controls.setHorizontalSpacing(8)
        controls.setVerticalSpacing(6)
        self.lidar_device_ip = QLineEdit("192.168.1.202")
        self.lidar_host_ip = QLineEdit("192.168.1.88")
        self.lidar_port = QSpinBox()
        self.lidar_port.setRange(1, 65535)
        self.lidar_port.setValue(2369)
        self.lidar_source_port = QSpinBox()
        self.lidar_source_port.setRange(0, 65535)
        self.lidar_source_port.setValue(10000)
        self.lidar_source_port.setSpecialValueText("不限定")
        self.lidar_correction = QLineEdit(str(DEFAULT_CORRECTION))
        self.lidar_correction.setCursorPosition(0)
        for edit in (self.lidar_device_ip, self.lidar_host_ip):
            edit.setMinimumWidth(0)
        self.lidar_choose_correction = QPushButton("校正文件")
        self.lidar_start_button = QPushButton("启动点云")
        self.lidar_start_button.setObjectName("fastCalibPrimaryButton")
        self.lidar_stop_button = QPushButton("停止")
        self.lidar_stop_button.setObjectName("fastCalibDangerButton")
        self.lidar_stop_button.setEnabled(False)
        self.lidar_reset_button = QPushButton("重置视角")
        self.lidar_stats = QLabel("等待点云数据")
        self.lidar_stats.setObjectName("fastCalibReadout")
        self.lidar_stats.hide()
        for button in (
                self.lidar_choose_correction, self.lidar_start_button,
                self.lidar_stop_button, self.lidar_reset_button):
            button.setMinimumHeight(34)
        for button in (self.lidar_choose_correction, self.lidar_reset_button):
            button.setObjectName("fastCalibToolButton")
        fields = (
            ("设备IP", self.lidar_device_ip),
            ("本机IP", self.lidar_host_ip),
            ("UDP", self.lidar_port),
            ("源端口", self.lidar_source_port),
        )
        for index, (text, widget) in enumerate(fields):
            label = QLabel(text)
            label.setObjectName("fastCalibFieldLabel")
            row = index // 2
            column = (index % 2) * 2
            controls.addWidget(label, row, column)
            controls.addWidget(widget, row, column + 1)
            controls.setColumnStretch(column + 1, 1)
        correction_label = QLabel("校正")
        correction_label.setObjectName("fastCalibFieldLabel")
        controls.addWidget(correction_label, 2, 0)
        controls.addWidget(self.lidar_correction, 2, 1, 1, 3)
        # Connection settings live behind an explicit disclosure, keeping the
        # start/stop buttons and useful point cloud height in the first screen.
        settings_button = QPushButton("连接参数 ▸")
        settings_button.setCheckable(True)
        settings_panel = QWidget(panel)
        settings_panel.setLayout(controls)
        settings_panel.hide()
        settings_button.toggled.connect(settings_panel.setVisible)
        settings_button.toggled.connect(
            lambda checked: settings_button.setText("连接参数 ▾" if checked else "连接参数 ▸"))
        controls.addWidget(self.lidar_choose_correction, 3, 0, 1, 4)
        toolbar = QHBoxLayout()
        for button in (self.lidar_start_button, self.lidar_stop_button,
                       self.lidar_reset_button, settings_button):
            toolbar.addWidget(button)
        toolbar.addStretch(1)
        layout.addLayout(toolbar)
        layout.addWidget(settings_panel)
        self.lidar_stats.setWordWrap(True)
        layout.addWidget(self.lidar_stats)
        layout.addWidget(self.lidar_view, 1)
        return panel

    def _build_config_panel(self, parent):
        config_panel = Panel(parent, "fastCalibConfigPanel")
        config_panel.setMinimumSize(0, 0)
        config_layout = QVBoxLayout(config_panel)
        config_layout.setContentsMargins(16, 14, 16, 14)
        config_layout.setSpacing(10)
        config_layout.addWidget(
            SectionHeader("文件与会话", "先确认采集会话和内参；已有数据可直接进入 ROI 与求解。"))

        self.path_states = {}
        self.path_grid = QGridLayout()
        self.path_grid.setContentsMargins(0, 0, 0, 0)
        self.path_grid.setHorizontalSpacing(10)
        self.path_grid.setVerticalSpacing(6)
        for edit in (self.session, self.intrinsics, self.roi_source,
                     self.adapter, self.driver_script):
            edit.setMinimumWidth(0)
            edit.setMinimumHeight(36)
        self._add_path_row(0, "会话目录", self.session, "dir", create=True)
        self._add_path_row(1, "相机内参", self.intrinsics, "file")
        self._add_path_row(2, "ROI 目录", self.roi_source, "dir", create=True)
        self._add_path_row(3, "离线适配器", self.adapter, "dir")
        self._add_path_row(4, "AT128P 脚本", self.driver_script, "file")
        holdout_label = QLabel("留出验证组")
        holdout_label.setObjectName("fastCalibFieldLabel")
        self.holdout.setMinimumHeight(36)
        self.path_grid.addWidget(holdout_label, 5, 0, Qt.AlignVCenter)
        self.path_grid.addWidget(self.holdout, 5, 1)
        self.path_grid.setColumnStretch(1, 1)
        for row in range(6):
            self.path_grid.setRowMinimumHeight(row, 36)
        config_layout.addLayout(self.path_grid)

        docs_row = QHBoxLayout()
        docs_row.setContentsMargins(0, 0, 0, 0)
        docs_row.setSpacing(10)
        for text, path in (
                ("18组计划", DOC_PLAN),
                ("交接说明", DOC_HANDOFF),
                ("工具README", TOOL_DIR / "README.md"),
                ("历史基线", BASELINE_RESULT_DIR)):
            button = QPushButton(text)
            button.setObjectName("fastCalibToolButton")
            button.setMinimumHeight(36)
            if path == BASELINE_RESULT_DIR:
                button.setToolTip("历史 cam1 / DB2189859 标定基线，仅供参考，不是当前设备的结果")
            button.clicked.connect(lambda _checked=False, item=path: self._open_path(item))
            docs_row.addWidget(button)
        docs_row.addStretch(1)
        config_layout.addLayout(docs_row)
        tools_row = QHBoxLayout()
        self.build_button = QPushButton("编译离线适配器")
        self.build_button.setObjectName("fastCalibToolButton")
        tools_row.addWidget(self.build_button)
        build_hint = QLabel("首次使用或适配器源码更新后编译；不会启动传感器。")
        build_hint.setObjectName("mutedText")
        build_hint.setWordWrap(True)
        tools_row.addWidget(build_hint, 1)
        config_layout.addLayout(tools_row)
        return config_panel

    def _build_action_panel(self, parent):
        action_panel = Panel(parent, "fastCalibActionPanel")
        action_panel.setMinimumSize(0, 0)
        action_layout = QVBoxLayout(action_panel)
        action_layout.setContentsMargins(14, 12, 14, 12)
        action_layout.setSpacing(8)
        action_layout.addWidget(
            SectionHeader("检查与求解", "生成 ROI 后人工检查 planes.png / holes.png，再检查输入并执行求解。"))

        self.open_result_button = QPushButton("打开最近结果")
        self.open_result_button.setObjectName("fastCalibToolButton")

        operation_grid = QGridLayout()
        operation_grid.setContentsMargins(0, 0, 0, 0)
        operation_grid.setHorizontalSpacing(7)
        operation_grid.setVerticalSpacing(7)
        self.roi_button = QPushButton("生成 / 刷新 ROI")
        self.check_button = QPushButton("检查输入")
        self.solve_button = QPushButton("开始外参求解")
        self.stop_operation_button = QPushButton("停止当前任务")
        self.solver_window_button = QPushButton("独立窗口")
        for button in (self.roi_button, self.check_button,
                       self.solve_button, self.solver_window_button):
            button.setObjectName("fastCalibToolButton")
        self.solve_button.setObjectName("fastCalibPrimaryButton")
        self.stop_operation_button.setObjectName("fastCalibDangerButton")
        for button in (self.roi_button, self.check_button,
                       self.solve_button, self.stop_operation_button,
                       self.solver_window_button):
            button.setMinimumHeight(34)
        for index, button in enumerate((
                self.roi_button, self.check_button, self.solve_button,
                self.solver_window_button, self.open_result_button,
                self.stop_operation_button)):
            operation_grid.addWidget(button, index // 3, index % 3)
        operation_grid.setColumnStretch(0, 1)
        operation_grid.setColumnStretch(1, 1)
        operation_grid.setColumnStretch(2, 1)
        action_layout.addLayout(operation_grid)

        status_panel = QFrame(action_panel)
        status_panel.setObjectName("fastCalibStatusPanel")
        status_layout = QGridLayout(status_panel)
        status_layout.setContentsMargins(8, 6, 8, 6)
        status_layout.setHorizontalSpacing(7)
        status_layout.setVerticalSpacing(6)
        self.metric_values = {}
        for index, (key, label, initial) in enumerate((
                ("scenes", "采集组数", "0"),
                ("result", "最近结果", "无"),
                ("adapter", "适配器", "待检查"),
                ("topic", "点云话题", "/at128p/lidar_points"),
                ("transform", "TF 方向", "待求解"),
                ("residual", "残差 RMS", "—"),
                ("validation", "留出验证", "0/0"))):
            cell, value = self._metric_cell(label, initial)
            self.metric_values[key] = value
            status_layout.addWidget(cell, index // 2, index % 2)
        status_layout.setColumnStretch(0, 1)
        status_layout.setColumnStretch(1, 1)
        action_layout.addWidget(status_panel)
        result_hint = QLabel("结果为相机与激光雷达之间的外参，不代表车辆坐标系标定已完成。变换方向与单位以结果文件为准。")
        result_hint.setObjectName("mutedText")
        result_hint.setWordWrap(True)
        action_layout.addWidget(result_hint)
        return action_panel

    def _build_log(self, parent_layout):
        panel = Panel(self, "fastCalibLogPanel")
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(12, 7, 12, 8)
        layout.setSpacing(5)
        header = QHBoxLayout()
        header.addWidget(SectionHeader("本页任务输出"))
        header.addStretch(1)
        clear = QPushButton("清空")
        clear.setObjectName("fastCalibToolButton")
        clear.clicked.connect(self.local_log_clear)
        header.addWidget(clear)
        layout.addLayout(header)
        self.local_log = QPlainTextEdit()
        self.local_log.setObjectName("fastCalibLocalLog")
        self.local_log.setReadOnly(True)
        self.local_log.setMaximumBlockCount(500)
        self.local_log.setMinimumHeight(100)
        self.local_log.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        layout.addWidget(self.local_log)
        parent_layout.addWidget(panel, 1)

    def _connect_signals(self):
        self.camera_combo.currentIndexChanged.connect(self._camera_selection_changed)
        self.camera_refresh_button.clicked.connect(self.refresh_camera_devices)
        self.camera_connect_button.clicked.connect(self.toggle_camera)
        self.camera_gain_slider.valueChanged.connect(self.set_camera_gain_from_slider)
        self.camera_gain_spin.valueChanged.connect(self.set_camera_gain_from_spin)
        self.camera_apply_gain_button.clicked.connect(self.apply_camera_gain)
        self.lidar_choose_correction.clicked.connect(self.choose_lidar_correction)
        self.lidar_start_button.clicked.connect(self.start_lidar_preview)
        self.lidar_stop_button.clicked.connect(self.lidar_controller.stop)
        self.lidar_reset_button.clicked.connect(self.lidar_view.reset_view)
        self.lidar_controller.status.connect(self.on_lidar_status)
        self.lidar_controller.log.connect(self._append_log)
        self.lidar_controller.frame.connect(self.show_lidar_frame)
        self.lidar_controller.active_changed.connect(self.set_lidar_active)
        self.preview_button.clicked.connect(self.start_preview)
        self.preview_stop_button.clicked.connect(self.stop_preview)
        self.build_button.clicked.connect(lambda: self.start_operation("build"))
        self.roi_button.clicked.connect(lambda: self.start_operation("roi"))
        self.check_button.clicked.connect(lambda: self.start_operation("check"))
        self.solve_button.clicked.connect(lambda: self.start_operation("solve"))
        self.stop_operation_button.clicked.connect(self.stop_operation)
        self.solver_window_button.clicked.connect(self.open_solver_window)
        self.open_result_button.clicked.connect(self.open_latest_result)
        self.session.textChanged.connect(self._session_changed)
        for edit in (self.session, self.intrinsics, self.roi_source,
                     self.adapter, self.driver_script):
            edit.textChanged.connect(self.refresh_summary)
            edit.setToolTip(edit.text())
            edit.textChanged.connect(edit.setToolTip)

    def _add_path_row(self, row, label_text, edit, kind, create=False):
        label = QLabel(label_text)
        label.setObjectName("fastCalibFieldLabel")
        browse = QPushButton("浏览")
        browse.setObjectName("fastCalibToolButton")
        browse.setFixedWidth(62)
        browse.setMinimumHeight(36)
        browse.clicked.connect(
            lambda _checked=False, target=edit, path_kind=kind:
            self._browse_path(target, path_kind)
        )
        open_button = QPushButton("打开")
        open_button.setObjectName("fastCalibToolButton")
        open_button.setFixedWidth(62)
        open_button.setMinimumHeight(36)
        open_button.clicked.connect(
            lambda _checked=False, target=edit, allow_create=create:
            self._open_path(Path(target.text()).expanduser(),
                            create=allow_create)
        )
        state = QLabel()
        state.setObjectName("fastCalibPathState")
        state.setMinimumWidth(45)
        state.setMinimumHeight(36)
        self.path_states[edit] = state
        self.path_grid.addWidget(label, row, 0, Qt.AlignVCenter)
        self.path_grid.addWidget(edit, row, 1)
        self.path_grid.addWidget(browse, row, 2)
        self.path_grid.addWidget(open_button, row, 3)
        self.path_grid.addWidget(state, row, 4, Qt.AlignVCenter)

    @staticmethod
    def _metric_cell(label_text, value_text):
        cell = QFrame()
        cell.setObjectName("fastCalibMetricCell")
        cell.setMinimumHeight(34)
        layout = QHBoxLayout(cell)
        layout.setContentsMargins(8, 3, 8, 3)
        layout.setSpacing(6)
        label = QLabel(label_text)
        label.setObjectName("fastCalibMetricLabel")
        label.setMinimumWidth(54)
        value = QLabel(value_text)
        value.setObjectName("fastCalibMetricValue")
        value.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        value.setMinimumWidth(0)
        value.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        value.setTextInteractionFlags(Qt.TextSelectableByMouse)
        value.setToolTip(value_text)
        layout.addWidget(label, 0, Qt.AlignVCenter)
        layout.addWidget(value, 1)
        return cell, value

    def _set_camera_status(self, display_text, detail_text=None):
        self.camera_status.setText(display_text)
        self.camera_status.setToolTip(detail_text or display_text)

    def _session_changed(self, text):
        session = Path(text).expanduser() if text.strip() else Path()
        self.roi_source.setText(str(session / "calibration_results"))
        self.roi_source.setCursorPosition(0)
        self.result_path = None
        self._result_from_output = None

    def selected_camera_serial(self):
        if self.camera is not None and self.camera_selected:
            return str(self.camera_selected["serial"])
        return str(self.camera_combo.currentData() or "")

    @staticmethod
    def _intrinsics_serial(path):
        try:
            data = json.loads(Path(path).read_text(encoding="utf-8"))
            return str(data.get("camera_serial") or "")
        except (OSError, ValueError, TypeError, AttributeError):
            return ""

    def _recommended_intrinsics(self, serial):
        if not serial:
            return None
        # Read only the existing camera archive. Match JSON identity, never a
        # guessed filename, and leave paths empty when this camera has no K/D.
        root = PROJECT_ROOT / "data" / "camera"
        candidates = [p for p in root.glob("**/intrinsics.json")
                      if self._intrinsics_serial(p) == serial]
        candidates.sort(key=lambda p: (
            "calibration_recommended" not in str(p), -p.stat().st_mtime, str(p)))
        return candidates[0] if candidates else None

    def _camera_selection_changed(self):
        serial = self.selected_camera_serial()
        if serial != self._selection_serial:
            self._selection_serial = serial
            current = self.intrinsics.text().strip()
            if serial and self._intrinsics_serial(current) != serial:
                recommended = self._recommended_intrinsics(serial)
                self.intrinsics.setText(str(recommended) if recommended else "")
            self.camera_header.detail.setText(
                f"当前设备：{serial}" if serial else "请选择设备进行预览与配对采集")
            self.camera_header.detail.setToolTip(
                f"所选相机 {serial}；实时预览和配对采集使用同一序列号" if serial else "尚未选择相机")
            if self.camera is None:
                self.camera_preview.setText("等待相机画面" if serial else "选择设备后连接相机")
        self._update_buttons()
        self._refresh_context_summary()

    def _browse_path(self, edit, kind):
        current = edit.text().strip() or str(Path.home())
        if kind == "file":
            selected, _ = QFileDialog.getOpenFileName(
                self, "选择文件", current, "全部文件 (*)")
        else:
            selected = QFileDialog.getExistingDirectory(
                self, "选择目录", current,
                options=QFileDialog.ShowDirsOnly | QFileDialog.DontUseNativeDialog)
        if selected:
            edit.setText(selected)
            edit.setCursorPosition(0)

    def _ensure_camera_sdk(self):
        if self.camera_sdk is not None:
            return self.camera_sdk
        owner = self.window()
        sdk = getattr(owner, "sdk", None)
        if sdk is not None:
            self.camera_sdk = sdk
            self.owns_camera_sdk = False
            return sdk
        args = getattr(owner, "args", None)
        mvs_root = getattr(args, "mvs_root", DEFAULT_MVS)
        sdk = load_sdk(mvs_root)
        check(sdk.MvCamera.MV_CC_Initialize(), "initialize MVS")
        self.camera_sdk = sdk
        self.owns_camera_sdk = True
        return sdk

    def refresh_camera_devices(self):
        if self.camera is not None:
            return
        try:
            sdk = self._ensure_camera_sdk()
            self.camera_devices = enumerate_cameras(sdk)
        except (RuntimeError, OSError) as exc:
            self.camera_devices = []
            self.camera_combo.clear()
            self._set_camera_status("SDK 不可用", f"相机 SDK 不可用：{exc}")
            self._emit_status(f"FAST-Calib 相机枚举失败：{exc}",
                              "warning", LogLevel.WARNING)
            self.update_camera_controls()
            return
        current = self.camera_combo.currentData()
        self.camera_combo.blockSignals(True)
        self.camera_combo.clear()
        seen = set()
        for entry in self.camera_devices:
            serial = entry.get("serial")
            if serial in seen:
                continue
            seen.add(serial)
            label = f"{entry['model']}  {serial}  {entry['ip']}"
            self.camera_combo.addItem(label, serial)
        index = self.camera_combo.findData(current)
        if index >= 0:
            self.camera_combo.setCurrentIndex(index)
        self.camera_combo.blockSignals(False)
        self._camera_selection_changed()
        self._set_camera_status(f"发现 {len(seen)} 台相机")
        self.update_camera_controls()
        self.devices_enumerated.emit(list(self.camera_devices))

    def toggle_camera(self):
        if self.camera is None:
            self.connect_camera()
        else:
            self.disconnect_camera()

    def connect_camera(self):
        if self.preview_process is not None:
            self._emit_status("请先关闭一键采集窗口，再连接本页相机预览",
                              "warning", LogLevel.WARNING)
            return
        owner = self.window()
        if getattr(owner, "camera", None) is not None or getattr(owner, "secondary_camera", None) is not None:
            self._emit_status("请先在相机调试页断开相机，本页需要独占所选设备",
                              "warning", LogLevel.WARNING)
            return
        serial = self.selected_camera_serial()
        if not serial:
            self._emit_status("请先刷新设备列表并选择相机", "warning", LogLevel.WARNING)
            return
        busy = self._owner_camera_conflict(serial)
        if busy:
            self._emit_status(busy, "warning", LogLevel.WARNING)
            return
        try:
            sdk = self._ensure_camera_sdk()
            if not self.camera_devices:
                self.camera_devices = enumerate_cameras(sdk)
            selected = select_camera(self.camera_devices, serial)
            camera = sdk.MvCamera()
            check(camera.MV_CC_CreateHandle(selected["device_info"]),
                  "create camera handle")
            check(camera.MV_CC_OpenDevice(sdk.MV_ACCESS_Exclusive, 0),
                  "open camera")
            trigger = sdk.MVCC_ENUMVALUE()
            if camera.MV_CC_GetEnumValue("TriggerMode", trigger) == 0:
                self.camera_original_trigger_mode = int(trigger.nCurValue)
            check(camera.MV_CC_SetEnumValue("TriggerMode", sdk.MV_TRIGGER_MODE_OFF),
                  "disable trigger")
            gain_auto = sdk.MVCC_ENUMVALUE()
            if camera.MV_CC_GetEnumValue("GainAuto", gain_auto) == 0 and gain_auto.nCurValue != 0:
                check(camera.MV_CC_SetEnumValue("GainAuto", 0),
                      "disable automatic gain")
            gain = sdk.MVCC_FLOATVALUE()
            check(camera.MV_CC_GetFloatValue("Gain", gain), "read gain")
            self.camera_gain_min = float(gain.fMin)
            self.camera_gain_max = float(gain.fMax)
            self.setting_camera_gain = True
            self.camera_gain_slider.setRange(
                0, max(1, round((self.camera_gain_max - self.camera_gain_min) * 10)))
            self.camera_gain_spin.setRange(self.camera_gain_min, self.camera_gain_max)
            self.setting_camera_gain = False
            self.update_camera_gain_display(float(gain.fCurValue))
            check(camera.MV_CC_StartGrabbing(), "start grabbing")
            self.camera = camera
            self.camera_selected = selected
            settings = camera_metadata(camera, sdk)
            size = f"{settings.get('Width', '?')}x{settings.get('Height', '?')}"
            self._set_camera_status(
                "相机已连接", f"相机已连接 · {selected['serial']} · {size}")
            self.camera_timer.start()
            self._emit_status(f"FAST-Calib 页面已连接相机：{selected['serial']}",
                              "online")
        except (RuntimeError, OSError, cv2.error, ValueError) as exc:
            self.disconnect_camera()
            self._emit_status(f"FAST-Calib 相机连接失败：{exc}",
                              "error", LogLevel.ERROR)
        self.update_camera_controls()
        self._refresh_context_summary()
        self.active_changed.emit(self.has_running_processes())

    def disconnect_camera(self):
        self.camera_timer.stop()
        camera = self.camera
        sdk = self.camera_sdk
        self.camera = None
        self.camera_selected = None
        if camera is not None:
            operations = [
                lambda: camera.MV_CC_StopGrabbing(),
            ]
            if self.camera_original_trigger_mode is not None and sdk is not None:
                operations.append(
                    lambda: camera.MV_CC_SetEnumValue(
                        "TriggerMode", self.camera_original_trigger_mode))
            operations += [
                lambda: camera.MV_CC_CloseDevice(),
                lambda: camera.MV_CC_DestroyHandle(),
            ]
            for operation in operations:
                try:
                    operation()
                except Exception as exc:
                    self._append_log(f"关闭 FAST-Calib 相机预览时出错：{exc}",
                                     LogLevel.WARNING)
        self.camera_original_trigger_mode = None
        self.camera_preview.setText("等待相机画面")
        self.camera_preview.setPixmap(QPixmap())
        self._set_camera_status("相机未连接")
        self.last_camera_gain_requested = None
        self.camera_gain_actual.setText("实际增益：未连接")
        self.update_camera_controls()
        self._refresh_context_summary()
        self.active_changed.emit(self.has_running_processes())

    def update_camera_controls(self):
        connected = self.camera is not None
        preview_running = (
            self.preview_process is not None and
            self.preview_process.state() != QProcess.NotRunning
        )
        selection_locked = connected or preview_running or self.operation_process is not None
        self.camera_connect_button.setText("断开相机" if connected else "连接相机")
        self.camera_connect_button.setEnabled(
            connected or (bool(self.selected_camera_serial()) and not selection_locked))
        self.camera_combo.setEnabled(not selection_locked)
        self.camera_refresh_button.setEnabled(not selection_locked)
        self.camera_gain_slider.setEnabled(connected)
        self.camera_gain_spin.setEnabled(connected)
        self.camera_apply_gain_button.setEnabled(connected)

    def update_camera_frame(self):
        if self.camera is None or self.camera_sdk is None:
            return
        try:
            frame, info = grab_frame(self.camera, self.camera_sdk, 100)
        except RuntimeError:
            return
        if info.get("lost_packets"):
            self._set_camera_status(
                "相机丢包", f"{self.selected_camera_serial()} · 丢包 {info.get('lost_packets')}")
            return
        self.display_frame(self.camera_preview, frame)
        self.camera_frame.emit(self.camera_selected["serial"], frame)
        self._set_camera_status(
            "相机采集中", f"{self.selected_camera_serial()} · frame {info.get('frame_number', '-')}")

    @staticmethod
    def display_frame(label, frame):
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        height, width = rgb.shape[:2]
        image = QImage(
            rgb.data, width, height, rgb.strides[0],
            QImage.Format_RGB888).copy()
        label.setPixmap(QPixmap.fromImage(image).scaled(
            label.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

    def update_camera_gain_display(self, value, preserve_input=False):
        self.setting_camera_gain = True
        self.camera_gain_slider.setValue(
            round((float(value) - self.camera_gain_min) * 10))
        if not preserve_input:
            self.camera_gain_spin.setValue(float(value))
        self.camera_gain_actual.setText(f"实际增益：{float(value):.4f}")
        self.setting_camera_gain = False

    def set_camera_gain_from_slider(self, position):
        if self.setting_camera_gain or self.camera is None:
            return
        requested = min(
            self.camera_gain_max,
            self.camera_gain_min + position / 10.0)
        self.write_camera_gain(requested)

    def set_camera_gain_from_spin(self, value):
        if self.setting_camera_gain or self.camera is None:
            return
        self.write_camera_gain(value, preserve_input=True)

    def apply_camera_gain(self):
        if self.camera is None:
            return
        self.setting_camera_gain = True
        self.camera_gain_spin.interpretText()
        self.setting_camera_gain = False
        self.write_camera_gain(self.camera_gain_spin.value(), preserve_input=True)

    def write_camera_gain(self, requested, preserve_input=False):
        if self.camera is None or self.camera_sdk is None:
            return
        result = self.camera.MV_CC_SetFloatValue("Gain", float(requested))
        if result:
            self._emit_status(f"FAST-Calib 页面设置相机增益失败：0x{result:08x}",
                              "warning", LogLevel.WARNING)
            return
        self.last_camera_gain_requested = float(requested)
        gain = self.camera_sdk.MVCC_FLOATVALUE()
        if self.camera.MV_CC_GetFloatValue("Gain", gain) == 0:
            actual = float(gain.fCurValue)
            self.update_camera_gain_display(actual, preserve_input=preserve_input)
            if preserve_input and abs(actual - float(requested)) >= 0.005:
                self._emit_status(
                    f"请求增益 {float(requested):.2f}，相机实际回读 {actual:.4f}",
                    "warning", LogLevel.WARNING)

    def choose_lidar_correction(self):
        path, _ = QFileDialog.getOpenFileName(
            self,
            "选择 AT128P 角度校正文件",
            self.lidar_correction.text(),
            "校正文件 (*.dat *.csv);;全部文件 (*)",
        )
        if path:
            self.lidar_correction.setText(path)

    def start_lidar_preview(self):
        if self.preview_process is not None:
            self._emit_status("请先关闭一键采集窗口，再启动本页点云预览",
                              "warning", LogLevel.WARNING)
            return
        owner = self.window()
        lidar_page = getattr(owner, "lidar_page", None)
        controller = getattr(lidar_page, "controller", None)
        if getattr(controller, "active", False):
            self._emit_status("请先停止激光雷达页采集，再启动 FAST-Calib 点云预览",
                              "warning", LogLevel.WARNING)
            return
        self.lidar_view.set_source_label("LIVE", "hesai_lidar")
        self.lidar_controller.start(
            self.lidar_device_ip.text().strip(),
            self.lidar_host_ip.text().strip(),
            self.lidar_port.value(),
            self.lidar_source_port.value(),
            self.lidar_correction.text().strip(),
        )

    def set_lidar_active(self, active):
        self.lidar_active = bool(active)
        self.lidar_start_button.setEnabled(not active)
        self.lidar_stop_button.setEnabled(active)
        for widget in (
                self.lidar_device_ip,
                self.lidar_host_ip,
                self.lidar_port,
                self.lidar_source_port,
                self.lidar_correction,
                self.lidar_choose_correction):
            widget.setEnabled(not active)
        self._update_buttons()
        if active:
            self.lidar_view.set_stream_state("waiting")
        self.presentation_changed.emit()
        self.active_changed.emit(self.has_running_processes())

    def on_lidar_status(self, text):
        text = str(text)
        state, summary = lidar_status_presentation(text)
        self.lidar_status.setText(summary)
        self.lidar_status.setToolTip(text)
        self._set_label_state(self.lidar_status, "warning" if state in ("stale", "waiting") else state)
        self.lidar_status.setVisible(state != "offline")
        self.lidar_view.set_stream_state(state)
        if state != "online":
            self.lidar_stats.hide()
        self.presentation_changed.emit()
        if text != self._last_lidar_status:
            self._last_lidar_status = text
            tone = {"offline": "neutral", "waiting": "neutral", "stale": "warning"}.get(state, state)
            self._emit_status(f"FAST-Calib 点云：{text}", tone)

    def show_lidar_frame(self, frame):
        points = frame.get("points", []) if isinstance(frame, dict) else []
        stale = bool(frame.get("stale")) if isinstance(frame, dict) else True
        self.lidar_view.set_points(points)
        self.lidar_view.set_stream_state("stale" if stale else "online")
        self.presentation_changed.emit()
        if stale:
            self.lidar_stats.hide()
            return
        self.lidar_stats.show()
        rate = frame.get("rate") if isinstance(frame, dict) else None
        try:
            rate_text = f"{float(rate):.1f} Hz"
        except (TypeError, ValueError):
            rate_text = "—"
        valid = frame.get("valid") if isinstance(frame, dict) else None
        raw = frame.get("raw") if isinstance(frame, dict) else None
        frame_id = frame.get("frame_id") if isinstance(frame, dict) else None
        if frame_id:
            self.lidar_view.set_source_label("LIVE", frame_id)
        self.lidar_stats.setText(
            f"{rate_text} · 有效 {self._format_count(valid)} · "
            f"原始 {self._format_count(raw)} · 预览 {self._format_count(len(points))}")

    @staticmethod
    def _format_count(value):
        try:
            return f"{int(value):,}"
        except (TypeError, ValueError):
            return "—"

    def _set_label_state(self, label, state):
        label.setProperty("state", state)
        label.style().unpolish(label)
        label.style().polish(label)
        label.update()

    def _set_state(self, state, text):
        self._state_text = str(text)
        self.state_label.setToolTip(self._state_text)
        self._refresh_state_text()
        self.state_label.setProperty("state", state)
        self.state_label.style().unpolish(self.state_label)
        self.state_label.style().polish(self.state_label)
        self.state_label.update()

    def _refresh_state_text(self):
        if not hasattr(self, "state_label"):
            return
        self.state_label.setText(self.state_label.fontMetrics().elidedText(
            self._state_text, Qt.ElideRight, max(0, self.state_label.width() - 20)))

    def _path_from_edit(self, edit):
        return Path(edit.text().strip()).expanduser()

    def session_path(self):
        return self._path_from_edit(self.session).resolve()

    def intrinsics_path(self):
        return self._path_from_edit(self.intrinsics).resolve()

    def roi_source_path(self):
        return self._path_from_edit(self.roi_source).resolve()

    def adapter_path(self):
        return self._path_from_edit(self.adapter).resolve()

    def driver_script_path(self):
        return self._path_from_edit(self.driver_script).resolve()

    def refresh_summary(self):
        path_specs = (
            (self.session, "dir"),
            (self.intrinsics, "file"),
            (self.roi_source, "dir"),
            (self.adapter, "dir"),
            (self.driver_script, "file"),
        )
        for edit, kind in path_specs:
            path = Path(edit.text().strip()).expanduser() if edit.text().strip() else None
            state = self.path_states.get(edit)
            if state is None:
                continue
            if path is None:
                state.setText("未设置")
                self._set_label_state(state, "bad")
            elif (path.is_file() if kind == "file" else path.is_dir()):
                state.setText("可用")
                self._set_label_state(state, "good")
            elif edit in (self.session, self.roi_source):
                state.setText("将创建")
                self._set_label_state(state, "warning")
            else:
                state.setText("缺失")
                self._set_label_state(state, "bad")

        session = Path(self.session.text().strip()).expanduser()
        scenes = sorted(session.glob("scene_*")) if session.is_dir() else []
        self._set_metric_value("scenes", str(len(scenes)))
        self._set_metric_value(
            "adapter", "已编译" if self._adapter_binaries_exist() else "未编译")
        latest = self._latest_result()
        self.result_path = latest
        self._set_metric_value(
            "result", latest.parent.parent.name if latest else "无")
        self.open_result_button.setEnabled(latest is not None)
        self._refresh_context_summary(scenes, latest)

    def _refresh_context_summary(self, scenes=None, latest=None):
        """Refresh operator-facing context and result quality indicators.

        The summary is intentionally conservative: a missing file is never
        presented as an online/valid device.  This method is also kept free of
        device calls so it can be exercised in the offscreen GUI tests.
        """
        if not hasattr(self, "context_values"):
            return
        serial = self.selected_camera_serial()
        self.context_values["camera"].setText(serial or "未选择")
        self.context_values["camera"].setToolTip(serial or "未选择相机")
        self.context_details["camera"].setText(
            f"{self.camera_selected.get('model', 'MVS')} · 已连接" if self.camera_selected
            else ("等待连接" if serial else "请从设备列表选择真实序列号"))

        if scenes is None:
            session = Path(self.session.text().strip()).expanduser()
            scenes = sorted(session.glob("scene_*")) if session.is_dir() else []
        scene_count = len(scenes)
        current_scene = scenes[-1].name if scenes else "未开始"
        self.context_values["scene"].setText(current_scene)
        self.context_values["scene"].setToolTip(current_scene)
        self.context_details["scene"].setText(
            f"{scene_count} 组已采集 · 会话目录" if scene_count else "会话中暂无 scene_*")

        target_frame = "hesai_lidar"
        if self.lidar_view is not None:
            target_frame = getattr(self.lidar_view, "frame_id", None) or target_frame
        self.context_values["frame"].setText("LiDAR → Camera")
        self.context_values["frame"].setToolTip("T_camera_from_lidar · p_camera = R @ p_lidar + t")
        self.context_details["frame"].setText(f"{target_frame} → camera optical")

        index = self.workflow_tabs.currentIndex() if hasattr(self, "workflow_tabs") else 0
        self._workflow_stage_changed(index)

        quality, detail, state = self._quality_summary(serial, scene_count, latest)
        self.context_quality.setText(quality)
        self.context_quality.setToolTip(detail)
        self.context_details["quality"].setText(detail)
        self._set_label_state(self.context_quality, state)

        if self._refresh_result_metrics(latest) is False:
            self.context_quality.setText("结果异常")
            self.context_quality.setToolTip("外参结果格式异常，请检查结果文件或重新求解")
            self.context_details["quality"].setText("外参结果格式异常，请检查结果文件或重新求解")
            self._set_label_state(self.context_quality, "error")

    def _quality_summary(self, serial, scene_count, latest=None):
        if not serial:
            return "待选择设备", "选择真实相机序列号后才能采集", "warning"
        intrinsic = self.intrinsics.text().strip()
        if not intrinsic:
            return "待配置内参", "请选择与相机序列号匹配的内参 JSON", "warning"
        intrinsic_serial = self._intrinsics_serial(self.intrinsics_path())
        if intrinsic_serial and intrinsic_serial != serial:
            return "内参不匹配", f"内参属于 {intrinsic_serial}，当前相机为 {serial}", "error"
        if scene_count < 3:
            return "待采集", f"已采集 {scene_count} 组，至少需要 3 组", "warning"
        if latest and latest.is_file():
            return "已求解", f"{scene_count} 组场景 · 最近外参结果可复核", "good"
        return "可检查", f"{scene_count} 组场景 · 可进入输入检查", "good"

    def _refresh_result_metrics(self, latest):
        if not hasattr(self, "metric_values"):
            return
        if not latest or not latest.is_file():
            self._set_metric_value("transform", "待求解")
            self._set_metric_value("residual", "—")
            self._set_metric_value("validation", "0/0")
            return
        try:
            data = json.loads(latest.read_text(encoding="utf-8"))
            if not isinstance(data, dict):
                raise ValueError("Extrinsics result must be a JSON object")
            metrics = data.get("per_scene_metrics", [])
            held_out = data.get("held_out") or []
            successful = data.get("successful_extraction") or []
            if not all(isinstance(value, list) for value in (metrics, held_out, successful)):
                raise ValueError("Result metrics and scene IDs must be lists")
            rms = []
            for item in metrics:
                if not isinstance(item, dict):
                    raise ValueError("Scene metrics must be objects")
                value = item.get("rms_mm")
                if value is None:
                    continue
                if isinstance(value, bool):
                    raise ValueError("Residual must be numeric")
                value = float(value)
                if not math.isfinite(value) or value < 0:
                    raise ValueError("Residual must be finite and nonnegative")
                rms.append(value)
            if any(not isinstance(value, (str, int)) or isinstance(value, bool)
                   for value in held_out + successful):
                raise ValueError("Scene IDs must be strings or integers")
            source = data.get("source_frame") or "at128p_lidar"
            if not isinstance(source, str):
                raise ValueError("Source frame must be a string")
        except (OSError, ValueError, TypeError, OverflowError):
            self._set_metric_value("transform", "结果异常")
            self._set_metric_value("residual", "—")
            self._set_metric_value("validation", "—")
            return False
        self._set_metric_value("transform", f"T_camera←{source}")
        self._set_metric_value("residual", f"{sum(rms) / len(rms):.2f} mm" if rms else "—")
        self._set_metric_value("validation", f"{len(set(held_out) & set(successful))}/{len(held_out)}")
        return True

    def _set_metric_value(self, key, text):
        label = self.metric_values[key]
        label.setText(text)
        label.setToolTip(text)

    def _adapter_binaries_exist(self):
        adapter = Path(self.adapter.text().strip()).expanduser()
        return (
            (adapter / "build" / "official_single").is_file() and
            (adapter / "build" / "official_multi").is_file()
        )

    def _latest_result(self):
        session = Path(self.session.text().strip()).expanduser()
        root = session / "fast_calib_results"
        if not root.is_dir():
            return None
        candidates = sorted(
            root.glob("calibration_*/multi/extrinsics.json"),
            key=lambda item: item.stat().st_mtime,
        )
        return candidates[-1] if candidates else None

    def _append_log(self, text, level=LogLevel.INFO):
        lines = str(text or "").splitlines() or [""]
        for line in lines:
            if not line.strip():
                continue
            self.local_log.appendPlainText(line)
            if self.log is not None:
                self.log.bus.append(line, LogSource.LIDAR, level)

    def _emit_status(self, text, state="neutral", level=LogLevel.INFO):
        self._set_state(state, text)
        self._append_log(text, level)
        self.status.emit(text)

    def _process_environment(self):
        environment = QProcessEnvironment.systemEnvironment()
        environment.insert("PYTHONNOUSERSITE", "1")
        environment.insert("OPENBLAS_NUM_THREADS", "1")
        current_pythonpath = environment.value("PYTHONPATH")
        pythonpath = (
            f"{PROJECT_ROOT}:{current_pythonpath}"
            if current_pythonpath else str(PROJECT_ROOT)
        )
        environment.insert("PYTHONPATH", pythonpath)
        driver_text = self.driver_script.text().strip()
        if driver_text:
            driver = Path(driver_text).expanduser().resolve()
            environment.insert("AT128P_START_SCRIPT", str(driver))
        return environment

    def _preflight_tool(self):
        if not TOOL_DIR.is_dir():
            self._emit_status(f"相机—AT128P 工具目录不存在：{TOOL_DIR}", "error",
                              LogLevel.ERROR)
            return False
        return True

    def _owner_camera_conflict(self, serial):
        """Honor six-view workers, including handles still opening or closing."""
        owner = self.window()
        connected = getattr(owner, "connected_camera_serials", None)
        occupied = set(connected()) if callable(connected) else set()
        occupied.update(getattr(owner, "preview_workers", {}))
        occupied.update(getattr(owner, "_stopping_preview_workers", {}))
        if serial in occupied:
            return (f"相机 {serial} 正由总览预览占用或正在连接/关闭；"
                    "请先在总览或相机调试页断开并等待释放")
        return ""

    def _owner_busy(self):
        owner = self.window()
        if self.camera is not None:
            return "请先断开本页相机实时预览，再打开配对采集窗口"
        if self.lidar_controller.active:
            return "请先停止本页 AT128P 点云预览，再打开一键采集窗口"
        if getattr(owner, "camera", None) is not None:
            return "请先在相机调试页断开相机，配对采集需要独占所选设备"
        if getattr(owner, "secondary_camera", None) is not None:
            return "请先停止双相机预览，配对采集需要独占相机 SDK"
        busy = self._owner_camera_conflict(self.selected_camera_serial())
        if busy:
            return busy
        lidar_page = getattr(owner, "lidar_page", None)
        controller = getattr(lidar_page, "controller", None)
        if getattr(controller, "active", False):
            return "请先停止激光雷达实时采集页，避免两个 AT128P 驱动同时运行"
        return ""

    def start_preview(self):
        if self.preview_process is not None:
            self._emit_status("配对采集预览已经在运行", "warning")
            return
        if not self._preflight_tool():
            return
        serial = self.selected_camera_serial()
        if not serial:
            self._emit_status("请在“观测与采集”中刷新设备列表并选择相机", "warning", LogLevel.WARNING)
            return
        busy = self._owner_busy()
        if busy:
            self._emit_status(busy, "warning", LogLevel.WARNING)
            return
        ros_setup = Path("/opt/ros/humble/setup.bash")
        if not ros_setup.is_file():
            self._emit_status(f"ROS 2 环境不存在：{ros_setup}", "error",
                              LogLevel.ERROR)
            return
        session = self.session_path()
        try:
            validate_capture_session(session, serial)
            if self.intrinsics.text().strip() and self._intrinsics_serial(self.intrinsics_path()) != serial:
                raise RuntimeError("当前内参不属于所选相机，请重新选择匹配的内参 JSON")
        except (RuntimeError, OSError, ValueError) as exc:
            self._emit_status(str(exc), "error", LogLevel.ERROR)
            return
        session.mkdir(parents=True, exist_ok=True)
        live_preview = TOOL_DIR / "live_preview.py"
        driver_option = ""
        if self.driver_script.text().strip():
            driver_option = (
                "--lidar-start-script "
                f"{shlex.quote(str(self.driver_script_path()))} "
            )
        intrinsic_option = (f"--intrinsics {shlex.quote(str(self.intrinsics_path()))} "
                            if self.intrinsics.text().strip() else "")
        command = (
            f"source {shlex.quote(str(ros_setup))} && "
            f"exec /usr/bin/python3 {shlex.quote(str(live_preview))} "
            f"--serial {shlex.quote(serial)} --paired-record --auto-start-lidar "
            f"{intrinsic_option}"
            f"{driver_option}"
            f"--output-dir {shlex.quote(str(session))} "
            "--window-width 1180 --preview-height 760"
        )
        process = QProcess(self)
        process.setWorkingDirectory(str(PROJECT_ROOT))
        process.setProcessEnvironment(self._process_environment())
        process.setProcessChannelMode(QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(self._read_preview_output)
        process.finished.connect(self._preview_finished)
        process.errorOccurred.connect(self._preview_error)
        self.preview_process = process
        self.preview_stopping = False
        self.local_log.appendPlainText("")
        self._emit_status(f"正在启动相机 {serial}—AT128P 配对采集：{session}", "online")
        process.start("setsid", ["/bin/bash", "-lc", command])
        self._update_buttons()
        self.active_changed.emit(True)

    def stop_preview(self):
        process = self.preview_process
        if process is None or process.state() == QProcess.NotRunning:
            return
        self.preview_stopping = True
        self._emit_status("正在停止配对采集预览", "warning")
        self._send_process_group(process, signal.SIGINT)
        self.preview_stop_button.setEnabled(False)
        QTimer.singleShot(8000, self._force_stop_preview)

    def _force_stop_preview(self):
        process = self.preview_process
        if process is None or process.state() == QProcess.NotRunning:
            return
        self._append_log("预览未在 8 秒内退出，发送 SIGTERM。", LogLevel.WARNING)
        self._send_process_group(process, signal.SIGTERM)
        QTimer.singleShot(2500, self._kill_preview)

    def _kill_preview(self):
        process = self.preview_process
        if process is None or process.state() == QProcess.NotRunning:
            return
        self._append_log("预览仍未退出，发送 SIGKILL。", LogLevel.ERROR)
        self._send_process_group(process, signal.SIGKILL)

    @staticmethod
    def _send_process_group(process, sig):
        pid = int(process.processId())
        if pid <= 0:
            process.terminate()
            return
        try:
            os.killpg(pid, sig)
        except (ProcessLookupError, PermissionError):
            process.terminate()

    def _read_preview_output(self):
        process = self.preview_process
        if process is None:
            return
        text = bytes(process.readAllStandardOutput()).decode(
            "utf-8", errors="replace")
        self._append_log(text)
        self.refresh_summary()

    def _preview_finished(self, exit_code, status):
        process = self.preview_process
        if process is not None:
            self._read_preview_output()
            process.deleteLater()
        self.preview_process = None
        crashed = status == QProcess.CrashExit
        if exit_code == 0 or self.preview_stopping:
            self._emit_status("配对采集预览已停止", "neutral")
        else:
            reason = "进程崩溃" if crashed else f"退出码 {exit_code}"
            self._emit_status(f"配对采集预览异常退出：{reason}", "error",
                              LogLevel.ERROR)
        self.preview_stopping = False
        self.refresh_summary()
        self._update_buttons()
        self.active_changed.emit(self.has_running_processes())

    def _preview_error(self, _error):
        process = self.preview_process
        if process is not None:
            self._emit_status(f"配对采集预览启动失败：{process.errorString()}",
                              "error", LogLevel.ERROR)

    def operation_command(self, operation):
        session = self.session_path()
        intrinsics = self.intrinsics_path()
        roi_source = self.roi_source_path()
        adapter = self.adapter_path()
        if operation == "build":
            return "/bin/bash", [str(adapter / "build.sh")]
        serial = self.selected_camera_serial()
        identity_args = ["--serial", serial] if serial else []
        if operation == "roi":
            return "/usr/bin/python3", [
                str(TOOL_DIR / "board_roi_extractor.py"),
                "all",
                "--session", str(session),
                "--intrinsics", str(intrinsics),
                "--output", str(roi_source),
            ] + identity_args
        command = [
            str(TOOL_DIR / "fast_calib_runner.py"),
            "--session", str(session),
            "--intrinsics", str(intrinsics),
            "--roi-source", str(roi_source),
            "--adapter", str(adapter),
            "--holdout", str(self.holdout.value()),
        ] + identity_args
        if operation == "check":
            command.append("--dry-run")
        return "/usr/bin/python3", command

    def start_operation(self, operation):
        if self.operation_process is not None:
            self._emit_status("已有 FAST-Calib 任务正在运行", "warning")
            return
        if not self._preflight_tool():
            return
        session = self.session_path()
        if operation != "build" and not session.is_dir():
            self._emit_status(f"会话目录不存在：{session}", "warning",
                              LogLevel.WARNING)
            return
        if operation in ("roi", "check", "solve") and not self.intrinsics_path().is_file():
            self._emit_status("请先选择有效的相机内参 JSON",
                              "warning", LogLevel.WARNING)
            return
        if operation in ("roi", "check", "solve"):
            try:
                validate_session_identity(
                    session, self.intrinsics_path(), self.selected_camera_serial() or None)
            except (RuntimeError, OSError, ValueError) as exc:
                self._emit_status(str(exc), "error", LogLevel.ERROR)
                return
        program, arguments = self.operation_command(operation)
        process = QProcess(self)
        process.setWorkingDirectory(str(TOOL_DIR))
        process.setProcessEnvironment(self._process_environment())
        process.setProcessChannelMode(QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(self._read_operation_output)
        process.finished.connect(self._operation_finished)
        process.errorOccurred.connect(self._operation_error)
        self.operation_process = process
        self.operation_name = operation
        self._result_from_output = None
        messages = {
            "build": "正在编译 FAST-Calib 离线适配器",
            "roi": "正在生成或刷新板面 ROI",
            "check": "正在检查 FAST-Calib 输入",
            "solve": "正在运行 FAST-Calib 求解",
        }
        self._emit_status(messages[operation], "online")
        process.start(program, arguments)
        self._update_buttons()
        self.active_changed.emit(True)

    def _read_operation_output(self):
        process = self.operation_process
        if process is None:
            return
        text = bytes(process.readAllStandardOutput()).decode(
            "utf-8", errors="replace")
        for line in text.splitlines():
            if line.startswith("RESULT_JSON "):
                self._result_from_output = Path(
                    line[len("RESULT_JSON "):].strip()).expanduser()
            self._append_log(line)

    def _operation_finished(self, exit_code, _status):
        operation = self.operation_name or "任务"
        process = self.operation_process
        if process is not None:
            self._read_operation_output()
            process.deleteLater()
        self.operation_process = None
        self.operation_name = None
        if self._result_from_output is not None:
            self.result_path = self._result_from_output
        labels = {
            "build": "适配器编译",
            "roi": "ROI 生成",
            "check": "输入检查",
            "solve": "FAST-Calib 求解",
        }
        if exit_code == 0:
            self._emit_status(f"{labels.get(operation, operation)}完成", "neutral")
        else:
            self._emit_status(
                f"{labels.get(operation, operation)}失败，退出码 {exit_code}；请查看日志",
                "error", LogLevel.ERROR)
        self.refresh_summary()
        self._update_buttons()
        self.active_changed.emit(self.has_running_processes())

    def _operation_error(self, _error):
        process = self.operation_process
        if process is not None:
            self._emit_status(f"FAST-Calib 任务启动失败：{process.errorString()}",
                              "error", LogLevel.ERROR)

    def stop_operation(self):
        process = self.operation_process
        if process is None or process.state() == QProcess.NotRunning:
            return
        self._emit_status("正在停止 FAST-Calib 任务", "warning")
        process.terminate()
        if not process.waitForFinished(2500):
            process.kill()
            process.waitForFinished(800)

    def open_solver_window(self):
        if self.solver_window_process is not None:
            self._emit_status("独立 FAST-Calib 求解窗口已经在运行", "warning")
            return
        if not self._preflight_tool():
            return
        session = self.session_path()
        session.mkdir(parents=True, exist_ok=True)
        process = QProcess(self)
        process.setWorkingDirectory(str(TOOL_DIR))
        process.setProcessEnvironment(self._process_environment())
        process.setProcessChannelMode(QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(self._read_solver_window_output)
        process.finished.connect(self._solver_window_finished)
        process.errorOccurred.connect(self._solver_window_error)
        self.solver_window_process = process
        arguments = [str(TOOL_DIR / "fast_calib_gui.py"), "--session", str(session)]
        if self.intrinsics.text().strip():
            arguments += ["--intrinsics", str(self.intrinsics_path())]
        if self.selected_camera_serial():
            arguments += ["--serial", self.selected_camera_serial()]
        process.start("/usr/bin/python3", arguments)
        self._emit_status(f"已打开独立 FAST-Calib 求解窗口：{session}", "online")
        self._update_buttons()
        self.active_changed.emit(True)

    def _read_solver_window_output(self):
        process = self.solver_window_process
        if process is None:
            return
        text = bytes(process.readAllStandardOutput()).decode(
            "utf-8", errors="replace")
        self._append_log(text)

    def _solver_window_finished(self, exit_code, _status):
        process = self.solver_window_process
        if process is not None:
            self._read_solver_window_output()
            process.deleteLater()
        self.solver_window_process = None
        if exit_code == 0:
            self._emit_status("独立 FAST-Calib 求解窗口已关闭", "neutral")
        else:
            self._emit_status(f"独立 FAST-Calib 求解窗口退出码 {exit_code}",
                              "warning", LogLevel.WARNING)
        self.refresh_summary()
        self._update_buttons()
        self.active_changed.emit(self.has_running_processes())

    def _solver_window_error(self, _error):
        process = self.solver_window_process
        if process is not None:
            self._emit_status(f"独立求解窗口启动失败：{process.errorString()}",
                              "error", LogLevel.ERROR)

    def _open_path(self, path, create=False):
        path = Path(path).expanduser()
        if create:
            path.mkdir(parents=True, exist_ok=True)
        if not path.exists():
            self._emit_status(f"路径不存在：{path}", "warning", LogLevel.WARNING)
            return
        QDesktopServices.openUrl(QUrl.fromLocalFile(str(path.resolve())))

    def open_latest_result(self):
        latest = self._latest_result() or self.result_path
        if latest is not None:
            path = latest.parent if latest.is_file() else latest
            self._open_path(path)
            return
        self._emit_status("当前会话尚无标定结果；历史基线请从输入准备页单独打开", "neutral")

    def local_log_clear(self):
        self.local_log.clear()

    def _update_buttons(self):
        preview_running = (
            self.preview_process is not None and
            self.preview_process.state() != QProcess.NotRunning
        )
        operation_running = (
            self.operation_process is not None and
            self.operation_process.state() != QProcess.NotRunning
        )
        solver_running = (
            self.solver_window_process is not None and
            self.solver_window_process.state() != QProcess.NotRunning
        )
        live_active = self.camera is not None or self.lidar_controller.active
        self.preview_button.setEnabled(
            bool(self.selected_camera_serial()) and not preview_running and not live_active and not operation_running)
        self.preview_button.setToolTip(
            f"使用所选相机 {self.selected_camera_serial()} 与 AT128P 采集配对数据"
            if self.selected_camera_serial() else "请先在上方设备列表中选择相机")
        self.preview_stop_button.setEnabled(preview_running)
        for button in (self.build_button, self.roi_button, self.check_button,
                       self.solve_button):
            button.setEnabled(not operation_running)
        self.stop_operation_button.setEnabled(operation_running)
        self.solver_window_button.setEnabled(not solver_running)
        self.solver_window_button.setText(
            "窗口运行中" if solver_running else "独立窗口")
        self.update_camera_controls()
        if not self.lidar_controller.active:
            self.lidar_start_button.setEnabled(not preview_running)

    def has_running_processes(self):
        return any(
            process is not None and process.state() != QProcess.NotRunning
            for process in (
                self.preview_process,
                self.operation_process,
                self.solver_window_process,
            )
        ) or self.camera is not None or self.lidar_controller.active

    def status_summary(self):
        if self.camera is not None and self.lidar_controller.active:
            return "观测中", "所选相机与 AT128P 实时预览已启动", "online"
        if self.camera is not None:
            return "相机已连接", f"当前相机：{self.selected_camera_serial()}", "online"
        if self.lidar_controller.active:
            return "点云在线", "AT128P 点云正在实时显示", "online"
        if self.preview_process is not None and self.preview_process.state() != QProcess.NotRunning:
            return "采集中", "相机—AT128P 配对预览运行中", "online"
        if self.operation_process is not None and self.operation_process.state() != QProcess.NotRunning:
            name = self.operation_name or "FAST-Calib"
            return "求解中", f"{name} 任务运行中", "online"
        if self.solver_window_process is not None and self.solver_window_process.state() != QProcess.NotRunning:
            return "窗口运行", "独立 FAST-Calib 求解窗口", "online"
        scenes = self.metric_values["scenes"].text()
        return "就绪", f"会话 {scenes} 组 scene，可进入采集或求解", "neutral"

    def shutdown(self):
        self.disconnect_camera()
        self.lidar_controller.shutdown()
        self.preview_stopping = True
        self._stop_process_now(self.preview_process, group=True)
        self.preview_process = None
        self._stop_process_now(self.operation_process, group=False)
        self.operation_process = None
        self._stop_process_now(self.solver_window_process, group=False)
        self.solver_window_process = None
        if self.owns_camera_sdk and self.camera_sdk is not None:
            try:
                self.camera_sdk.MvCamera.MV_CC_Finalize()
            except Exception as exc:
                self._append_log(f"释放 FAST-Calib MVS SDK 时出错：{exc}",
                                 LogLevel.WARNING)
        self.camera_sdk = None
        self.owns_camera_sdk = False
        self._update_buttons()

    def _stop_process_now(self, process, group=False):
        if process is None or process.state() == QProcess.NotRunning:
            return
        if group:
            self._send_process_group(process, signal.SIGINT)
        else:
            process.terminate()
        if not process.waitForFinished(5000):
            if group:
                self._send_process_group(process, signal.SIGTERM)
            else:
                process.kill()
            process.waitForFinished(1500)
        if process.state() != QProcess.NotRunning:
            process.kill()
            process.waitForFinished(500)
