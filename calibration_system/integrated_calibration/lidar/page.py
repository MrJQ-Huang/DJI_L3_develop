"""AT128/QT128 LiDAR page: live preview and device-specific configuration."""
import shlex
import sys
from datetime import datetime
from pathlib import Path

from PyQt5.QtCore import QProcess, Qt, pyqtSignal
from PyQt5.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPlainTextEdit,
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

from .controller import BRIDGE_BINARY, DRIVER_ROOT, START_SCRIPT, LidarController
from .rosbag_controller import RosbagController
from .view import PointCloudView
from .presentation import lidar_status_presentation
from .devices import device_defaults
from calibration_system.ui.components import (
    Panel,
    SectionHeader,
    SharedLogProxy,
)
from calibration_system.ui.shared_logging import LogLevel, LogSource


_FRAME_ID = "hesai_lidar"
_POINT_TOPIC = "/hesai/points"


class LidarPage(QWidget):
    """A compact operator surface around the existing LiDAR controller."""

    presentation_changed = pyqtSignal()

    def __init__(self, parent=None, log_bus=None):
        super().__init__(parent)
        self.setObjectName("lidarPage")
        self.controller = LidarController(self)
        self.rosbag = RosbagController(
            self, setup_script="/opt/ros/humble/setup.bash")
        self.playback_stream_process = None
        self.playback_stream_buffer = ""
        self.playback_topic = _POINT_TOPIC
        self._active = False
        self._playback_active = False
        self._recording_active = False
        self._last_frame = {}
        # The controller emits its human-readable state on every received
        # frame.  Keep the last forwarded status so the shared LIDAR stream
        # contains transitions, not one identical line per frame.
        self._last_logged_controller_status = None
        self._compact_layout = None
        self._inspector_override = None
        self._model = "AT128"
        self._device_settings = {
            "QT128": tuple(device_defaults("QT128")[key] for key in
                           ("device_ip", "host_ip", "port", "source_port", "correction", "firetimes")),
        }

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(10)

        settings_panel = Panel(self, "lidarConfigPanel")
        settings_layout = QVBoxLayout(settings_panel)
        settings_layout.setContentsMargins(14, 10, 14, 10)
        settings_layout.setSpacing(7)

        header = QHBoxLayout()
        header.setContentsMargins(0, 0, 0, 0)
        header.setSpacing(8)
        heading = QVBoxLayout()
        heading.setContentsMargins(0, 0, 0, 0)
        heading.setSpacing(1)
        title = QLabel("设备与网络")
        title.setObjectName("lidarConfigTitle")
        heading.addWidget(title)
        hint = QLabel("启动前确认网口地址和此设备的角度校正文件。")
        hint.setObjectName("lidarConfigHint")
        hint.setWordWrap(True)
        heading.addWidget(hint)
        header.addLayout(heading, 1)
        self.state_dot = QLabel()
        self.state_dot.setObjectName("lidarStatusDot")
        self.state_dot.setFixedSize(10, 10)
        self.state = QLabel("未启动")
        self.state.setObjectName("lidarState")
        self.state.setProperty("state", "offline")
        self.state.setWordWrap(True)
        self.state.setMinimumWidth(0)
        settings_layout.addLayout(header)

        defaults = device_defaults("AT128")
        self.device_ip = QLineEdit(defaults["device_ip"])
        self.host_ip = QLineEdit(defaults["host_ip"])
        self.port = QSpinBox()
        self.port.setRange(1, 65535)
        self.port.setValue(defaults["port"])
        self.source_port = QSpinBox()
        self.source_port.setRange(0, 65535)
        self.source_port.setValue(defaults["source_port"])
        self.source_port.setSpecialValueText("不限定")
        self.correction = QLineEdit(defaults["correction"])
        self.correction.setCursorPosition(0)
        self.correction.setToolTip(self.correction.text())
        self.choose = QPushButton("选择文件")
        self.choose.setObjectName("lidarChooseButton")
        self.choose.clicked.connect(self.choose_correction)
        self.firetimes = QLineEdit()
        self.firetimes.setMinimumWidth(0)
        self.firetimes.textChanged.connect(self.firetimes.setToolTip)
        self.choose_firetimes = QPushButton("选择文件")
        self.choose_firetimes.setObjectName("lidarChooseButton")
        self.choose_firetimes.clicked.connect(self.choose_firetime)

        fields = QGridLayout()
        fields.setContentsMargins(0, 0, 0, 0)
        fields.setHorizontalSpacing(7)
        fields.setVerticalSpacing(5)
        self.network_fields = fields
        self.network_field_pairs = []
        field_specs = (
            ("设备 IP", self.device_ip),
            ("本机 IP", self.host_ip),
            ("UDP 端口", self.port),
            ("源端口", self.source_port),
        )
        for column, (label_text, control) in enumerate(field_specs):
            label = QLabel(label_text)
            label.setObjectName("lidarFieldLabel")
            self.network_field_pairs.append((label, control))
        correction_label = QLabel("角度校正")
        correction_label.setObjectName("lidarFieldLabel")
        self.correction_field_items = (
            correction_label, self.correction, self.choose)
        settings_layout.addLayout(fields)

        actions = QHBoxLayout()
        actions.setContentsMargins(0, 0, 0, 0)
        actions.setSpacing(7)
        self.model_selector = QComboBox()
        self.model_selector.setObjectName("lidarModelSelector")
        self.model_selector.addItems(["AT128", "QT128"])
        self.model_selector.setMinimumWidth(100)
        self.model_selector.setToolTip("激光雷达型号")
        actions.addWidget(self.model_selector)
        self.start_button = QPushButton("启动采集")
        self.start_button.setObjectName("primaryButton")
        self.stop_button = QPushButton("停止采集")
        self.stop_button.setObjectName("lidarSecondaryButton")
        self.stop_button.setEnabled(False)
        self.reset_button = QPushButton("重置视角")
        self.reset_button.setObjectName("lidarSecondaryButton")
        actions.addWidget(self.start_button)
        actions.addWidget(self.stop_button)
        actions.addWidget(self.reset_button)
        self.point_mode_button = QPushButton("预览点")
        self.point_mode_button.setObjectName("lidarSecondaryButton")
        self.point_mode_button.setCheckable(True)
        self.point_mode_button.setToolTip("切换全部有效点 / 预览点")
        self.point_mode_button.toggled.connect(self._set_point_mode)
        actions.addWidget(self.point_mode_button)
        actions.addStretch(1)
        self.inspector_toggle = QPushButton("参数与数据")
        self.inspector_toggle.setObjectName("inspectorToggle")
        self.inspector_toggle.setCheckable(True)
        self.inspector_toggle.setChecked(True)
        self.inspector_toggle.setToolTip("展开或收起监测、设备配置与录制回放面板")
        actions.addWidget(self.inspector_toggle)
        self.config_file_hint = QLabel()
        self.config_file_hint.setObjectName("lidarConfigHint")
        self.config_file_hint.setWordWrap(True)
        settings_layout.addWidget(self.config_file_hint)
        settings_layout.addStretch(1)
        toolbar_panel = Panel(self, "workbenchToolbar")
        toolbar_layout = QVBoxLayout(toolbar_panel)
        toolbar_layout.setContentsMargins(12, 8, 12, 8)
        toolbar_layout.addLayout(actions)
        layout.addWidget(toolbar_panel)

        workspace = QSplitter(Qt.Horizontal, self)
        workspace.setObjectName("lidarWorkspace")
        workspace.setChildrenCollapsible(False)
        workspace.setHandleWidth(7)
        self.workspace = workspace

        view_panel = Panel(self, "lidarViewPanel")
        self.view_panel = view_panel
        view_panel.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        view_layout = QVBoxLayout(view_panel)
        view_layout.setContentsMargins(11, 10, 11, 11)
        view_layout.setSpacing(7)
        view_header = QHBoxLayout()
        view_header.setContentsMargins(2, 0, 2, 0)
        view_title = QLabel("实时点云预览")
        view_title.setObjectName("panelTitle")
        view_header.addWidget(view_title)
        view_header.addStretch(1)
        self.stats = QLabel("等待点云数据")
        self.stats.setObjectName("lidarTelemetryHint")
        self.stats.setWordWrap(True)
        self.stats.setMinimumWidth(0)
        view_header.addWidget(self.stats)
        view_layout.addLayout(view_header)
        self.view = PointCloudView()
        self.view.setObjectName("pointCloudView")
        self.view.setMinimumSize(160, 220)
        self.view.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        view_layout.addWidget(self.view, 1)
        footer = QLabel("强度着色 · /hesai/points")
        footer.setObjectName("lidarTelemetryHint")
        footer.setWordWrap(True)
        footer.setMinimumWidth(0)
        footer.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        footer_row = QHBoxLayout()
        footer_row.addWidget(footer, 1)
        point_size_label = QLabel("点大小")
        point_size_label.setObjectName("lidarTelemetryHint")
        self.point_size_slider = QSlider(Qt.Horizontal)
        self.point_size_slider.setObjectName("lidarPointSizeSlider")
        self.point_size_slider.setRange(self.view.MIN_POINT_SIZE, self.view.MAX_POINT_SIZE)
        self.point_size_slider.setValue(self.view.point_size)
        self.point_size_slider.setMinimumWidth(60)
        self.point_size_slider.setMaximumWidth(180)
        self.point_size_slider.setAccessibleName("点大小")
        self.point_size_slider.setToolTip("点直径（逻辑像素）")
        point_size_label.setBuddy(self.point_size_slider)
        self.point_size_value = QLabel(f"{self.view.point_size} px")
        self.point_size_value.setObjectName("lidarTelemetryHint")
        self.point_size_value.setFixedWidth(
            self.point_size_value.fontMetrics().horizontalAdvance("8 px") + 4)
        self.point_size_value.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        self.point_size_slider.valueChanged.connect(self.view.set_point_size)
        self.point_size_slider.valueChanged.connect(
            lambda size: self.point_size_value.setText(f"{size} px"))
        footer_row.addWidget(point_size_label)
        footer_row.addWidget(self.point_size_slider, 1)
        footer_row.addWidget(self.point_size_value)
        view_layout.addLayout(footer_row)
        workspace.addWidget(view_panel)

        telemetry_panel = Panel(self, "lidarTelemetryPanel")
        self.telemetry_panel = telemetry_panel
        telemetry_panel.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Expanding)
        telemetry_layout = QVBoxLayout(telemetry_panel)
        telemetry_layout.setContentsMargins(11, 10, 11, 10)
        telemetry_layout.setSpacing(8)
        telemetry_layout.addWidget(
            SectionHeader("实时遥测", "设备未启动时不展示模拟数据"))
        # Keep the canvas toolbar for actions. Device status is already present
        # in the application header; detailed messages belong in this inspector.
        self.connection_row = QFrame()
        self.connection_row.setObjectName("lidarInfoRow")
        connection_layout = QHBoxLayout(self.connection_row)
        connection_layout.setContentsMargins(2, 5, 2, 5)
        connection_layout.setSpacing(8)
        connection_label = QLabel("采集状态")
        connection_label.setObjectName("lidarInfoKey")
        connection_layout.addWidget(connection_label)
        connection_layout.addWidget(self.state_dot)
        self.state.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        self.state.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        connection_layout.addWidget(self.state, 1)
        telemetry_layout.addWidget(self.connection_row)

        metrics = QGridLayout()
        metrics.setContentsMargins(0, 0, 0, 0)
        metrics.setHorizontalSpacing(7)
        metrics.setVerticalSpacing(7)
        self.metric_values = {}
        for index, (key, label_text, initial) in enumerate((
                ("rate", "帧率", "—"),
                ("valid", "有效点", "—"),
                ("raw", "原始点", "—"),
                ("preview", "显示点", "—"))):
            cell = QFrame()
            cell.setObjectName("lidarMetricCell")
            cell_layout = QVBoxLayout(cell)
            cell_layout.setContentsMargins(9, 7, 9, 7)
            cell_layout.setSpacing(1)
            label = QLabel(label_text.upper())
            label.setObjectName("lidarMetricLabel")
            value = QLabel(initial)
            value.setObjectName("lidarMetricValue")
            value.setProperty("muted", True)
            cell_layout.addWidget(label)
            cell_layout.addWidget(value)
            self.metric_values[key] = value
            metrics.addWidget(cell, index // 2, index % 2)
        telemetry_layout.addLayout(metrics)

        telemetry_layout.addWidget(self._section_label("链路与输出"))
        info_grid = QVBoxLayout()
        info_grid.setContentsMargins(0, 0, 0, 0)
        info_grid.setSpacing(0)
        self.info_values = {}
        for key, label_text, value in (
                ("frame_id", "坐标系", _FRAME_ID),
                ("udp", "UDP 端口", "2369"),
                ("source", "源端口过滤", "10000"),
                ("topic", "ROS 2 输出", _POINT_TOPIC),
                ("stale", "数据状态", "未启动")):
            row, value_label = self._info_row(label_text, value)
            self.info_values[key] = value_label
            info_grid.addWidget(row)
        telemetry_layout.addLayout(info_grid)

        telemetry_layout.addWidget(self._section_label("校正文件"))
        self.correction_status = QLabel()
        self.correction_status.setObjectName("lidarInfoValue")
        self.correction_status.setWordWrap(True)
        self.correction_status.setTextInteractionFlags(Qt.TextSelectableByMouse)
        telemetry_layout.addWidget(self.correction_status)
        self.correction_path = QLabel()
        self.correction_path.setObjectName("lidarTelemetryHint")
        self.correction_path.setWordWrap(True)
        self.correction_path.setTextInteractionFlags(Qt.TextSelectableByMouse)
        telemetry_layout.addWidget(self.correction_path)
        telemetry_layout.addStretch(1)
        layout.addWidget(workspace, 1)

        rosbag_panel = Panel(self, "lidarRosbagPanel")
        rosbag_layout = QVBoxLayout(rosbag_panel)
        rosbag_layout.setContentsMargins(11, 9, 11, 9)
        rosbag_layout.setSpacing(7)
        rosbag_header = QHBoxLayout()
        rosbag_header.setContentsMargins(0, 0, 0, 0)
        rosbag_header.addWidget(SectionHeader("回放数据", "请先停止实时采集，再启动回放。"))
        rosbag_header.addStretch(1)
        self.rosbag_status = QLabel("rosbag 就绪")
        self.rosbag_status.setObjectName("lidarRosbagStatus")
        self.rosbag_status.setWordWrap(True)
        rosbag_layout.addLayout(rosbag_header)

        rosbag_grid = QGridLayout()
        rosbag_grid.setContentsMargins(0, 0, 0, 0)
        rosbag_grid.setHorizontalSpacing(7)
        rosbag_grid.setVerticalSpacing(5)
        self.rosbag_grid = rosbag_grid
        default_bag_root = (
            Path(__file__).resolve().parents[3] / "data" / "lidar" / "rosbags")
        self.record_root = QLineEdit(str(default_bag_root))
        self.record_name = QLineEdit(
            "at128_" + datetime.now().strftime("%Y%m%d_%H%M%S"))
        self.record_choose = QPushButton("目录")
        self.record_choose.setObjectName("lidarSecondaryButton")
        self.record_start = QPushButton("开始录制")
        self.record_start.setObjectName("lidarPrimaryButton")
        self.record_stop = QPushButton("停止录制")
        self.record_stop.setObjectName("lidarSecondaryButton")
        self.record_stop.setEnabled(False)
        self.bag_path = QLineEdit("")
        self.bag_path.setPlaceholderText("选择 rosbag2 目录")
        self.bag_choose = QPushButton("选择回放")
        self.bag_choose.setObjectName("lidarSecondaryButton")
        self.play_rate = QDoubleSpinBox()
        self.play_rate.setRange(0.05, 20.0)
        self.play_rate.setDecimals(2)
        self.play_rate.setSingleStep(0.25)
        self.play_rate.setValue(1.0)
        self.play_loop = QCheckBox("循环")
        self.play_start = QPushButton("开始回放")
        self.play_start.setObjectName("lidarPrimaryButton")
        self.play_stop = QPushButton("停止回放")
        self.play_stop.setObjectName("lidarSecondaryButton")
        self.play_stop.setEnabled(False)
        for widget in (
                self.record_root, self.record_name, self.bag_path):
            widget.setMinimumWidth(0)
            widget.setToolTip(widget.text())
            widget.textChanged.connect(widget.setToolTip)
        self.record_root_label = QLabel("录制目录")
        self.record_name_label = QLabel("bag 名称")
        self.bag_path_label = QLabel("回放目录")
        self.play_rate_label = QLabel("速率")
        for label in (
                self.record_root_label, self.record_name_label,
                self.bag_path_label, self.play_rate_label):
            label.setObjectName("lidarFieldLabel")
        rosbag_layout.addLayout(rosbag_grid)
        self.bag_info = QLabel("选择含 metadata.yaml 的 rosbag2 目录，回放点云将在主画布显示。")
        self.bag_info.setObjectName("lidarTelemetryHint")
        self.bag_info.setWordWrap(True)
        self.bag_info.setTextInteractionFlags(Qt.TextSelectableByMouse)
        rosbag_layout.addWidget(self.bag_info)
        rosbag_layout.addStretch(1)

        record_panel = Panel(self, "lidarRosbagPanel")
        record_layout = QVBoxLayout(record_panel)
        record_layout.setContentsMargins(12, 10, 12, 10)
        record_layout.setSpacing(8)
        record_layout.addWidget(SectionHeader(
            "录制点云", "录制前会确认 /hesai/points 数据流已存在。"))
        self.record_grid = QGridLayout()
        self.record_grid.setHorizontalSpacing(7)
        self.record_grid.setVerticalSpacing(7)
        record_layout.addLayout(self.record_grid)
        record_layout.addStretch(1)

        self.inspector = QTabWidget()
        self.inspector.setObjectName("workbenchTabs")
        self.inspector.setMinimumWidth(0)
        self.inspector.setDocumentMode(False)
        for name, panel in (("监测", telemetry_panel), ("设备", settings_panel),
                            ("录制", record_panel), ("回放", rosbag_panel)):
            scroll = QScrollArea()
            scroll.setObjectName("inspectorScroll")
            scroll.setFrameShape(QFrame.NoFrame)
            scroll.setWidgetResizable(True)
            scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
            scroll.setMinimumWidth(0)
            scroll.setWidget(panel)
            self.inspector.addTab(scroll, name)
        workspace.addWidget(self.inspector)
        workspace.setStretchFactor(0, 1)
        workspace.setStretchFactor(1, 0)
        self.inspector_toggle.toggled.connect(self._set_inspector_visible)

        summary_panel = Panel(self, "lidarSummaryPanel")
        summary_layout = QHBoxLayout(summary_panel)
        summary_layout.setContentsMargins(11, 7, 11, 7)
        summary_layout.setSpacing(8)
        self.summary = QLabel(
            "源端口默认过滤 10000；停止操作只结束本机采集进程，不改变雷达供电或配置。")
        self.summary.setObjectName("lidarTelemetryHint")
        self.summary.setWordWrap(True)
        summary_layout.addWidget(self.summary, 1)
        summary_layout.addWidget(self.rosbag_status, 1)
        layout.addWidget(summary_panel)

        if log_bus is None:
            log_panel = Panel(self)
            log_layout = QVBoxLayout(log_panel)
            log_layout.setContentsMargins(12, 8, 12, 8)
            log_layout.setSpacing(5)
            log_layout.addWidget(SectionHeader("运行日志"))
            self.log = QPlainTextEdit()
            self.log.setReadOnly(True)
            self.log.setMaximumBlockCount(150)
            self.log.setMaximumHeight(92)
            self.log.setObjectName("logView")
            log_layout.addWidget(self.log)
            layout.addWidget(log_panel)
        else:
            self.log = SharedLogProxy(log_bus, LogSource.LIDAR)

        self.start_button.clicked.connect(self.start)
        self.stop_button.clicked.connect(self.controller.stop)
        self.reset_button.clicked.connect(self.view.reset_view)
        self.record_choose.clicked.connect(self.choose_record_root)
        self.record_start.clicked.connect(self.start_recording)
        self.record_stop.clicked.connect(self.rosbag.stop_record)
        self.bag_choose.clicked.connect(self.choose_bag)
        self.play_start.clicked.connect(self.start_playback)
        self.play_stop.clicked.connect(self.stop_playback)
        self.correction.textChanged.connect(self._refresh_correction_status)
        self.firetimes.textChanged.connect(self._refresh_correction_status)
        self.model_selector.currentTextChanged.connect(self._select_model)
        self.port.valueChanged.connect(self._refresh_config_status)
        self.source_port.valueChanged.connect(self._refresh_config_status)
        self.controller.status.connect(self._on_controller_status)
        self.controller.log.connect(self.log.appendPlainText)
        self.controller.frame.connect(self.show_frame)
        self.controller.active_changed.connect(self.set_active)
        self.rosbag.status.connect(self._on_rosbag_status)
        self.rosbag.log.connect(self.log.appendPlainText)
        self.rosbag.recording_changed.connect(self.set_recording)
        self.rosbag.playback_changed.connect(self.set_playback)
        self.rosbag.playback_finished.connect(self._playback_finished)

        self._refresh_config_status()
        self._refresh_correction_status()
        self._set_link_state("offline", "激光雷达未启动", "未启动")
        self._apply_responsive_layout()
        self._apply_network_layout()
        self._apply_rosbag_layout()
        self._log_startup_check()

    def _append_lidar_log(self, text, level=LogLevel.INFO):
        """Write a LiDAR record in both shared and standalone page modes."""
        text = str(text or "").strip()
        if not text:
            return
        if hasattr(self.log, "bus"):
            self.log.bus.append(text, LogSource.LIDAR, level)
        else:
            self.log.appendPlainText(text)

    def _log_startup_check(self):
        """Report driver readiness without probing or changing the network."""
        checks = (
            ("AT128 启动脚本", START_SCRIPT),
            ("AT128 bridge", BRIDGE_BINARY),
            ("角度校正文件", Path(self.correction.text().strip()).expanduser()),
        )
        missing = [name for name, path in checks if not path.is_file()]
        if missing:
            self._append_lidar_log(
                "LiDAR 启动自检：驱动未就绪，缺少 " + "、".join(missing),
                LogLevel.WARNING,
            )
        else:
            self._append_lidar_log("LiDAR 启动自检：驱动文件和角度校正文件已就绪")
        self._append_lidar_log(
            "LiDAR 当前未启动；未执行网口探测，点击‘启动采集’后检查设备和 UDP 链路"
        )

    def _apply_network_layout(self):
        """Keep device fields readable inside the narrow inspector."""
        if not hasattr(self, "network_fields"):
            return
        fields = self.network_fields
        if fields.count():
            return
        for row, (label, control) in enumerate(self.network_field_pairs):
            control.setMinimumWidth(0)
            fields.addWidget(label, row, 0)
            fields.addWidget(control, row, 1)
        correction_label, correction, choose = self.correction_field_items
        correction.setMinimumWidth(0)
        fields.addWidget(correction_label, 4, 0, 1, 2)
        fields.addWidget(correction, 5, 0, 1, 2)
        fields.addWidget(choose, 6, 1)
        fields.addWidget(QLabel("发射时间校正"), 7, 0, 1, 2)
        fields.addWidget(self.firetimes, 8, 0, 1, 2)
        fields.addWidget(self.choose_firetimes, 9, 1)
        fields.setColumnStretch(1, 1)

    def _apply_responsive_layout(self):
        """Use a focus switch on small screens instead of tiny stacked panels."""
        if not hasattr(self, "inspector"):
            return
        narrow = self.width() < 900
        if narrow == self._compact_layout:
            return
        self._compact_layout = narrow
        if narrow:
            self.workspace.setOrientation(Qt.Vertical)
            self.inspector.setMaximumWidth(16777215)
            self.inspector.setMaximumHeight(16777215)
        else:
            self.workspace.setOrientation(Qt.Horizontal)
            self.inspector.setMaximumWidth(420)
            self.inspector.setMaximumHeight(16777215)
            self.workspace.setSizes([max(400, self.width() - 340), 330])
        visible = not narrow if self._inspector_override is None else self._inspector_override
        self.inspector_toggle.blockSignals(True)
        self.inspector_toggle.setChecked(visible)
        self.inspector_toggle.blockSignals(False)
        self._apply_inspector_visibility(visible)

    def _set_inspector_visible(self, visible):
        self._inspector_override = bool(visible)
        self._apply_inspector_visibility(visible)

    def _apply_inspector_visibility(self, visible):
        self.inspector.setVisible(visible)
        self.view_panel.setVisible(not (visible and self._compact_layout))
        self.inspector_toggle.setText(
            "返回点云" if visible and self._compact_layout else "参数与数据")

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._apply_responsive_layout()
        self._apply_network_layout()
        self._apply_rosbag_layout()

    def heightForWidth(self, width):
        """Let the canvas shrink before the containing page starts scrolling.

        Wrapped status labels make QWidget report a height-for-width policy.
        Its default implementation then adds the splitter's *preferred* height,
        including every inspector tab, to the page's outer scroll minimum.
        The flexible canvas and locally scrollable tabs need only their actual
        minimum height; otherwise a 534 px viewport gets a 626 px page.
        """
        layout = self.layout()
        return layout.minimumHeightForWidth(width) if layout else -1

    def _apply_rosbag_layout(self):
        if not hasattr(self, "record_grid") or self.record_grid.count():
            return
        record = self.record_grid
        record.addWidget(self.record_root_label, 0, 0, 1, 2)
        record.addWidget(self.record_root, 1, 0, 1, 2)
        record.addWidget(self.record_choose, 2, 1)
        record.addWidget(self.record_name_label, 3, 0, 1, 2)
        record.addWidget(self.record_name, 4, 0, 1, 2)
        record.addWidget(self.record_start, 5, 0)
        record.addWidget(self.record_stop, 5, 1)
        record.setColumnStretch(0, 1)
        record.setColumnStretch(1, 1)
        grid = self.rosbag_grid
        grid.addWidget(self.bag_path_label, 0, 0, 1, 2)
        grid.addWidget(self.bag_path, 1, 0, 1, 2)
        grid.addWidget(self.bag_choose, 2, 1)
        grid.addWidget(self.play_rate_label, 3, 0)
        grid.addWidget(self.play_rate, 3, 1)
        grid.addWidget(self.play_loop, 4, 0, 1, 2)
        grid.addWidget(self.play_start, 5, 0)
        grid.addWidget(self.play_stop, 5, 1)
        grid.setColumnStretch(0, 1)
        grid.setColumnStretch(1, 1)

    def _section_label(self, text):
        label = QLabel(text)
        label.setObjectName("panelTitle")
        label.setContentsMargins(0, 3, 0, 0)
        return label

    def _info_row(self, key_text, value_text):
        row = QFrame()
        row.setObjectName("lidarInfoRow")
        row_layout = QHBoxLayout(row)
        row_layout.setContentsMargins(2, 7, 2, 7)
        row_layout.setSpacing(8)
        key_label = QLabel(key_text)
        key_label.setObjectName("lidarInfoKey")
        value_label = QLabel(value_text)
        value_label.setObjectName("lidarInfoValue")
        value_label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        value_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        row_layout.addWidget(key_label)
        row_layout.addWidget(value_label, 1)
        row.setMinimumHeight(28)
        value_label.setMinimumHeight(17)
        return row, value_label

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

    def _set_metric(self, key, value, muted=False):
        label = self.metric_values[key]
        label.setText(str(value))
        label.setProperty("muted", bool(muted))
        label.style().unpolish(label)
        label.style().polish(label)
        label.update()

    def _set_link_state(self, state, text, data_state):
        # An intentionally stopped device is neutral, not a fault. Retain the
        # semantic state used by acquisition controls and style it separately.
        idle_messages = {
            "激光雷达未启动": "未启动",
            "激光雷达采集已停止": "已停止",
            "正在停止激光雷达采集…": "正在停止…",
        }
        tone = "neutral" if state == "offline" and text in idle_messages else state
        if state == "waiting":
            tone = "neutral"
        self.state_dot.setProperty("tone", tone)
        self.state.setProperty("tone", tone)
        self._set_label_state(self.state_dot, state)
        self._set_label_state(self.state, state)
        self.state.setText(idle_messages.get(text, text))
        self.state.setToolTip(text)
        self.info_values["stale"].setText(data_state)
        self._set_label_state(
            self.info_values["stale"],
            "good" if state == "online" else
            "warning" if state in ("stale", "waiting") else
            "neutral" if tone == "neutral" else "bad")
        self.view.set_stream_state(state)
        self.presentation_changed.emit()

    def _refresh_config_status(self):
        source = self.source_port.value()
        self.info_values["udp"].setText(str(self.port.value()))
        self.info_values["source"].setText(
            "不限定" if source == 0 else str(source))
        self.summary.setText(
            f"源端口{'不限定' if source == 0 else f'过滤 {source}'}；"
            "停止操作只结束本机采集进程，不改变雷达供电或配置。")

    def _refresh_correction_status(self):
        path_text = self.correction.text().strip()
        path = Path(path_text).expanduser() if path_text else None
        exists = bool(path and path.is_file())
        self.correction_status.setText(
            "文件可用 · 启动时将传入此校正文件" if exists
            else "文件不存在 · 启动前无法通过校验")
        self._set_label_state(
            self.correction_status, "good" if exists else "bad")
        self.correction_path.setText(str(path) if path else "未指定校正文件")
        self.correction.setToolTip(str(path) if path else "未指定校正文件")
        self.config_file_hint.setText(
            "校正文件已找到" if exists else "校正文件未找到")
        self._set_label_state(
            self.config_file_hint, "good" if exists else "warning")
        firetime_text = self.firetimes.text().strip()
        firetime_exists = bool(firetime_text and Path(firetime_text).expanduser().is_file())
        if (self._model == "QT128" or firetime_text) and not firetime_exists:
            self.config_file_hint.setText("发射时间校正文件未找到")
            self._set_label_state(self.config_file_hint, "warning")

    @property
    def selected_model(self):
        return self._model

    def _select_model(self, model):
        if model == self._model:
            return
        if (self.controller.active or self._active or self._playback_active or
                self._recording_active or self.rosbag.active):
            self.model_selector.blockSignals(True)
            self.model_selector.setCurrentText(self._model)
            self.model_selector.blockSignals(False)
            return
        self._device_settings[self._model] = (
            self.device_ip.text(), self.host_ip.text(), self.port.value(),
            self.source_port.value(), self.correction.text(), self.firetimes.text())
        self._model = model
        device, host, port, source, correction, firetimes = self._device_settings[model]
        self.device_ip.setText(device)
        self.host_ip.setText(host)
        self.port.setValue(port)
        self.source_port.setValue(source)
        self.correction.setText(correction)
        self.firetimes.setText(firetimes)
        self.record_name.setText(model.lower() + "_" + datetime.now().strftime("%Y%m%d_%H%M%S"))
        self._last_frame = {}
        self.view.set_points([])
        self.view.reset_view()
        for key in self.metric_values:
            self._set_metric(key, "—", muted=True)
        self.stats.setText("等待点云数据")
        self._refresh_correction_status()
        self._set_link_state("offline", "激光雷达未启动", "未启动")

    def choose_firetime(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "选择此雷达的发射时间校正文件", self.firetimes.text(),
            "校正文件 (*.csv *.dat);;全部文件 (*)")
        if path:
            self.firetimes.setText(path)

    def choose_correction(self):
        path, _ = QFileDialog.getOpenFileName(
            self,
            "选择此雷达的角度校正文件",
            self.correction.text(),
            "校正文件 (*.dat *.csv);;全部文件 (*)",
        )
        if path:
            self.correction.setText(path)

    def choose_record_root(self):
        path = QFileDialog.getExistingDirectory(
            self, "选择 rosbag 录制根目录", self.record_root.text())
        if path:
            self.record_root.setText(path)

    def choose_bag(self):
        path = QFileDialog.getExistingDirectory(
            self, "选择 rosbag2 回放目录",
            self.bag_path.text() or self.record_root.text())
        if not path:
            return
        self.bag_path.setText(path)
        self._refresh_bag_info(Path(path))

    def _record_output_path(self):
        root = Path(self.record_root.text().strip()).expanduser()
        name = self.record_name.text().strip()
        if not name:
            name = self._model.lower() + "_" + datetime.now().strftime("%Y%m%d_%H%M%S")
            self.record_name.setText(name)
        return root / name

    def _refresh_bag_info(self, bag_path):
        metadata = bag_path / "metadata.yaml"
        if not metadata.is_file():
            self.bag_info.setText("所选目录缺少 metadata.yaml，不能作为 rosbag2 回放源。")
            return
        topics = self._metadata_topics(metadata)
        topic_text = "、".join(topics[:6]) if topics else "未解析到 topic"
        suffix = "…" if len(topics) > 6 else ""
        self.bag_info.setText(
            f"已选择 {bag_path.name}；topics: {topic_text}{suffix}")

    @staticmethod
    def _metadata_topics(metadata):
        try:
            import yaml
        except ImportError:
            yaml = None
        try:
            text = metadata.read_text(encoding="utf-8", errors="replace")
        except OSError:
            return []
        if yaml is not None:
            try:
                data = yaml.safe_load(text) or {}
                topics = data.get("rosbag2_bagfile_information", {}).get(
                    "topics_with_message_count", [])
                result = []
                for item in topics:
                    metadata_item = item.get("topic_metadata", {})
                    name = metadata_item.get("name")
                    if name:
                        result.append(str(name))
                if result:
                    return result
            except (AttributeError, TypeError, yaml.YAMLError):
                pass
        result = []
        for line in text.splitlines():
            stripped = line.strip()
            if stripped.startswith("name: "):
                name = stripped.split(":", 1)[1].strip().strip("'\"")
                if name.startswith("/"):
                    result.append(name)
        return result

    def start_recording(self):
        self.rosbag.start_record(self._record_output_path(), _POINT_TOPIC)

    def start_playback(self):
        if self.controller.active:
            self._on_rosbag_status("请先停止实时采集，再启动 rosbag 回放")
            return
        bag_path = self.bag_path.text().strip()
        if not bag_path:
            self._on_rosbag_status("请先选择 rosbag2 回放目录")
            return
        self._refresh_bag_info(Path(bag_path).expanduser())
        self._start_playback_stream()
        if not self.rosbag.start_playback(
                bag_path, self.play_rate.value(), self.play_loop.isChecked()):
            self._stop_playback_stream()

    def stop_playback(self):
        self.rosbag.stop_playback()
        self._stop_playback_stream()

    def _start_playback_stream(self):
        self._stop_playback_stream()
        self.playback_stream_buffer = ""
        process = QProcess(self)
        self.playback_stream_process = process
        process.readyReadStandardOutput.connect(
            self._read_playback_stream_output)
        process.readyReadStandardError.connect(
            self._read_playback_stream_error)
        process.finished.connect(self._playback_stream_finished)
        project_root = Path(__file__).resolve().parents[3]
        setup = Path("/opt/ros/humble/setup.bash")
        command = (
            f"export PYTHONPATH={shlex.quote(str(project_root))}:"
            "${PYTHONPATH:-}; "
            f"source {shlex.quote(str(setup))} && "
            f"exec {shlex.quote(sys.executable)} "
            "-m calibration_system.radar.pointcloud_stream "
            f"--topic {shlex.quote(_POINT_TOPIC)} "
            + ("--max-points 2147483647 --max-output-bytes 67108864"
               if self.point_mode_button.isChecked()
               else "--max-points 12000 --max-output-bytes 1048576")
        )
        process.start("/bin/bash", ["-lc", command])
        self.view.set_source_label("PLAYBACK", _FRAME_ID)
        self.view.set_points([])
        self.view.set_stream_state("stale")
        self.stats.setText("等待 rosbag 点云")

    def _stop_playback_stream(self):
        process = self.playback_stream_process
        if process is None:
            return
        self.playback_stream_process = None
        if process.state() != QProcess.NotRunning:
            process.terminate()
            if not process.waitForFinished(1200):
                process.kill()
                process.waitForFinished(400)
        process.deleteLater()

    def _read_playback_stream_output(self):
        process = self.playback_stream_process
        if process is None:
            return
        import json
        chunk = bytes(process.readAllStandardOutput()).decode(
            "utf-8", errors="replace")
        self.playback_stream_buffer += chunk
        lines = self.playback_stream_buffer.split("\n")
        self.playback_stream_buffer = lines.pop()
        for line in lines:
            try:
                frame = json.loads(line)
            except json.JSONDecodeError:
                if line.strip():
                    self.log.appendPlainText(line[:2000])
                continue
            if not isinstance(frame, dict) or not isinstance(frame.get("points"), list):
                continue
            frame_id = frame.get("frame_id") or _FRAME_ID
            points = frame.get("points") or []
            self.view.set_source_label("PLAYBACK", frame_id)
            self.view.set_points(points)
            self.view.set_stream_state("online")
            self._set_metric("rate", "bag", muted=False)
            self._set_metric("valid", self._format_count(len(points)))
            self._set_metric("raw", "—", muted=True)
            self._set_metric("preview", self._format_count(len(points)))
            self.stats.setText(f"PLAYBACK · {len(points):,} 显示点")
            self._set_link_state("online", "rosbag 回放中", "回放")

    def _read_playback_stream_error(self):
        process = self.playback_stream_process
        if process is None:
            return
        output = bytes(process.readAllStandardError()).decode(
            "utf-8", errors="replace").strip()
        if output:
            self.log.appendPlainText(output)

    def _playback_stream_finished(self, code, _status):
        process = self.playback_stream_process
        if process is not None:
            self._read_playback_stream_output()
            self.playback_stream_process = None
            process.deleteLater()
        if code != 0 and self._playback_active:
            self.log.appendPlainText(f"回放点云桥已退出（代码 {code}）")

    def _set_point_mode(self, enabled):
        self.point_mode_button.setText("全部有效点" if enabled else "预览点")
        self.controller.set_display_all(enabled)
        if self.playback_stream_process is not None:
            self._start_playback_stream()
        elif self._active:
            self.view.set_points([])
            self.view.set_stream_state("waiting")
            self._set_metric("preview", "—", muted=True)
            self.stats.setText("等待点云数据")

    def start(self):
        if self._playback_active:
            self._on_rosbag_status("请先停止 rosbag 回放，再启动实时采集")
            return
        self.view.set_source_label("LIVE", _FRAME_ID)
        self.controller.start(
            self.device_ip.text().strip(),
            self.host_ip.text().strip(),
            self.port.value(),
            self.source_port.value(),
            self.correction.text().strip(),
            model=self._model,
            firetimes=self.firetimes.text().strip(),
        )

    def set_active(self, active):
        self._active = bool(active)
        self.start_button.setEnabled(not active)
        self.stop_button.setEnabled(active)
        self.play_start.setEnabled(not active and not self._playback_active)
        self.play_stop.setEnabled(self._playback_active)
        for widget in (
                self.device_ip,
                self.host_ip,
                self.port,
                self.source_port,
                self.correction,
                self.choose,
                self.firetimes,
                self.choose_firetimes):
            widget.setEnabled(not active)
        self._refresh_model_enabled()
        if active and self.state.property("state") == "offline":
            self._set_link_state("waiting", "正在等待点云…", "等待数据")
        elif not active and self.state.property("state") == "online":
            self._set_link_state("offline", "激光雷达未启动", "未启动")

    def set_recording(self, active):
        active = bool(active)
        self._recording_active = active
        self.record_start.setEnabled(not active and not self._playback_active)
        self.record_stop.setEnabled(active)
        for widget in (self.record_root, self.record_name, self.record_choose):
            widget.setEnabled(not active)
        self._refresh_model_enabled()

    def _refresh_model_enabled(self):
        self.model_selector.setEnabled(not (
            self._active or self.controller.active or self._playback_active or self._recording_active))

    def set_playback(self, active):
        self._playback_active = bool(active)
        self._refresh_model_enabled()
        self.start_button.setEnabled(not active and not self._active)
        self.play_start.setEnabled(not active and not self._active)
        self.play_stop.setEnabled(active)
        self.record_start.setEnabled(not active)
        for widget in (self.bag_path, self.bag_choose, self.play_rate, self.play_loop):
            widget.setEnabled(not active)
        if active:
            self.view.set_source_label("PLAYBACK", _FRAME_ID)
            self._set_link_state("waiting", "等待 rosbag 点云…", "回放等待")
        elif not self._active:
            self.view.set_source_label("LIVE", _FRAME_ID)

    def _on_rosbag_status(self, text):
        self.rosbag_status.setText(str(text))
        self.log.appendPlainText(str(text))

    def _playback_finished(self, _code, _status):
        self._stop_playback_stream()
        if not self._active:
            self.view.set_source_label("LIVE", _FRAME_ID)
            self.view.set_stream_state("offline")
            self._set_link_state("offline", "激光雷达未启动", "未启动")
            self.stats.setText("等待点云数据")

    def _on_controller_status(self, text):
        text = str(text)
        state, _summary = lidar_status_presentation(text)
        data_state = {"stale": "stale / 无实时数据", "online": "实时",
                      "offline": "未启动", "waiting": "等待数据", "error": "不可用"}[state]
        self._set_link_state(state, text, data_state)
        if text != self._last_logged_controller_status:
            self._last_logged_controller_status = text
            # Controller diagnostics are already emitted through ``log``;
            # forwarding status transitions here makes the shared filter's
            # LIDAR source complete in both the main workbench and standalone
            # page, while the dedup guard avoids a line for every frame.
            level = {
                "error": LogLevel.ERROR,
                "stale": LogLevel.WARNING,
            }.get(state, LogLevel.INFO)
            self._append_lidar_log(text, level)

    def show_frame(self, frame):
        if self._playback_active:
            return
        expected_mode = "all" if self.point_mode_button.isChecked() else "preview"
        if not frame.get("stale") and frame.get("display_mode", expected_mode) != expected_mode:
            return
        self.view.set_source_label("LIVE", _FRAME_ID)
        points = frame.get("points", [])
        stale = bool(frame.get("stale"))
        self._last_frame = dict(frame)
        self.view.set_points(points)
        self.view.set_stream_state("stale" if stale else "online")
        if stale:
            self._set_metric("rate", "—", muted=True)
            self._set_metric("valid", "—", muted=True)
            self._set_metric("raw", "—", muted=True)
            self._set_metric("preview", "—", muted=True)
            self.stats.setText("数据流已中断")
            self._set_link_state("stale", "点云已中断", "stale / 无实时数据")
            return

        rate = frame.get("rate")
        try:
            rate_text = f"{float(rate):.1f} Hz"
        except (TypeError, ValueError):
            rate_text = "—"
        self._set_metric("rate", rate_text, muted=rate is None)
        self._set_metric("valid", self._format_count(frame.get("valid")))
        self._set_metric("raw", self._format_count(frame.get("raw")))
        self._set_metric("preview", self._format_count(len(points)))
        self.stats.setText(
            f"{rate_text} · {len(points):,} 点")
        self._set_link_state("online", "激光雷达采集中", "实时")

    def shutdown(self):
        self.controller.shutdown()
        self.rosbag.shutdown()
        self._stop_playback_stream()
