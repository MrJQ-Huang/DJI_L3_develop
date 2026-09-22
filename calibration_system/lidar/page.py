"""AT128 LiDAR page: dense live preview and truthful telemetry."""
import shlex
import sys
from datetime import datetime
from pathlib import Path

from PyQt5.QtCore import QProcess, Qt
from PyQt5.QtWidgets import (
    QCheckBox,
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPlainTextEdit,
    QPushButton,
    QSizePolicy,
    QSpinBox,
    QSplitter,
    QVBoxLayout,
    QWidget,
)

from .controller import DRIVER_ROOT, LidarController
from .rosbag_controller import RosbagController
from .view import PointCloudView
from calibration_system.ui.components import (
    Panel,
    SectionHeader,
    SharedLogProxy,
)
from calibration_system.ui.shared_logging import LogSource


_FRAME_ID = "hesai_lidar"
_POINT_TOPIC = "/hesai/points"


class LidarPage(QWidget):
    """A compact operator surface around the existing LiDAR controller."""

    _LOCAL_STYLE = """
    QWidget#lidarPage {
        background: #EAF5F8;
    }
    QWidget#lidarPage QLabel#mutedText {
        color: #557687;
        font-size: 11px;
    }
    QWidget#lidarPage QLabel#panelTitle {
        color: #163B50;
        font-size: 14px;
        font-weight: 800;
    }
    QFrame#lidarConfigPanel, QFrame#lidarTelemetryPanel,
    QFrame#lidarViewPanel, QFrame#lidarSummaryPanel,
    QFrame#lidarRosbagPanel {
        background: #F5FBFE;
        border: 1px solid #B8D8E5;
        border-radius: 7px;
    }
    QFrame#lidarConfigPanel {
        background: #EAF7FC;
    }
    QFrame#lidarTelemetryPanel {
        background: #F0F8FB;
    }
    QLabel#lidarEyebrow {
        color: #17759B;
        font-size: 10px;
        font-weight: 800;
        letter-spacing: 1px;
    }
    QLabel#lidarConfigTitle {
        color: #163B50;
        font-size: 16px;
        font-weight: 800;
    }
    QLabel#lidarConfigHint, QLabel#lidarMetaLabel,
    QLabel#lidarTelemetryHint {
        color: #557687;
        font-size: 11px;
    }
    QLabel#lidarRosbagStatus {
        color: #1B4A60;
        font-size: 12px;
        font-weight: 700;
    }
    QLabel#lidarFieldLabel {
        color: #456B7D;
        font-size: 11px;
        font-weight: 700;
    }
    QLabel#lidarState {
        color: #185D78;
        font-size: 15px;
        font-weight: 800;
    }
    QLabel#lidarState[state="online"] {
        color: #18835E;
    }
    QLabel#lidarState[state="stale"] {
        color: #AD6D10;
    }
    QLabel#lidarState[state="offline"] {
        color: #A3424E;
    }
    QLabel#lidarStatusDot {
        background: #9CAEB7;
        border-radius: 5px;
    }
    QLabel#lidarStatusDot[state="online"] {
        background: #20B982;
    }
    QLabel#lidarStatusDot[state="stale"] {
        background: #E4A32B;
    }
    QLabel#lidarStatusDot[state="offline"] {
        background: #D15A66;
    }
    QLabel#lidarMetricLabel {
        color: #668695;
        font-size: 10px;
        font-weight: 800;
        letter-spacing: 0.5px;
    }
    QLabel#lidarMetricValue {
        color: #163B50;
        font-size: 18px;
        font-weight: 800;
    }
    QLabel#lidarMetricValue[muted="true"] {
        color: #7C929D;
        font-size: 15px;
    }
    QFrame#lidarMetricCell {
        background: #FFFFFF;
        border: 1px solid #C8E1EB;
        border-radius: 5px;
    }
    QFrame#lidarInfoRow {
        background: transparent;
        border-bottom: 1px solid #D8E9EF;
    }
    QLabel#lidarInfoKey {
        color: #668695;
        font-size: 11px;
    }
    QLabel#lidarInfoValue {
        color: #1B4A60;
        font-size: 12px;
        font-weight: 700;
    }
    QLabel#lidarInfoValue[state="good"] {
        color: #16835E;
    }
    QLabel#lidarInfoValue[state="warning"] {
        color: #AD6D10;
    }
    QLabel#lidarInfoValue[state="bad"] {
        color: #A3424E;
    }
    QLineEdit, QSpinBox, QDoubleSpinBox {
        min-height: 25px;
        padding: 2px 7px;
        color: #1B4A60;
        background: #FFFFFF;
        border: 1px solid #AFCFDB;
        border-radius: 4px;
    }
    QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus {
        border-color: #2F9ED0;
    }
    QPushButton#lidarChooseButton, QPushButton#lidarSecondaryButton {
        min-height: 25px;
        padding: 4px 9px;
        color: #1B5D78;
        background: #FFFFFF;
        border: 1px solid #AFCFDB;
        border-radius: 4px;
    }
    QPushButton#lidarChooseButton:hover, QPushButton#lidarSecondaryButton:hover {
        background: #E7F5FB;
        border-color: #2F9ED0;
    }
    QPushButton#lidarPrimaryButton {
        min-height: 27px;
        padding: 4px 13px;
        color: #FFFFFF;
        background: #177EAA;
        border: 1px solid #126B91;
        border-radius: 4px;
        font-weight: 800;
    }
    QPushButton#lidarPrimaryButton:hover {
        background: #1D94C4;
    }
    QPushButton#lidarPrimaryButton:disabled,
    QPushButton#lidarSecondaryButton:disabled,
    QPushButton#lidarChooseButton:disabled {
        color: #94AAB4;
        background: #E8F0F3;
        border-color: #C8D9E0;
    }
    """

    def __init__(self, parent=None, log_bus=None):
        super().__init__(parent)
        self.setObjectName("lidarPage")
        self.setStyleSheet(self._LOCAL_STYLE)
        self.controller = LidarController(self)
        self.rosbag = RosbagController(
            self, setup_script="/opt/ros/humble/setup.bash")
        self.playback_stream_process = None
        self.playback_stream_buffer = ""
        self.playback_topic = _POINT_TOPIC
        self._active = False
        self._playback_active = False
        self._last_frame = {}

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
        eyebrow = QLabel("LIDAR LINK / AT128P")
        eyebrow.setObjectName("lidarEyebrow")
        heading.addWidget(eyebrow)
        title = QLabel("设备与网络")
        title.setObjectName("lidarConfigTitle")
        heading.addWidget(title)
        hint = QLabel("保留现有 UDP 监听与角度校正配置，采集状态在右侧实时更新")
        hint.setObjectName("lidarConfigHint")
        heading.addWidget(hint)
        header.addLayout(heading, 1)
        self.state_dot = QLabel()
        self.state_dot.setObjectName("lidarStatusDot")
        self.state_dot.setFixedSize(10, 10)
        header.addWidget(self.state_dot, 0, Qt.AlignVCenter)
        self.state = QLabel("激光雷达未启动")
        self.state.setObjectName("lidarState")
        self.state.setProperty("state", "offline")
        header.addWidget(self.state, 0, Qt.AlignVCenter)
        settings_layout.addLayout(header)

        self.device_ip = QLineEdit("192.168.1.202")
        self.host_ip = QLineEdit("192.168.1.88")
        self.port = QSpinBox()
        self.port.setRange(1, 65535)
        self.port.setValue(2369)
        self.source_port = QSpinBox()
        self.source_port.setRange(0, 65535)
        self.source_port.setValue(10000)
        self.source_port.setSpecialValueText("不限定")
        self.correction = QLineEdit(
            str(DRIVER_ROOT / "SDK/correction/angle_correction/"
                "AT128P_192.168.1.202_Angle_Correction.dat"))
        self.correction.setCursorPosition(0)
        self.correction.setToolTip(self.correction.text())
        self.choose = QPushButton("选择文件")
        self.choose.setObjectName("lidarChooseButton")
        self.choose.clicked.connect(self.choose_correction)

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
        self.start_button = QPushButton("启动激光雷达")
        self.start_button.setObjectName("lidarPrimaryButton")
        self.stop_button = QPushButton("停止采集")
        self.stop_button.setObjectName("lidarSecondaryButton")
        self.stop_button.setEnabled(False)
        self.reset_button = QPushButton("重置视角")
        self.reset_button.setObjectName("lidarSecondaryButton")
        actions.addWidget(self.start_button)
        actions.addWidget(self.stop_button)
        actions.addWidget(self.reset_button)
        actions.addStretch(1)
        self.config_file_hint = QLabel()
        self.config_file_hint.setObjectName("lidarConfigHint")
        actions.addWidget(self.config_file_hint)
        settings_layout.addLayout(actions)
        layout.addWidget(settings_panel)

        workspace = QSplitter(Qt.Horizontal, self)
        workspace.setObjectName("lidarWorkspace")
        workspace.setChildrenCollapsible(False)
        workspace.setHandleWidth(7)
        workspace.setMinimumHeight(360)
        self.workspace = workspace

        view_panel = Panel(self, "lidarViewPanel")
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
        view_header.addWidget(self.stats)
        view_layout.addLayout(view_header)
        self.view = PointCloudView()
        self.view.setObjectName("pointCloudView")
        self.view.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        view_layout.addWidget(self.view, 1)
        footer = QLabel(
            "预览最多 12,000 点 / 5 Hz；点云颜色按强度显示。"
            "完整有效点云仍发布到 /hesai/points。")
        footer.setObjectName("lidarTelemetryHint")
        footer.setWordWrap(True)
        view_layout.addWidget(footer)
        workspace.addWidget(view_panel)

        telemetry_panel = Panel(self, "lidarTelemetryPanel")
        self.telemetry_panel = telemetry_panel
        telemetry_panel.setMinimumWidth(245)
        telemetry_panel.setMinimumHeight(360)
        telemetry_panel.setMaximumWidth(360)
        telemetry_panel.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Expanding)
        telemetry_layout = QVBoxLayout(telemetry_panel)
        telemetry_layout.setContentsMargins(11, 10, 11, 10)
        telemetry_layout.setSpacing(8)
        telemetry_layout.addWidget(
            SectionHeader("实时遥测", "只显示采集桥接层已经提供或页面已真实配置的字段"))

        metrics = QGridLayout()
        metrics.setContentsMargins(0, 0, 0, 0)
        metrics.setHorizontalSpacing(7)
        metrics.setVerticalSpacing(7)
        self.metric_values = {}
        for index, (key, label_text, initial) in enumerate((
                ("rate", "帧率", "—"),
                ("valid", "有效点", "—"),
                ("raw", "原始点", "—"),
                ("preview", "预览点", "—"))):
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
        workspace.addWidget(telemetry_panel)
        workspace.setStretchFactor(0, 1)
        workspace.setStretchFactor(1, 0)
        workspace.setSizes([760, 290])
        layout.addWidget(workspace, 1)

        rosbag_panel = Panel(self, "lidarRosbagPanel")
        rosbag_layout = QVBoxLayout(rosbag_panel)
        rosbag_layout.setContentsMargins(11, 9, 11, 9)
        rosbag_layout.setSpacing(7)
        rosbag_header = QHBoxLayout()
        rosbag_header.setContentsMargins(0, 0, 0, 0)
        rosbag_header.addWidget(SectionHeader("rosbag 录制与回放", "真实 /hesai/points 数据流"))
        rosbag_header.addStretch(1)
        self.rosbag_status = QLabel("rosbag 就绪")
        self.rosbag_status.setObjectName("lidarRosbagStatus")
        rosbag_header.addWidget(self.rosbag_status)
        rosbag_layout.addLayout(rosbag_header)

        rosbag_grid = QGridLayout()
        rosbag_grid.setContentsMargins(0, 0, 0, 0)
        rosbag_grid.setHorizontalSpacing(7)
        rosbag_grid.setVerticalSpacing(5)
        self.rosbag_grid = rosbag_grid
        default_bag_root = (
            Path(__file__).resolve().parents[2] / "data" / "lidar" / "rosbags")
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
        self.record_root_label = QLabel("录制目录")
        self.record_name_label = QLabel("bag 名称")
        self.bag_path_label = QLabel("回放目录")
        self.play_rate_label = QLabel("速率")
        for label in (
                self.record_root_label, self.record_name_label,
                self.bag_path_label, self.play_rate_label):
            label.setObjectName("lidarFieldLabel")
        rosbag_layout.addLayout(rosbag_grid)
        self.bag_info = QLabel("未选择 rosbag；录制前会确认 /hesai/points 已存在，回放点云显示在上方大画布。")
        self.bag_info.setObjectName("lidarTelemetryHint")
        self.bag_info.setWordWrap(True)
        self.bag_info.setTextInteractionFlags(Qt.TextSelectableByMouse)
        rosbag_layout.addWidget(self.bag_info)
        layout.insertWidget(1, rosbag_panel)

        summary_panel = Panel(self, "lidarSummaryPanel")
        summary_layout = QHBoxLayout(summary_panel)
        summary_layout.setContentsMargins(11, 7, 11, 7)
        summary_layout.setSpacing(8)
        self.summary = QLabel(
            "源端口默认过滤 10000；停止操作只结束本机采集进程，不改变雷达供电或配置。")
        self.summary.setObjectName("lidarTelemetryHint")
        self.summary.setWordWrap(True)
        summary_layout.addWidget(self.summary, 1)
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

    def _apply_network_layout(self):
        """Use two network-field columns when the LiDAR page is narrow."""
        if not hasattr(self, "network_fields"):
            return
        available = self.width()
        if available <= 0:
            return
        narrow = available < 900
        fields = self.network_fields
        while fields.count():
            fields.takeAt(0)
        for column in range(8):
            fields.setColumnStretch(column, 0)

        if narrow:
            for index, (label, control) in enumerate(self.network_field_pairs):
                row = index // 2
                column = (index % 2) * 2
                fields.addWidget(label, row, column)
                fields.addWidget(control, row, column + 1)
                fields.setColumnStretch(column + 1, 1)
            correction_label, correction, choose = self.correction_field_items
            fields.addWidget(correction_label, 2, 0)
            fields.addWidget(correction, 2, 1, 1, 2)
            fields.addWidget(choose, 2, 3)
            fields.setColumnStretch(3, 1)
            return

        for column, (label, control) in enumerate(self.network_field_pairs):
            fields.addWidget(label, 0, column * 2)
            fields.addWidget(control, 0, column * 2 + 1)
            fields.setColumnStretch(column * 2 + 1, 1)
        correction_label, correction, choose = self.correction_field_items
        fields.addWidget(correction_label, 1, 0)
        fields.addWidget(correction, 1, 1, 1, 6)
        fields.addWidget(choose, 1, 7)
        fields.setColumnStretch(7, 1)

    def _apply_responsive_layout(self):
        """Stack the point-cloud and telemetry surfaces when width is tight."""
        if not hasattr(self, "workspace"):
            return
        narrow = self.width() < 900
        if narrow:
            self.workspace.setOrientation(Qt.Vertical)
            self.telemetry_panel.setMinimumWidth(0)
            self.telemetry_panel.setMaximumWidth(16777215)
            self.telemetry_panel.setSizePolicy(
                QSizePolicy.Expanding, QSizePolicy.Preferred)
            self.workspace.setSizes([520, 300])
        else:
            self.workspace.setOrientation(Qt.Horizontal)
            self.telemetry_panel.setMinimumWidth(245)
            self.telemetry_panel.setMaximumWidth(360)
            self.telemetry_panel.setSizePolicy(
                QSizePolicy.Preferred, QSizePolicy.Expanding)
            self.workspace.setSizes([760, 290])

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._apply_responsive_layout()
        self._apply_network_layout()
        self._apply_rosbag_layout()

    def _apply_rosbag_layout(self):
        if not hasattr(self, "rosbag_grid"):
            return
        grid = self.rosbag_grid
        while grid.count():
            grid.takeAt(0)
        for column in range(10):
            grid.setColumnStretch(column, 0)
        narrow = self.width() < 900
        if narrow:
            grid.addWidget(self.record_root_label, 0, 0)
            grid.addWidget(self.record_root, 0, 1, 1, 2)
            grid.addWidget(self.record_choose, 0, 3)
            grid.addWidget(self.record_name_label, 1, 0)
            grid.addWidget(self.record_name, 1, 1)
            grid.addWidget(self.record_start, 1, 2)
            grid.addWidget(self.record_stop, 1, 3)
            grid.addWidget(self.bag_path_label, 2, 0)
            grid.addWidget(self.bag_path, 2, 1, 1, 2)
            grid.addWidget(self.bag_choose, 2, 3)
            grid.addWidget(self.play_rate_label, 3, 0)
            grid.addWidget(self.play_rate, 3, 1)
            grid.addWidget(self.play_loop, 3, 2)
            grid.addWidget(self.play_start, 3, 3)
            grid.addWidget(self.play_stop, 4, 3)
            grid.setColumnStretch(1, 1)
            grid.setColumnStretch(2, 1)
            return
        grid.addWidget(self.record_root_label, 0, 0)
        grid.addWidget(self.record_root, 0, 1, 1, 2)
        grid.addWidget(self.record_choose, 0, 3)
        grid.addWidget(self.record_name_label, 0, 4)
        grid.addWidget(self.record_name, 0, 5)
        grid.addWidget(self.record_start, 0, 6)
        grid.addWidget(self.record_stop, 0, 7)
        grid.addWidget(self.bag_path_label, 1, 0)
        grid.addWidget(self.bag_path, 1, 1, 1, 3)
        grid.addWidget(self.bag_choose, 1, 4)
        grid.addWidget(self.play_rate_label, 1, 5)
        grid.addWidget(self.play_rate, 1, 6)
        grid.addWidget(self.play_loop, 1, 7)
        grid.addWidget(self.play_start, 1, 8)
        grid.addWidget(self.play_stop, 1, 9)
        for column in (1, 2, 3, 5):
            grid.setColumnStretch(column, 1)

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
        self._set_label_state(self.state_dot, state)
        self._set_label_state(self.state, state)
        self.state.setText(text)
        self.info_values["stale"].setText(data_state)
        self._set_label_state(
            self.info_values["stale"],
            "good" if state == "online" else
            "warning" if state == "stale" else "bad")
        self.view.set_stream_state(state)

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
            name = "at128_" + datetime.now().strftime("%Y%m%d_%H%M%S")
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
        project_root = Path(__file__).resolve().parents[2]
        setup = Path("/opt/ros/humble/setup.bash")
        command = (
            f"export PYTHONPATH={shlex.quote(str(project_root))}:"
            "${PYTHONPATH:-}; "
            f"source {shlex.quote(str(setup))} && "
            f"exec {shlex.quote(sys.executable)} "
            "-m calibration_system.radar.pointcloud_stream "
            f"--topic {shlex.quote(_POINT_TOPIC)} "
            "--max-points 12000 --max-output-bytes 1048576"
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
            self.stats.setText(f"PLAYBACK · {len(points):,} 预览点")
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
                self.choose):
            widget.setEnabled(not active)
        if active and self.state.property("state") == "offline":
            self._set_link_state("stale", "正在等待点云…", "等待数据")
        elif not active and self.state.property("state") == "online":
            self._set_link_state("offline", "激光雷达未启动", "未启动")

    def set_recording(self, active):
        active = bool(active)
        self.record_start.setEnabled(not active and not self._playback_active)
        self.record_stop.setEnabled(active)
        for widget in (self.record_root, self.record_name, self.record_choose):
            widget.setEnabled(not active)

    def set_playback(self, active):
        self._playback_active = bool(active)
        self.start_button.setEnabled(not active and not self._active)
        self.play_start.setEnabled(not active and not self._active)
        self.play_stop.setEnabled(active)
        self.record_start.setEnabled(not active)
        for widget in (self.bag_path, self.bag_choose, self.play_rate, self.play_loop):
            widget.setEnabled(not active)
        if active:
            self.view.set_source_label("PLAYBACK", _FRAME_ID)
            self._set_link_state("stale", "等待 rosbag 点云…", "回放等待")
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
        self.state.setText(text)
        if "已中断" in text:
            self._set_link_state("stale", text, "stale / 无实时数据")
        elif "采集中" in text:
            self._set_link_state("online", text, "实时")
        elif "退出" in text or "停止" in text or "未启动" in text:
            self._set_link_state("offline", text, "未启动")
        else:
            self._set_link_state(
                "stale" if self._active else "offline",
                text,
                "等待数据" if self._active else "未启动")

    def show_frame(self, frame):
        if self._playback_active:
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
            f"{rate_text} · {self._format_count(frame.get('valid'))} 有效点")
        self._set_link_state("online", "激光雷达采集中", "实时")

    def shutdown(self):
        self.controller.shutdown()
        self.rosbag.shutdown()
        self._stop_playback_stream()
