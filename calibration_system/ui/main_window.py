#!/usr/bin/env python3
"""Sensor workbench with independent camera debugging and joint calibration."""

import argparse
from collections import deque
import csv
from datetime import datetime
import json
import os
from pathlib import Path
import shlex
import signal
import sys
import time

import cv2
import numpy as np
from PyQt5.QtCore import QProcess, QProcessEnvironment, QSize, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QImage, QKeySequence, QPixmap
from PyQt5.QtWidgets import (QApplication, QCheckBox, QComboBox, QDoubleSpinBox,
                             QFileDialog, QHBoxLayout, QInputDialog,
                             QGridLayout, QHeaderView, QLabel, QLineEdit,
                             QMainWindow, QMessageBox,
                             QPlainTextEdit, QPushButton, QSizePolicy, QSlider,
                             QScrollArea, QShortcut, QSpinBox, QStackedWidget, QStyle,
                             QTabWidget, QSplitter,
                             QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget)

from calibration_system.integrated_calibration.camera.hikrobot_capture import (
    DEFAULT_MVS, check, enumerate_cameras, load_sdk, select_camera)
from calibration_system.integrated_calibration.camera.runtime import (
    CameraWorker, PreviewCameraWorker, DUAL_PREVIEW_FPS)
from calibration_system.integrated_calibration.core.theme import COLORS, apply_theme
from calibration_system.integrated_calibration.page import IntegratedCalibrationPage
from calibration_system.ui.lidar_page import PerceptionLidarPage
from calibration_system.ui.detection_overlay import DetectionLabel
from calibration_system.ui.detection_debug import DetectionDebugPanel
from calibration_system.ui.camera_debug_controls import build_debug_controls
from calibration_system.ui.camera_discovery import CameraDiscoveryTask
from calibration_system.radar.calibration import (
    POINT_FIELDS as RADAR_POINT_FIELDS, rigid_transform,
    rotation_to_quaternion, rotation_to_rpy)
from calibration_system.radar.view import RadarPointCloudView, RadarRangePanel
from calibration_system.radar.filter_controls import CornerFilterControls
from calibration_system.radar.filter_store import filter_settings_path
from calibration_system.air_ground.page import AirGroundPage
from calibration_system.ui.components import (
    Panel, SectionHeader, SharedLogPanel, SharedLogProxy, StatusChip, ViewportLayout,
    configure_readout)
from calibration_system.ui.overview_page import OverviewPage, UNBOUND_CAMERA_SLOTS
from calibration_system.integrated_calibration.camera.bindings import (
    BOUND_CAMERA_COUNT, CAMERA_POSITIONS, position_number, resolve_positions)
from calibration_system.ui.icons import lab_brand_icon, navigation_icon, sidebar_toggle_icon
from calibration_system.ui.shared_logging import LogLevel, LogSource, SharedLogBus


WINDOW_TITLE = "空地感知联合调试系统"
PAGE_OVERVIEW = 0
PAGE_CAMERA = 1
PAGE_RADAR = 2
PAGE_LIDAR = 3
PAGE_CAM_LIDAR = 4
PAGE_AIR_GROUND = 5
NAVIGATION_ORDER = (PAGE_OVERVIEW, PAGE_CAMERA, PAGE_LIDAR, PAGE_RADAR, PAGE_CAM_LIDAR, PAGE_AIR_GROUND)
PAGE_LABELS = ("总览", "相机调试", "毫米波雷达", "激光雷达", "联合标定", "空地协同")
MAX_CAMERA_STREAMS = BOUND_CAMERA_COUNT
MAX_UNBOUND_STREAMS = UNBOUND_CAMERA_SLOTS


def radar_process_environment(workspace):
    """Numeric container users need a writable ROS log directory."""
    environment = QProcessEnvironment.systemEnvironment()
    log_dir = environment.value("ROS_LOG_DIR") or str(
        Path(workspace).expanduser().resolve() / "log" / f"ros-{os.getuid()}")
    Path(log_dir).mkdir(parents=True, exist_ok=True)
    environment.insert("ROS_LOG_DIR", log_dir)
    return environment


def _page_scroll_container(page):
    """Keep dense sensor pages usable when the workstation window is short."""
    scroll = QScrollArea()
    scroll.setObjectName("pageScroll")
    scroll.viewport().setObjectName("pageViewport")
    scroll.setWidgetResizable(True)
    scroll.setAlignment(Qt.AlignTop | Qt.AlignLeft)
    scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAsNeeded)
    scroll.setVerticalScrollBarPolicy(Qt.ScrollBarAsNeeded)
    scroll.setWidget(page)
    return scroll


def unique_camera_serials(cameras):
    return sorted({entry["serial"] for entry in cameras},
                  key=lambda serial: (position_number(serial, CAMERA_POSITIONS), serial))


def camera_position(serial):
    position = CAMERA_POSITIONS.get(serial)
    if position is None:
        raise RuntimeError(f"相机 {serial} 尚未绑定物理位置")
    return position


def capture_root(folder):
    """A selected camera folder and its parent share the same capture root."""
    if folder.name.startswith(tuple(f"cam{position}_parm_{kind}_" for position in range(1, BOUND_CAMERA_COUNT + 1)
                                    for kind in ("inside", "outside"))):
        return folder.parent
    return folder


def capture_directory(folder, serial, kind):
    if kind not in ("inside", "outside"):
        raise ValueError(f"未知标定类型：{kind}")
    return capture_root(folder) / f"{camera_position(serial)}_parm_{kind}_{serial}"


def new_frame_stats():
    return {name: {"frames": 0, "incomplete": 0, "lost_packets": 0, "read_errors": 0}
            for name in ("camera1", "camera2")}


def next_frame_path(folder):
    """Find the next unused image/JSON pair without overwriting existing data."""
    numbers = []
    for path in folder.glob("frame_*.png"):
        suffix = path.stem.removeprefix("frame_")
        if suffix.isdigit():
            numbers.append(int(suffix))
    index = max(numbers, default=0) + 1
    while True:
        image = folder / f"frame_{index:04d}.png"
        if not image.exists() and not image.with_suffix(".json").exists():
            return image
        index += 1


def validate_capture_folder(folder, model, serial):
    """Keep images from different physical cameras in separate directories."""
    for path in folder.glob("frame_*.json"):
        data = json.loads(path.read_text(encoding="utf-8"))
        if data.get("camera_model") != model or data.get("camera_serial") != serial:
            raise RuntimeError(f"{path.name} 属于其他相机；请为 {serial} 选择单独文件夹")


def calibration_images(folder, selected=None):
    """Check the image/JSON pairing produced by this GUI before fitting."""
    images = sorted(path for path in folder.iterdir() if path.suffix.lower() in
                    {".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff"})
    identities = set()
    dimensions = set()
    intrinsic_images = []
    for image in images:
        metadata_path = image.with_suffix(".json")
        if not metadata_path.is_file():
            raise RuntimeError(f"{image.name} 缺少同名 JSON")
        metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
        if metadata.get("pair_id") is not None:
            continue
        intrinsic_images.append(image)
        model, serial = metadata.get("camera_model"), metadata.get("camera_serial")
        if not model or not serial:
            raise RuntimeError(f"{metadata_path.name} 缺少相机型号或序列号")
        identities.add((model, serial))
        frame = metadata.get("frame", {})
        if frame.get("width") and frame.get("height"):
            dimensions.add((int(frame["width"]), int(frame["height"])))
    if len(identities) > 1:
        raise RuntimeError("文件夹混有不同相机的图像；请按相机分开保存")
    if selected and identities and identities != {(selected["model"], selected["serial"])}:
        raise RuntimeError("图片不属于当前连接的相机；请选择对应相机或断开后离线标定")
    if len(dimensions) > 1:
        raise RuntimeError("文件夹混有不同分辨率的图像；请分开标定")
    return intrinsic_images


def read_intrinsics(path, model=None, serial=None, size=None):
    data = json.loads(path.read_text(encoding="utf-8"))
    K = np.asarray(data["K"], dtype=np.float64)
    D = np.asarray(data["D"], dtype=np.float64).reshape(-1)
    if K.shape != (3, 3) or D.size < 4 or not np.isfinite(K).all() or not np.isfinite(D).all():
        raise RuntimeError("内参文件中的 K 或 D 无效")
    if data.get("D_order") != ["k1", "k2", "p1", "p2", "k3"] or D.size != 5:
        raise RuntimeError("内参畸变模型不支持；需要本工程的五系数针孔模型")
    if data.get("board_inner_corners") != [9, 6]:
        raise RuntimeError("内参对应的棋盘规格不是 9×6 内角点")
    if model is not None and data.get("camera_model") != model:
        raise RuntimeError(f"内参型号 {data.get('camera_model')} 与当前相机 {model} 不符")
    if serial is not None and data.get("camera_serial") != serial:
        raise RuntimeError(f"内参序列号 {data.get('camera_serial')} 与当前相机 {serial} 不符")
    expected_size = (int(data["image_width"]), int(data["image_height"]))
    if size is not None and expected_size != size:
        raise RuntimeError(f"内参分辨率 {expected_size} 与当前图像 {size} 不符")
    square_mm = float(data["square_mm"])
    if square_mm <= 0:
        raise RuntimeError("内参文件中的方格尺寸无效")
    return data, K, D, square_mm


def geometry_matches(data, settings):
    original = data.get("camera_settings") or {}
    return all(int(original[key]) == int(settings[key]) for key in
               ("OffsetX", "OffsetY", "BinningHorizontal", "BinningVertical",
                "DecimationHorizontal", "DecimationVertical")
               if key in original and key in settings)


def find_intrinsics_files(selected, settings=None, output_dir=None):
    """Find this camera's saved intrinsics in project and desktop result folders."""
    serial = selected["serial"]
    roots = [Path(__file__).resolve().parents[2] / "data" / "camera" / "results" / serial,
             Path.home() / "桌面/相机内参标定" / serial]
    if serial in CAMERA_POSITIONS:
        roots.append(capture_directory(Path.home() / "桌面", serial, "inside"))
        # Physical slot labels may change; saved calibration identity does not.
        roots.extend((Path.home() / "桌面").glob(f"cam*_parm_inside_{serial}"))
    paths = set()
    for root in roots:
        if root.is_dir():
            paths.update(path.resolve() for path in root.rglob("intrinsics.json"))
    if output_dir is not None:
        paths.update(path.resolve() for path in output_dir.glob("calibration_*/intrinsics.json"))
        if serial in CAMERA_POSITIONS:
            inside_dir = capture_directory(output_dir, serial, "inside")
            paths.update(path.resolve() for path in inside_dir.glob("calibration_*/intrinsics.json"))
            for legacy_dir in capture_root(output_dir).glob(f"cam*_parm_inside_{serial}"):
                paths.update(path.resolve() for path in legacy_dir.rglob("intrinsics.json"))
    candidates = []
    size = (int(settings["Width"]), int(settings["Height"])) if settings else None
    for path in paths:
        try:
            data, _, _, _ = read_intrinsics(path, selected["model"], serial, size)
            if settings and not geometry_matches(data, settings):
                continue
            candidates.append((path, data))
        except (RuntimeError, OSError, ValueError, KeyError, json.JSONDecodeError):
            continue
    return sorted(candidates, key=lambda item: (
        0 if "calibration_recommended" in str(item[0]) else 1, -item[0].stat().st_mtime))


class RadarPage(QWidget):
    """Full-page radar controls and status."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("radarPage")
        layout = ViewportLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(12)

        controls_panel = Panel(self)
        controls_layout = QVBoxLayout(controls_panel)
        controls_layout.setContentsMargins(14, 12, 14, 12)
        controls_layout.setSpacing(8)
        controls = QHBoxLayout()
        self.connect_button = QPushButton("连接雷达显示")
        self.connect_button.setObjectName("primaryButton")
        controls.addWidget(self.connect_button)
        self.filter_controls = CornerFilterControls()
        self.expected_range = self.filter_controls.inputs["expected_range_m"]
        self.range_tolerance = self.filter_controls.inputs["expected_range_tolerance_m"]
        self.reacquire_button = QPushButton("重新捕获角反")
        self.reacquire_button.setToolTip("应用当前角反参数，清空旧样本并在下一帧重新选择候选")
        self.reacquire_button.setEnabled(False)
        controls.addWidget(self.reacquire_button)
        self.session_label = QLabel("点位文件：未设置")
        self.session_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        controls.addWidget(self.session_label, 1)
        self.choose_session_button = QPushButton("选择/新建点位文件")
        controls.addWidget(self.choose_session_button)
        controls_layout.addLayout(controls)
        stream_row = QHBoxLayout()
        stream_row.setSpacing(8)
        stream_row.addWidget(QLabel("真实点云 topic"))
        self.pointcloud_topic = QLineEdit("/detection_points")
        self.pointcloud_topic.setToolTip(
            "Nebula ARS548 decoder 发布的 sensor_msgs/msg/PointCloud2 topic；"
            "默认使用 /detection_points")
        stream_row.addWidget(self.pointcloud_topic, 1)
        self.pointcloud_frame = QLabel("等待消息坐标系")
        self.pointcloud_frame.setObjectName("mutedText")
        self.pointcloud_frame.setWordWrap(True)
        self.pointcloud_frame.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        stream_row.addWidget(self.pointcloud_frame)
        layout.addWidget(controls_panel)

        live_row = QSplitter(Qt.Horizontal)
        live_row.setChildrenCollapsible(False)
        live_row.setHandleWidth(5)

        visual_panel = Panel(self, "visualPanel")
        visual_layout = QVBoxLayout(visual_panel)
        visual_layout.setContentsMargins(14, 12, 14, 14)
        visual_layout.setSpacing(8)
        visual_layout.addWidget(
            SectionHeader("毫米波实时点云", "仅显示 Nebula 发布的真实 ARS548 PointCloud2"))
        self.pointcloud_view = RadarPointCloudView()
        self.pointcloud_view.setMinimumSize(230, 220)
        # Keep the existing page-level view contract for radar callbacks.
        self.view = self.pointcloud_view
        visual_layout.addWidget(self.pointcloud_view, 1)
        live_row.addWidget(visual_panel)

        right_column = QTabWidget(self)
        # The inspector already scrolls its forms internally. Leave enough
        # room for the canvas at 800 px even when navigation stays expanded.
        right_column.setMinimumWidth(280)
        self.inspector = right_column
        self.range_panel = RadarRangePanel()
        right_column.addTab(_page_scroll_container(self.range_panel), "角反监测")

        acquisition = Panel(right_column)
        form = QVBoxLayout(acquisition)
        form.setContentsMargins(14, 12, 14, 14)
        form.setSpacing(8)
        form.addWidget(SectionHeader("点位信息与参考坐标"))

        row = QHBoxLayout()
        row.addWidget(QLabel("点位编号"))
        self.point_id = QLineEdit("P01")
        row.addWidget(self.point_id)
        row.addWidget(QLabel("用途"))
        self.role = QComboBox()
        self.role.addItems(("标定", "验证"))
        row.addWidget(self.role)
        form.addLayout(row)

        row = QHBoxLayout()
        row.addWidget(QLabel("建议位置"))
        self.plan = QComboBox()
        self.plan.addItems(("自定义", "正前方 5 m", "正前方 10 m", "正前方 15 m",
                            "正前方接近 20 m", "10 m 左侧", "10 m 右侧",
                            "不同高度", "留出验证位置"))
        row.addWidget(self.plan, 1)
        form.addLayout(row)

        row = QHBoxLayout()
        self.reference_frame = QComboBox()
        self.reference_frame.setEditable(True)
        self.reference_frame.addItems(("calibration_frame", "base_link",
                                       "camera1_optical_frame", "camera2_optical_frame",
                                       "lidar_frame"))
        self.reference_frame.setCurrentText("calibration_frame")
        self.reference_frame.setToolTip(
            "角反参考 XYZ 所属的坐标系；必须与人工测量或联合标定实际使用的坐标系一致")
        row.addWidget(QLabel("参考系"))
        row.addWidget(self.reference_frame, 1)
        form.addLayout(row)

        self.reference_spins = []
        row = QGridLayout()
        for index, axis in enumerate("XYZ"):
            row.addWidget(QLabel(f"{axis} (m)"), index, 0)
            spin = QDoubleSpinBox()
            spin.setRange(-1000.0, 1000.0)
            spin.setDecimals(4)
            spin.setSingleStep(0.05)
            row.addWidget(spin, index, 1)
            self.reference_spins.append(spin)
        form.addLayout(row)

        row = QHBoxLayout()
        row.addWidget(QLabel("平均帧数"))
        self.sample_count = QSpinBox()
        self.sample_count.setRange(10, 200)
        self.sample_count.setValue(30)
        row.addWidget(self.sample_count)
        self.record_button = QPushButton("采集稳定均值")
        self.record_button.setEnabled(False)
        row.addWidget(self.record_button, 1)
        form.addLayout(row)

        self.values = QLabel("尚未连接 /radar/calibration/corner_reflector")
        configure_readout(self.values)
        self.values.setWordWrap(True)
        form.addWidget(self.values)
        self.point_count = QLabel("已记录 0 个点位")
        self.point_count.setObjectName("mutedText")
        form.addWidget(self.point_count)
        acquisition.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Maximum)
        right_column.addTab(_page_scroll_container(acquisition), "采集点位")
        right_column.addTab(_page_scroll_container(self.filter_controls), "角反参数")
        data_source = QWidget()
        source_layout = QVBoxLayout(data_source)
        source_layout.addWidget(QLabel("显示比例"))
        self.point_ratio = QComboBox()
        for percent in RadarPointCloudView.DISPLAY_RATIOS:
            self.point_ratio.addItem("100%（全部）" if percent == 100 else f"{percent}%", percent)
        self.point_ratio.setToolTip("按当前帧有效点数等间隔抽样；不改变雷达输出、角反筛选或采点。")
        self.point_ratio.currentIndexChanged.connect(self._update_point_ratio)
        source_layout.addWidget(self.point_ratio)
        self._pointcloud_meta = None
        # Vertical arrangement keeps topic and frame names readable in the inspector.
        while stream_row.count():
            item = stream_row.takeAt(0)
            if item.widget() is not None:
                source_layout.addWidget(item.widget())
        source_layout.addStretch(1)
        right_column.addTab(_page_scroll_container(data_source), "点云设置")
        live_row.addWidget(right_column)
        live_row.setStretchFactor(0, 3)
        live_row.setStretchFactor(1, 2)
        live_row.setSizes([720, 370])
        self.workspace = QTabWidget()
        self.workspace.addTab(live_row, "实时监测与采点")
        layout.addWidget(self.workspace, 1)

        table_panel = Panel(self)
        table_layout = QVBoxLayout(table_panel)
        table_layout.setContentsMargins(14, 12, 14, 12)
        table_layout.setSpacing(8)
        table_controls = QHBoxLayout()
        table_controls.addWidget(SectionHeader("点位数据集"))
        table_controls.addStretch(1)
        self.delete_button = QPushButton("删除选中")
        self.delete_button.setObjectName("dangerButton")
        table_controls.addWidget(self.delete_button)
        self.update_reference_button = QPushButton("应用采点参考值…")
        self.update_reference_button.setToolTip(
            "使用“实时监测与采点 → 采集点位”中的参考系和 XYZ，确认后更新选中点；不重新采集雷达数据")
        table_controls.addWidget(self.update_reference_button)
        self.solve_button = QPushButton("计算并导出外参")
        self.solve_button.setObjectName("primaryButton")
        table_controls.addWidget(self.solve_button)
        table_layout.addLayout(table_controls)
        self.reference_summary = QLabel()
        self.reference_summary.setObjectName("mutedText")
        self.reference_summary.setWordWrap(True)
        table_layout.addWidget(self.reference_summary)
        self.reference_frame.currentTextChanged.connect(self._update_reference_summary)
        for spin in self.reference_spins:
            spin.valueChanged.connect(self._update_reference_summary)
        self._update_reference_summary()

        columns = ("编号", "用途", "建议位置", "参考X", "参考Y", "参考Z",
                   "雷达X", "雷达Y", "雷达Z", "距离", "方位", "俯仰",
                   "RCS", "PPV", "σ距离", "残差")
        self.table = QTableWidget(0, len(columns))
        self.table.setHorizontalHeaderLabels(columns)
        self.table.setSelectionBehavior(QTableWidget.SelectRows)
        self.table.setSelectionMode(QTableWidget.SingleSelection)
        self.table.setEditTriggers(QTableWidget.DoubleClicked | QTableWidget.EditKeyPressed)
        self.table.setToolTip("双击参考X、参考Y或参考Z可直接修改；雷达实测字段保持只读")
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Interactive)
        self.table.horizontalHeader().setMinimumSectionSize(58)
        self.table.setHorizontalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        self.table.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.table.setMinimumHeight(120)
        self.table.setAlternatingRowColors(True)
        self.table.verticalHeader().setVisible(False)
        table_layout.addWidget(self.table, 1)

        self.result = QPlainTextEdit()
        self.result.setReadOnly(True)
        self.result.setMinimumHeight(100)
        self.result.setMaximumHeight(170)
        self.result.setPlaceholderText("至少采集 3 个非共线标定点后可求解；建议使用 8-12 个标定点和 3-4 个留出验证点。")
        self.result.setObjectName("logView")
        table_layout.addWidget(self.result)
        self.workspace.addTab(table_panel, "点位数据与外参")

    def _update_range_targets(self, values):
        self.range_panel.set_targets(values["expected_range_m"], values["expected_range_tolerance_m"])

    def set_pointcloud_payload(self, data):
        points = data.get("points") or []
        frame_id = data.get("frame_id") or "continental"
        self._pointcloud_meta = (frame_id, data.get("total_count", len(points)),
                                 bool(data.get("truncated")))
        self.pointcloud_view.set_source_label("RADAR", frame_id)
        self.pointcloud_view.set_points(points)
        self.pointcloud_view.set_stream_state("online")
        self._update_point_count()

    def _update_point_ratio(self, _index):
        self.pointcloud_view.set_point_ratio(self.point_ratio.currentData())
        self._update_point_count()

    def _update_point_count(self):
        if self._pointcloud_meta is None:
            return
        frame_id, total, truncated = self._pointcloud_meta
        count = len(self.pointcloud_view.points)
        ratio = self.pointcloud_view.point_ratio
        label = ("源帧截断" if truncated else
                 "全部有效检测点" if ratio == 100 else "比例抽样")
        self.pointcloud_frame.setText(f"{frame_id} · {count:,}/{total:,} 点 · {ratio}% · {label}")

    def _update_reference_summary(self, *_args):
        xyz = ", ".join(f"{spin.value():.4f}" for spin in self.reference_spins)
        self.reference_summary.setText(
            f"待应用采点参考值：{self.reference_frame.currentText()} · XYZ = ({xyz}) m；"
            "也可双击表格中的参考 XYZ 直接编辑。")


class JointCalibrationWindow(QMainWindow):
    def __init__(self, args):
        super().__init__()
        self.args = args
        # None follows the window breakpoint until the user explicitly chooses
        # a sidebar state. Manual choices survive page changes and resizes.
        self._sidebar_collapsed_override = None
        self._sidebar_collapsed = False
        self._sidebar_icons = {state: sidebar_toggle_icon(state) for state in (False, True)}
        self.log_bus = SharedLogBus(self)
        self.log = SharedLogProxy(self.log_bus, LogSource.SYSTEM)
        # Device transitions use their own log sources; the footer presents
        # the latest status independently of the log source.
        self._last_sensor_log_statuses = {}
        self.sdk = None
        self._camera_discovery = None
        self._camera_discovery_attempted = False
        self._start_all_after_discovery = False
        self.camera = None
        self.secondary_camera = None
        self.preview_workers = {}
        self._stopping_preview_workers = {}
        self._pending_secondary_serial = None
        self._pending_primary_serial = None
        self._closing = False
        self._shutdown_complete = False
        self._close_retry_timer = QTimer(self)
        self._close_retry_timer.setSingleShot(True)
        self._close_retry_timer.timeout.connect(self.close)
        self._current_snapshot = self._secondary_snapshot = None
        self._all_sensors_requested = False
        self._sensor_start_queue = deque()
        self._sensor_start_timer = QTimer(self)
        self._sensor_start_timer.setInterval(150)
        self._sensor_start_timer.timeout.connect(self._start_next_sensor_camera)
        self.cameras = []
        self.camera_enumeration_error = ""
        self.selected = None
        self.secondary_selected = None
        self.current_frame = None
        self.current_frame_info = None
        self.current_frame_host_ns = None
        self.secondary_frame = None
        self.secondary_frame_info = None
        self.secondary_frame_host_ns = None
        self.frame_stats = new_frame_stats()
        self.output_dir = None
        self.intrinsics_path = None
        self.intrinsics = None
        self.camera_intrinsics_paths = {}
        self.calibration_process = None
        self.calibration_output = None
        self.stereo_dialog = None
        self.radar_probe_process = None
        self.radar_driver_process = None
        self.radar_process = None
        self.radar_pointcloud_process = None
        self.radar_stopping = False
        self.radar_reacquire_process = None
        self.radar_buffer = ""
        self.radar_pointcloud_buffer = ""
        self.radar_pointcloud_received = False
        self.radar_detection = None
        self.radar_samples = deque(maxlen=300)
        self.radar_records = []
        self.updating_radar_table = False
        self.setting_gain_slider = False
        self.gain_min = 0.0
        self.gain_max = 1.0
        self.last_gain_requested = None
        self.setting_secondary_gain = False
        self.secondary_gain_min, self.secondary_gain_max = 0., 1.
        self.timer = QTimer(self)
        self.timer.setInterval(50)
        self.timer.timeout.connect(self.update_frame)

        self.setWindowTitle(WINDOW_TITLE)
        self.setWindowIcon(lab_brand_icon())
        self.setWindowFlag(Qt.WindowMaximizeButtonHint, True)
        screen = QApplication.primaryScreen()
        available = screen.availableGeometry() if screen else None
        self.resize(min(1600, available.width()) if available else 1366,
                    min(1000, available.height()) if available else 768)
        QShortcut(QKeySequence(Qt.Key_F11), self, activated=self.toggle_fullscreen)
        QShortcut(QKeySequence(Qt.Key_Escape), self, activated=self.leave_fullscreen)
        root = QWidget(self)
        root.setObjectName("cameraPage")
        layout = QVBoxLayout(root)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(8)

        build_debug_controls(self, root, layout)

        preview_panel = Panel(root, "visualPanel")
        preview_panel.setMinimumHeight(160)
        preview_panel.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        preview_layout = QVBoxLayout(preview_panel)
        preview_layout.setContentsMargins(12, 10, 12, 12)
        preview_layout.setSpacing(6)
        preview_layout.addWidget(SectionHeader("相机实时预览"))
        preview_panel.setToolTip("两路独立调试画面；预览保持原始图像比例")

        self.preview_grid = QGridLayout()
        self.preview_grid.setContentsMargins(0, 0, 0, 0)
        self.preview_grid.setHorizontalSpacing(10)
        self.preview_grid.setVerticalSpacing(8)
        self.preview_grid.setColumnStretch(0, 1)
        self.preview_grid.setColumnStretch(1, 1)
        self.preview_grid.setRowStretch(0, 1)

        primary_video = QVBoxLayout()
        primary_video.setContentsMargins(0, 0, 0, 0)
        primary_video.setSpacing(4)
        self.primary_video_title = QLabel("")
        self.primary_video_title.setObjectName("previewTitle")
        self.primary_video_title.setAlignment(Qt.AlignCenter)
        self.primary_video_title.setText("左路 · 未连接")
        primary_video.addWidget(self.primary_video_title)
        self.video_label = DetectionLabel("等待相机画面")
        self.video_label.setObjectName("cameraViewport")
        self.video_label.setAlignment(Qt.AlignCenter)
        # Ignore pixmap size hints: incoming frames must not grow the layout.
        self.video_label.setMinimumWidth(0)
        self.video_label.setMinimumHeight(120)
        self.video_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        primary_video.addWidget(self.video_label, 1)
        self.preview_grid.addLayout(primary_video, 0, 0)

        secondary_video = QVBoxLayout()
        secondary_video.setContentsMargins(0, 0, 0, 0)
        secondary_video.setSpacing(4)
        self.secondary_video_title = QLabel("右路 · 未连接")
        self.secondary_video_title.setObjectName("previewTitle")
        self.secondary_video_title.setAlignment(Qt.AlignCenter)
        secondary_video.addWidget(self.secondary_video_title)
        self.secondary_video_label = DetectionLabel("等待第二台相机画面")
        self.secondary_video_label.setObjectName("cameraViewport")
        self.secondary_video_label.setAlignment(Qt.AlignCenter)
        self.secondary_video_label.setMinimumWidth(0)
        self.secondary_video_label.setMinimumHeight(120)
        self.secondary_video_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        secondary_video.addWidget(self.secondary_video_label, 1)
        self.secondary_video_panel = QWidget()
        self.secondary_video_panel.setLayout(secondary_video)
        self.secondary_video_panel.setMinimumSize(0, 0)
        self.secondary_video_panel.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.preview_grid.addWidget(self.secondary_video_panel, 0, 1)
        preview_layout.addLayout(self.preview_grid, 1)
        layout.addWidget(preview_panel, 1)

        status_strip = Panel(root, "statusStrip")
        status_layout = QHBoxLayout(status_strip)
        status_layout.setContentsMargins(12, 8, 12, 8)
        status_layout.setSpacing(12)
        self.stream_quality_label = QLabel("取帧质量：尚未取帧")
        self.stream_quality_label.setObjectName("mutedText")
        self.stream_quality_label.setSizePolicy(
            QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.stream_quality_label.setMinimumWidth(0)
        status_layout.addWidget(self.stream_quality_label, 2)
        self.status_label = QLabel("就绪", status_strip)
        configure_readout(self.status_label)
        self.status_label.setSizePolicy(
            QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.status_label.setMinimumWidth(0)
        self.status_label.setWordWrap(True)
        # The same status is already visible in the persistent footer and log.
        self.status_label.hide()
        self.detection_debug = DetectionDebugPanel(self)
        self.camera_tasks.addTab(self.detection_debug, "目标识别")
        layout.addWidget(self.camera_tasks, 0)
        layout.addWidget(status_strip)
        QTimer.singleShot(0, self._apply_camera_controls_layout)

        shell = QWidget(self)
        shell.setObjectName("appShell")
        shell_layout = QVBoxLayout(shell)
        shell_layout.setContentsMargins(0, 0, 0, 0)
        shell_layout.setSpacing(0)

        top_bar = QWidget(shell)
        top_bar.setObjectName("topBar")
        self.top_bar = top_bar
        top_layout = QHBoxLayout(top_bar)
        self.top_layout = top_layout
        top_layout.setContentsMargins(16, 7, 16, 7)
        top_layout.setSpacing(14)
        self.top_brand_mark = QLabel(top_bar)
        self.top_brand_mark.setObjectName("labBrandMark")
        self.top_brand_mark.setPixmap(lab_brand_icon().pixmap(QSize(40, 40)))
        self.top_brand_mark.setFixedSize(42, 42)
        self.top_brand_mark.setAlignment(Qt.AlignCenter)
        self.top_brand_mark.setToolTip("西电杭州研究院 · 汽车电子所 · 311 实验室")
        self.top_brand_mark.setAccessibleName("311 实验室品牌标识")
        top_layout.addWidget(self.top_brand_mark)
        top_title = QLabel("空地感知")
        top_title.setObjectName("topBarTitle")
        top_layout.addWidget(top_title)
        top_subtitle = QLabel("311 LAB  /  MULTI-SENSOR CALIBRATION")
        top_subtitle.setObjectName("topBarSubtitle")
        # Let resize reach the compact breakpoint before a wide subtitle
        # (especially with fallback fonts) can impose a window minimum.
        top_subtitle.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        top_subtitle.setMinimumWidth(0)
        self.top_subtitle = top_subtitle
        top_layout.addWidget(top_subtitle, 1)
        self.camera_chip = StatusChip("Camera", "待连接", top_bar, "camera")
        self.lidar_chip = StatusChip("LiDAR", "未启动", top_bar, "lidar")
        self.radar_chip = StatusChip("Radar", "未启动", top_bar, "radar")
        top_layout.addWidget(self.camera_chip)
        top_layout.addWidget(self.lidar_chip)
        top_layout.addWidget(self.radar_chip)
        self.uav_chip = StatusChip("UAV", "未连接", top_bar, "uav")
        top_layout.addWidget(self.uav_chip)
        shell_layout.addWidget(top_bar)

        body = QWidget(shell)
        body.setObjectName("workspaceBody")
        body_layout = QHBoxLayout(body)
        body_layout.setContentsMargins(0, 0, 0, 0)
        body_layout.setSpacing(0)

        sidebar = QWidget(body)
        sidebar.setObjectName("sidebar")
        self.sidebar = sidebar
        sidebar.setFixedWidth(188)
        navigation = QVBoxLayout(sidebar)
        navigation.setContentsMargins(10, 18, 10, 14)
        navigation.setSpacing(7)
        self.sidebar_toggle_button = QPushButton("收起导航", sidebar)
        self.sidebar_toggle_button.setObjectName("sidebarToggle")
        self.sidebar_toggle_button.setMinimumHeight(32)
        self.sidebar_toggle_button.setCheckable(True)
        self.sidebar_toggle_button.setCursor(Qt.PointingHandCursor)
        self.sidebar_toggle_button.setIconSize(QSize(20, 20))
        self.sidebar_toggle_button.clicked.connect(self.toggle_sidebar)
        navigation.addWidget(self.sidebar_toggle_button)
        brand = QLabel("PERCEPTION LAB")
        brand.setObjectName("brandTitle")
        navigation.addWidget(brand)
        self.sidebar_brand = brand
        brand_subtitle = QLabel("联合标定与调试系统")
        brand_subtitle.setObjectName("brandSubtitle")
        navigation.addWidget(brand_subtitle)
        self.sidebar_subtitle = brand_subtitle
        navigation.addSpacing(12)
        self.page_buttons = [None] * len(PAGE_LABELS)
        for index in NAVIGATION_ORDER:
            name = PAGE_LABELS[index]
            button = QPushButton(name)
            button.setObjectName("navButton")
            button.setCheckable(True)
            button.setMinimumHeight(44)
            button.setToolTip(name)
            button.setIcon(navigation_icon(index))
            button.setIconSize(QSize(20, 20))
            button.clicked.connect(lambda _checked, page=index: self.show_page(page))
            navigation.addWidget(button)
            button.setProperty("pageIndex", index)
            self.page_buttons[index] = button
        navigation.addStretch(1)
        system_label = QLabel("SYSTEM  /  v1.0")
        system_label.setObjectName("mutedText")
        navigation.addWidget(system_label)
        self.sidebar_footer = system_label
        body_layout.addWidget(sidebar)

        content = QWidget(body)
        content_layout = QVBoxLayout(content)
        self.content_layout = content_layout
        content_layout.setContentsMargins(16, 12, 16, 12)
        content_layout.setSpacing(10)
        header = QHBoxLayout()
        heading = QVBoxLayout()
        heading.setSpacing(3)
        self.page_kicker = QLabel("WORKSPACE / SENSOR CONTROL")
        self.page_kicker.setObjectName("pageKicker")
        self.page_kicker.hide()
        self.page_title = QLabel()
        self.page_title.setObjectName("pageTitle")
        self.page_subtitle = QLabel()
        self.page_subtitle.setObjectName("pageSubtitle")
        self.page_subtitle.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.page_subtitle.setMinimumWidth(0)
        heading.addWidget(self.page_title)
        heading.addWidget(self.page_subtitle)
        header.addLayout(heading, 1)
        self.system_status = QLabel("系统就绪")
        self.system_status.setObjectName("statusBadge")
        self.system_status.setSizePolicy(QSizePolicy.Maximum, QSizePolicy.Fixed)
        header.addWidget(self.system_status, 0, Qt.AlignTop)
        content_layout.addLayout(header)
        self.pages = QStackedWidget()
        self.pages.setObjectName("pageStack")
        self.pages.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.pages.setMinimumSize(0, 0)
        self.overview_page = OverviewPage(
            self, camera_positions={serial: int(position[3:])
                                    for serial, position in CAMERA_POSITIONS.items()})
        self.pages.addWidget(_page_scroll_container(self.overview_page))
        self.pages.addWidget(_page_scroll_container(root))
        self.radar_page = RadarPage(self)
        radar_points_path = args.radar_points.expanduser()
        self.radar_page.session_label.setText(f"点位文件：{radar_points_path.name}")
        self.radar_page.session_label.setToolTip(str(radar_points_path))
        self.radar_page.session_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.pages.addWidget(_page_scroll_container(self.radar_page))
        self.lidar_page = PerceptionLidarPage(self, log_bus=self.log_bus, fixed_model="AT128")
        self.qt_lidar_page = PerceptionLidarPage(self, log_bus=self.log_bus, fixed_model="QT128")
        self.lidar_pages = {"AT128": self.lidar_page, "QT128": self.qt_lidar_page}
        self.lidar_tabs = QTabWidget(self)
        self.lidar_tabs.setObjectName("lidarDeviceTabs")
        for model, page in self.lidar_pages.items():
            self.lidar_tabs.addTab(page, model)
        self.pages.addWidget(_page_scroll_container(self.lidar_tabs))
        self.cam_lidar_page = IntegratedCalibrationPage(
            self, log_bus=self.log_bus,
            initial_session=getattr(args, "integrated_session", None))
        self.pages.addWidget(_page_scroll_container(self.cam_lidar_page))
        if getattr(args, 'integrated_session', None):
            try:
                for page in self.lidar_pages.values():
                    page.configure_fusion(args.integrated_session, self.overview_page._perception_runtime)
            except (ValueError, OSError, RuntimeError) as exc:
                for page in self.lidar_pages.values():
                    page.fusion_state.setText('测距点云配置失败：' + str(exc))
        self._air_ground_start_session = getattr(args, 'integrated_session', None)
        session_path = (self.cam_lidar_page.session.path if self.cam_lidar_page.session
                        else self._air_ground_start_session)
        self.air_ground_page = AirGroundPage(
            self.overview_page._perception_runtime, session_path,
            getattr(args, "air_ground_xsim", None), getattr(args, "air_ground_bev", None),
            self, raw_frame=self._air_ground_raw_frame)
        self.air_ground_page.state_changed.connect(self.uav_chip.set_state)
        self.air_ground_page.layout_requested.connect(self._air_ground_layout)
        self.air_ground_page.vehicle_requested.connect(self._air_ground_lidar)
        self.air_ground_page.perception_requested.connect(self.overview_page.perception_toggle.click)
        self.air_ground_page.vehicle_cloud_toggled.connect(self._air_ground_vehicle_cloud)
        self.air_ground_page.camera_stream_requested.connect(self._air_ground_camera_stream)
        self.air_ground_page.yolo_detection_requested.connect(self._air_ground_yolo_detection)
        self.pages.addWidget(_page_scroll_container(self.air_ground_page))
        content_layout.addWidget(self.pages, 1)
        self.shared_log_panel = SharedLogPanel(self.log_bus, content)
        content_layout.addWidget(self.shared_log_panel, 0)
        body_layout.addWidget(content, 1)
        shell_layout.addWidget(body, 1)

        bottom_bar = QWidget(shell)
        bottom_bar.setObjectName("bottomBar")
        bottom_layout = QHBoxLayout(bottom_bar)
        self.bottom_layout = bottom_layout
        bottom_layout.setContentsMargins(20, 6, 20, 6)
        bottom_layout.setSpacing(12)
        self.footer_status = QLabel("系统就绪")
        self.footer_status.setObjectName("mutedText")
        self.footer_status.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        bottom_layout.addWidget(self.footer_status, 1)
        footer_context = QLabel("ROS 2  /  MVS  /  Hesai SDK  /  FAST-Calib")
        footer_context.setObjectName("mutedText")
        self.footer_context = footer_context
        bottom_layout.addWidget(footer_context, 0, Qt.AlignRight)
        shell_layout.addWidget(bottom_bar)
        self.setCentralWidget(shell)

        self.overview_page.page_requested.connect(self.show_page)
        self.overview_page.camera_connection_requested.connect(self.toggle_overview_camera)
        self.overview_page.camera_refresh_requested.connect(self.refresh_cameras)
        self.overview_page.sensors_toggle_requested.connect(self.toggle_all_sensors)
        for page in self.lidar_pages.values():
            page.controller.status.connect(self.on_lidar_status)
            page.controller.active_changed.connect(lambda _active: self.update_sensor_statuses())
            page.presentation_changed.connect(self.update_sensor_statuses)
        self.lidar_tabs.currentChanged.connect(lambda _index: self.update_sensor_statuses())
        self.cam_lidar_page.status.connect(self.set_status)
        self.cam_lidar_page.devices_enumerated.connect(self.set_camera_devices)
        self.cam_lidar_page.active_changed.connect(
            lambda _active: self.update_sensor_statuses())
        self.cam_lidar_page.presentation_changed.connect(self.update_sensor_statuses)

        self.radar_page.connect_button.clicked.connect(self.toggle_radar)
        self.radar_page.reacquire_button.clicked.connect(self.reacquire_radar_target)
        self.radar_page.filter_controls.apply_requested.connect(self.reacquire_radar_target)
        self.radar_page.filter_controls.read_requested.connect(self.read_radar_parameters)
        self.radar_page.choose_session_button.clicked.connect(self.choose_radar_points_file)
        self.radar_page.record_button.clicked.connect(self.record_radar_point)
        self.radar_page.delete_button.clicked.connect(self.delete_radar_point)
        self.radar_page.update_reference_button.clicked.connect(
            self.update_selected_radar_reference)
        self.radar_page.table.itemChanged.connect(self.radar_table_item_changed)
        self.radar_page.solve_button.clicked.connect(self.solve_radar_extrinsic)
        self.load_radar_points()
        if self.cam_lidar_page.session:
            for camera, ref in self.cam_lidar_page.session.data["intrinsics"].items():
                self.camera_intrinsics_paths[self.cam_lidar_page.session.data["cameras"][camera]] = self.cam_lidar_page.session.resolve(ref)
        self.show_page(PAGE_OVERVIEW)
        replay = getattr(args, "air_ground_replay", None)
        if replay is not None:
            from calibration_system.air_ground.recorder import ReplayUavClient

            self.air_ground_page.runtime.command("connect", ReplayUavClient(replay))
            self.show_page(PAGE_AIR_GROUND)

        for combo in (self.camera_combo, self.secondary_camera_combo):
            combo.currentIndexChanged.connect(self.update_controls)

        if args.output_dir:
            self.set_output_dir(args.output_dir)
        if args.intrinsics:
            self.set_intrinsics(args.intrinsics)
        try:
            self.sdk = load_sdk(args.mvs_root)
            check(self.sdk.MvCamera.MV_CC_Initialize(), "initialize MVS")
            self.set_status("相机 SDK 已就绪；请点击“刷新设备”发现传感器")
        except (RuntimeError, OSError) as exc:
            self.sdk = None
            self.set_status(f"相机 SDK 不可用：{exc}；仍可从现有照片计算内参")
        if args.serial and self.sdk:
            self.refresh_cameras()
            index = self.camera_combo.findData(args.serial)
            if index >= 0:
                self.camera_combo.setCurrentIndex(index)
                self.connect_camera()
        self.update_controls()
        QTimer.singleShot(0, lambda: self.start_radar(auto=True))

    def set_status(self, message):
        message = str(message or "系统就绪")
        state = self._status_state(message)
        self.status_label.setText(message)
        badge_text = {
            "online": "运行中",
            "warning": "需检查",
            "error": "异常",
            "neutral": "就绪",
        }[state]
        self.system_status.setText(badge_text)
        self.system_status.setProperty("state", state)
        self.system_status.style().unpolish(self.system_status)
        self.system_status.style().polish(self.system_status)
        self.system_status.update()
        self.footer_status.setText(message)
        # Device-owned status transitions belong to their sensor source only;
        # generic application messages remain SYSTEM.  The footer still shows
        # every status, while the log panel avoids two identical lines.
        source = self._status_source(message)
        self._append_status_record(
            message, source if source != LogSource.SYSTEM else LogSource.SYSTEM, state)
        self.overview_page.set_activity(message, state)
        self.update_sensor_statuses()

    def _append_status_record(self, message, source, state=None):
        """Append a status once per source while preserving severity."""
        source = LogSource.coerce(source)
        records = self.log_bus.snapshot(source=source)
        if records and records[-1].message == message:
            return
        level = {
            "error": LogLevel.ERROR,
            "warning": LogLevel.WARNING,
        }.get(state or self._status_state(message), LogLevel.INFO)
        self.log_bus.append(message, source, level)

    @staticmethod
    def _status_source(message):
        """Infer the owning sensor for human-readable status transitions.

        Raw process output already carries an explicit source.  This mapping
        covers lifecycle/status text sent through ``set_status`` while leaving
        generic application messages in SYSTEM.  It is deliberately ordered
        so radar point-cloud messages are not mistaken for LiDAR output.
        """
        text = str(message or "").lower()
        radar_markers = (
            "毫米波", "ars548", "角反", "nebula", "/radar/",
            "radar", "continental",
        )
        lidar_markers = (
            "激光雷达", "at128", "lidar", "hesai", "rosbag", "/hesai/",
        )
        camera_markers = (
            "相机", "mvs", "内参", "棋盘", "增益", "图像", "camera",
        )
        if any(marker in text for marker in radar_markers):
            return LogSource.RADAR
        if any(marker in text for marker in lidar_markers):
            return LogSource.LIDAR
        # Generic radar messages belong to ARS548 only after the more
        # specific LiDAR markers have been checked (激光雷达 contains 雷达).
        if "雷达" in text:
            return LogSource.RADAR
        if any(marker in text for marker in camera_markers):
            return LogSource.CAMERA
        return LogSource.SYSTEM

    @staticmethod
    def _status_state(message):
        """Classify operator-facing status text without touching device state."""
        text = str(message or "")
        error_markers = (
            "异常退出", "启动失败", "退出码", "进程崩溃", "无法使用",
            "不支持", "致命", "采集已退出", "设备 IP 无效", "本机 IP 无效",
            "UDP 端口必须", "点云源端口必须", "请指定此雷达对应的角度校正文件",
            "驱动尚未编译",
        )
        warning_markers = (
            "不可用", "未构建", "不存在", "未检测到", "不可达", "失败",
            "超时", "中断", "未启动", "未连接", "请检查", "错误",
        )
        active_markers = (
            "采集中", "正在", "已启动", "已连接", "在线", "正常",
            "检测中", "连接中", "已捕获", "已重新捕获",
        )
        if any(marker in text for marker in error_markers):
            return "error"
        if any(marker in text for marker in warning_markers):
            return "warning"
        if any(marker in text for marker in active_markers):
            return "online"
        return "neutral"

    def toggle_sidebar(self):
        """Give the current and subsequent pages the released navigation space."""
        state, geometry = self.windowState(), self.geometry()
        self._sidebar_collapsed_override = not self._sidebar_collapsed
        self._apply_camera_controls_layout()
        # Navigation changes only the interior layout. Qt/WM must not promote
        # the window or resize it when children recompute their size hints.
        def restore_window():
            if self._closing:
                return
            if self.windowState() != state:
                self.setWindowState(state)
            if not state & (Qt.WindowMaximized | Qt.WindowFullScreen | Qt.WindowMinimized):
                if self.geometry() != geometry:
                    self.setGeometry(geometry)
        QTimer.singleShot(0, restore_window)

    def _apply_camera_controls_layout(self):
        """Adapt chrome without changing device state or frame-driven sizing."""
        if not hasattr(self, "sidebar"):
            return
        # Breakpoints use Qt logical pixels.  Qt already maps physical DPI to
        # logical coordinates, so the same thresholds work at 100–200% scale
        # without hard-coding a monitor's physical resolution.
        logical_width = self.width()
        # Keep navigation labels readable on ordinary 1000px laptops.  Only
        # switch to icon-only navigation when the content area genuinely
        # needs the released width.
        compact = (logical_width < 960 if self._sidebar_collapsed_override is None
                   else self._sidebar_collapsed_override)
        self._sidebar_collapsed = compact
        sidebar_width = 64 if compact else 188
        sidebar_width_changed = self.sidebar.width() != sidebar_width
        self.sidebar.setFixedWidth(sidebar_width)
        action = "展开导航" if compact else "收起导航"
        self.sidebar_toggle_button.setText("" if compact else action)
        self.sidebar_toggle_button.setIcon(self._sidebar_icons[compact])
        self.sidebar_toggle_button.setChecked(compact)
        self.sidebar_toggle_button.setToolTip(action)
        self.sidebar_toggle_button.setAccessibleName(action)
        for label in (self.sidebar_brand, self.sidebar_subtitle, self.sidebar_footer):
            label.setVisible(not compact)
        for button, name in zip(self.page_buttons, PAGE_LABELS):
            button.setText("" if compact else name)
        self.top_subtitle.setText(
            "311 LAB  /  MULTI-SENSOR CALIBRATION" if logical_width >= 1300
            else "311 LAB")
        self.top_subtitle.setVisible(logical_width >= 720)
        self.footer_context.setVisible(logical_width >= 1100)

        # Tighten the chrome before the page itself needs a scrollbar.  This
        # matters on 1280/1366 workstations and on high-DPI laptops where the
        # available *logical* width is smaller than the panel's pixel width.
        narrow_chrome = logical_width < 900
        # The brand bar also needs vertical room on short desktops, even
        # when the navigation remains expanded at 1000 logical pixels.
        compact_height = narrow_chrome or self.height() < 760
        self.top_layout.setContentsMargins(
            8 if narrow_chrome else 16,
            5 if compact_height else 7,
            8 if narrow_chrome else 16,
            5 if compact_height else 7)
        self.top_layout.setSpacing(8 if narrow_chrome else 14)
        for chip in (self.camera_chip, self.lidar_chip, self.radar_chip):
            chip.setMinimumWidth(92 if narrow_chrome else 104)
        self.bottom_layout.setContentsMargins(
            10 if narrow_chrome else 20,
            5 if compact_height else 6,
            10 if narrow_chrome else 20,
            5 if compact_height else 6)
        # The page header repeats the persistent top-bar state.  On the
        # smallest supported desktop widths the page title gets priority.
        self.system_status.setVisible(logical_width >= 720)
        self.content_layout.setContentsMargins(
            8 if narrow_chrome else 16,
            8 if compact_height else 12,
            8 if narrow_chrome else 16,
            8 if compact_height else 12)
        self.content_layout.setSpacing(6 if compact_height else 10)
        if sidebar_width_changed:
            # Sidebar resizing changes the page viewport without a main-window
            # resize event. Re-evaluate camera breakpoints after Qt lays it out.
            QTimer.singleShot(0, self._apply_camera_controls_layout)
        # Reserve the scrollbar gutter so adding a vertical second preview
        # cannot bounce the breakpoint between side-by-side and stacked.
        camera_scroll = self.pages.widget(PAGE_CAMERA)
        # Use the actual viewport and reserve the style's scrollbar gutter.  A
        # second preview must stack before that gutter makes the page bounce
        # between the two modes during a resize.
        available = (camera_scroll.viewport().width() -
                     camera_scroll.verticalScrollBar().sizeHint().width())
        stacked = available < 720
        if getattr(self, "_camera_previews_stacked", None) != stacked:
            self._camera_previews_stacked = stacked
            self.preview_grid.removeWidget(self.secondary_video_panel)
            self.preview_grid.addWidget(self.secondary_video_panel,
                                        1 if stacked else 0, 0 if stacked else 1)
        dual = not self.secondary_video_panel.isHidden()
        self.preview_grid.setRowStretch(1, 1 if stacked and dual else 0)
        self.preview_grid.setColumnStretch(1, 1 if dual and not stacked else 0)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        QTimer.singleShot(0, self._apply_camera_controls_layout)

    def on_lidar_status(self, message):
        self.set_status(message)

    def _log_sensor_status(self, key, value, detail, state, source):
        """Record one debounced device transition under its sensor source."""
        source = LogSource.coerce(source)
        existing = self.log_bus.snapshot(source=source)
        # A detailed lifecycle message has already been mirrored by
        # ``set_status`` (or emitted by a driver process).  Keep that message
        # instead of appending a second, shorter health-summary line.
        if existing and existing[-1].context != "sensor-state":
            return
        signature = (str(value), str(detail), str(state))
        if self._last_sensor_log_statuses.get(key) == signature:
            return
        self._last_sensor_log_statuses[key] = signature
        level = {
            "error": LogLevel.ERROR,
            "warning": LogLevel.WARNING,
            "offline": LogLevel.WARNING,
        }.get(str(state), LogLevel.INFO)
        self.log_bus.append(
            f"{value}：{detail}", source, level, context="sensor-state")

    def update_sensor_statuses(self):
        if not hasattr(self, "overview_page"):
            return

        camera_serials = self.overview_page._connected_serials()
        if camera_serials:
            camera_value, camera_detail, camera_state = (
                "已连接", f"已连接 {len(camera_serials)} 台相机；实时帧状态见十路预览", "online")
        elif self.preview_workers or self._stopping_preview_workers:
            camera_value, camera_detail, camera_state = (
                "连接处理中", "相机正在连接或断开，请稍候", "warning")
        elif self.camera_enumeration_error:
            camera_value, camera_detail, camera_state = (
                "枚举失败", self.camera_enumeration_error, "warning")
        elif self.sdk is not None:
            camera_value, camera_detail, camera_state = (
                "待连接" if self.cameras else "未检测到",
                f"本次枚举发现 {len(unique_camera_serials(self.cameras))} 台相机；可在相机工作台刷新",
                "neutral")
        else:
            camera_value, camera_detail, camera_state = "不可用", "MVS SDK 未加载", "offline"
        self.camera_chip.set_state(camera_value, camera_state)
        self.camera_chip.setToolTip(camera_detail)
        self.overview_page.set_sensor_state(
            "camera", camera_value, camera_detail, camera_state)
        self._log_sensor_status(
            "camera", camera_value, camera_detail, camera_state, LogSource.CAMERA)

        radar_running = any(
            process is not None and process.state() != QProcess.NotRunning
            for process in (self.radar_probe_process, self.radar_driver_process,
                            self.radar_process, self.radar_pointcloud_process)
        )
        if (self.radar_process is not None and
                self.radar_process.state() != QProcess.NotRunning):
            radar_value = "在线" if self.radar_detection else "连接中"
            radar_detail, radar_state = "角反 Marker 数据链路", "online"
        elif (self.radar_pointcloud_process is not None and
              self.radar_pointcloud_process.state() != QProcess.NotRunning):
            radar_value = "在线" if self.radar_pointcloud_received else "连接中"
            radar_detail = "ARS548 PointCloud2 数据链路"
            radar_state = "online" if self.radar_pointcloud_received else "warning"
        elif self.radar_driver_process is not None and self.radar_driver_process.state() != QProcess.NotRunning:
            radar_value, radar_detail, radar_state = "启动中", "Nebula 驱动进程", "warning"
        elif self.radar_probe_process is not None and self.radar_probe_process.state() != QProcess.NotRunning:
            radar_value, radar_detail, radar_state = "检测中", "网络探测 10.13.1.113", "warning"
        elif radar_running:
            radar_value, radar_detail, radar_state = "运行中", "ARS548 进程组", "warning"
        else:
            radar_value, radar_detail, radar_state = "未启动", "等待 ARS548 连接", "neutral"
        self.radar_chip.set_state(radar_value, radar_state)
        self.overview_page.set_sensor_state(
            "radar", radar_value, radar_detail, radar_state)
        self._log_sensor_status(
            "radar", radar_value, radar_detail, radar_state, LogSource.RADAR)

        # Running a worker is not proof of receiving data. Follow the same
        # stream presentation as the page, including first-frame wait, errors,
        # FAST-Calib ownership and playback (which must not masquerade as live).
        lidar = self.lidar_tabs.currentWidget()
        fast = self.cam_lidar_page
        source, view, detail = "LIVE", lidar.view, lidar.state.toolTip()
        if lidar._playback_active:
            source = "PLAYBACK"
        elif fast.lidar_active or fast.lidar_controller.active:
            source, view, detail = "FAST-Calib", fast.lidar_view, fast.lidar_status.toolTip()
        elif not (lidar._active or lidar.controller.active) and fast.lidar_view.stream_state == "error":
            source, view, detail = "FAST-Calib", fast.lidar_view, fast.lidar_status.toolTip()
        stream_state = view.stream_state
        lidar_value, lidar_state = {
            "online": ("在线", "online"), "waiting": ("等待数据", "warning"),
            "stale": ("数据中断", "warning"), "error": ("采集异常", "error"),
            "offline": ("未启动", "neutral"),
        }[stream_state]
        if source == "PLAYBACK":
            lidar_value = "回放中" if stream_state == "online" else "回放等待"
        elif source == "FAST-Calib" and stream_state == "online":
            lidar_value = "标定预览"
        model = (fast.lidar_model or fast.laser_selection()[1]) if source == "FAST-Calib" else lidar.selected_model
        lidar_detail = f"{model} · {source} · {detail or lidar_value}"
        dual = self.lidar_pages
        if (self._all_sensors_requested or any(p.controller.active for p in dual.values())) and source == "LIVE":
            states = {m: p.view.stream_state for m, p in dual.items()}
            online = sum(state == "online" for state in states.values())
            lidar_value = "双雷达在线" if online == len(dual) else f"{online}/{len(dual)} 在线"
            lidar_state = ("online" if online == len(dual) else
                           "warning" if online or any(p.controller.active for p in dual.values()) else "error")
            names = {"online": "在线", "waiting": "等待数据", "stale": "数据中断", "error": "采集异常", "offline": "未启动"}
            lidar_detail = "；".join(f"{m} · {names.get(state, state)} · {dual[m].state.toolTip()}" for m, state in states.items())
        self.lidar_chip.set_state(lidar_value, lidar_state)
        self.lidar_chip.setToolTip(lidar_detail)
        self.overview_page.set_sensor_state(
            "lidar", lidar_value, lidar_detail, lidar_state)

        if hasattr(self, "cam_lidar_page"):
            value, detail, state = self.cam_lidar_page.status_summary()
            self.overview_page.set_sensor_state(
                "cam_lidar", value, detail, state)

    def toggle_fullscreen(self):
        if self.isFullScreen():
            self.showMaximized()
        else:
            self.showFullScreen()

    def leave_fullscreen(self):
        if self.isFullScreen():
            self.showMaximized()

    def show_page(self, index):
        self.pages.setCurrentIndex(index)
        if index == PAGE_CAMERA:
            self._current_snapshot = self._secondary_snapshot = None
            if self.sdk is not None and not self.cameras and not self._camera_discovery_attempted:
                self.request_camera_discovery()
        elif index == PAGE_CAM_LIDAR:
            self.cam_lidar_page.request_lidar_discovery()
        elif index == PAGE_AIR_GROUND:
            self.air_ground_page.set_runtime_dir(self.overview_page._perception_runtime)
            coordinator = self.air_ground_page.runtime
            session = self.cam_lidar_page.session
            coordinator.command("update_session", session.path if session else self._air_ground_start_session)
        QTimer.singleShot(0, self._apply_camera_controls_layout)
        titles = (
            "系统总览", "相机调试与采集", "ARS548 毫米波雷达",
            "激光雷达", "联合标定", "空地协同")
        subtitles = (
            "十路相机同屏预览 · 双击画面进入相机工作台",
            "左右相机预览、目标识别参数与普通图片采集；标定请进入联合标定",
            "角反检测、参考点管理与雷达到联合坐标系外参求解",
            "禾赛 AT128 / QT128 点云采集、预览与设备端进程控制",
            "十相机内参、相机间外参、AT128/QT128联合标定、验证与导出",
            "车端全局点云、车机双视角与融合目标",
        )
        self.page_title.setText(titles[index])
        self.page_subtitle.setText(subtitles[index])
        page_names = ("overview", "camera", "radar", "lidar", "cam_lidar", "air_ground")
        self.page_title.setProperty("page", page_names[index])
        self.page_kicker.setProperty("page", page_names[index])
        for widget in (self.page_title, self.page_kicker):
            widget.style().unpolish(widget)
            widget.style().polish(widget)
            widget.update()
        for page, button in enumerate(self.page_buttons):
            button.setChecked(page == index)

    def _air_ground_raw_frame(self, camera):
        slot = int(camera[3:]) - 1
        serial = self.overview_page._slot_serials[slot]
        packet = self.overview_page._raw_frames.get(serial)
        if packet is not None and time.monotonic() - packet[1] <= .5:
            return packet[0], serial
        return None

    def _air_ground_lidar(self, name):
        from calibration_system.xsim_pointpillars.gui_runtime import driver_port_in_use
        from calibration_system.air_ground.xsim_service import BackgroundShellTask

        page = self.lidar_pages[name]
        runtime_dir = Path(self.overview_page._perception_runtime)
        owner_file = runtime_dir / "clouds" / f".{name}.owner.json"
        helper = getattr(self, "_air_ground_lidar_task", None)
        if helper is None:
            helper = self._air_ground_lidar_task = BackgroundShellTask()
        if page.controller.active:
            page.controller.stop()
        elif owner_file.is_file():
            lidar_sh = Path(__file__).resolve().parents[2] / "scripts/perception/lidar.sh"
            self.set_status(f"正在停止 {name} 后台采集桥接…")
            helper.run_async(
                ["bash", str(lidar_sh), "stop", "--lidar", name, "--runtime-dir", str(runtime_dir)],
                f"stop {name}",
                on_done=lambda ok, msg: QTimer.singleShot(
                    0, lambda: self.set_status(f"{name} 后台采集已停止" if ok else f"{name} 停止异常：{msg}")),
            )
        elif driver_port_in_use() or name in self.air_ground_page.runtime.latest.read().vehicle.available:
            self.set_status("AT128 已由现有进程采集，空地协同读取完整帧交换")
        else:
            session = self.cam_lidar_page.session
            session_path = session.path if session else self._air_ground_start_session
            if not page._fusion and session_path:
                try:
                    page.configure_fusion(session_path, self.overview_page._perception_runtime)
                except (OSError, ValueError, RuntimeError) as failure:
                    self.set_status(str(failure))
                    return
            if page._fusion:
                page.start()
            else:
                self.set_status("请先在联合标定中选择 AT128 授权会话")

    def _air_ground_vehicle_cloud(self, enabled):
        if not enabled:
            self.set_status("已暂停空地协同车端点云流显示")
            return
        from calibration_system.xsim_pointpillars.gui_runtime import driver_port_in_use
        from calibration_system.air_ground.xsim_service import BackgroundShellTask

        snap = self.air_ground_page.runtime.latest.read()
        if "AT128" in snap.vehicle.available or driver_port_in_use() or self.lidar_pages["AT128"].controller.active:
            self.set_status("已恢复空地协同车端点云流")
            return
        session = self.cam_lidar_page.session
        session_path = session.path if session else self._air_ground_start_session
        if not session_path:
            self.set_status("已开启车端点云流；等待 AT128 会话配置")
            return
        lidar_sh = Path(__file__).resolve().parents[2] / "scripts/perception/lidar.sh"
        runtime_dir = Path(self.overview_page._perception_runtime)
        helper = getattr(self, "_air_ground_lidar_task", None)
        if helper is None:
            helper = self._air_ground_lidar_task = BackgroundShellTask()
        self.set_status("正在启动 AT128 点云采集桥接…")
        helper.run_async(
            ["bash", str(lidar_sh), "start", "--lidar", "AT128", "--container", "agps",
             "--session", str(session_path), "--runtime-dir", str(runtime_dir), "--start-driver"],
            "start AT128",
            on_done=lambda ok, msg: QTimer.singleShot(
                0, lambda: self.set_status("AT128 点云流已启动" if ok else f"AT128 启动失败：{msg}")),
        )

    def _resolve_bound_camera_serial(self, camera):
        try:
            slot = int(camera[3:]) - 1
        except ValueError:
            return None
        if 0 <= slot < len(self.overview_page._slot_serials):
            serial = self.overview_page._slot_serials[slot]
            if serial:
                return serial
        session = self.cam_lidar_page.session
        if session and camera in session.cameras:
            return session.cameras[camera].serial
        for serial, pos in CAMERA_POSITIONS.items():
            if pos == slot + 1:
                return serial
        return None

    def _air_ground_camera_stream(self, camera, enabled):
        if self.sdk is None:
            self.set_status("海康 MVS SDK 未就绪，无法打开车端相机")
            return
        if not self.cameras:
            self.refresh_cameras()
        serial = self._resolve_bound_camera_serial(camera)
        if not serial:
            self.set_status(f"未找到 {camera} 绑定的相机序列号")
            return
        connected = serial in self.connected_camera_serials()
        if enabled and not connected:
            self.toggle_overview_camera(serial)
        elif not enabled and connected:
            self.toggle_overview_camera(serial)

    def _air_ground_yolo_detection(self, camera, enabled):
        from calibration_system.air_ground.xsim_service import BackgroundShellTask

        runtime_dir = Path(self.overview_page._perception_runtime)
        start_sh = Path(__file__).resolve().parents[2] / "scripts/perception/start.sh"
        helper = getattr(self, "_air_ground_yolo_task", None)
        if helper is None:
            helper = self._air_ground_yolo_task = BackgroundShellTask()
        if not enabled:
            if self.overview_page.perception_toggle.isChecked():
                self.overview_page.perception_toggle.setChecked(False)
            helper.run_async(
                ["bash", str(start_sh), "stop", "--runtime-dir", str(runtime_dir)],
                "stop yolo",
                on_done=lambda ok, msg: QTimer.singleShot(
                    0, lambda: self.set_status("车端 YOLO 检测已停止" if ok else f"停止 YOLO 提示：{msg}")),
            )
            return
        self._air_ground_camera_stream(camera, True)
        if self.overview_page.perception_scheme.currentIndex() != 0:
            self.overview_page.perception_scheme.setCurrentIndex(0)
        session = self.cam_lidar_page.session
        session_path = session.path if session else self._air_ground_start_session
        cmd = ["bash", str(start_sh), "start", "--runtime-dir", str(runtime_dir),
               "--lidar-runtime-dir", str(runtime_dir / "clouds")]
        local_cfg = Path(__file__).resolve().parents[2] / "data/perception/local.json"
        if local_cfg.is_file():
            cmd.extend(["--config", str(local_cfg)])
        if session_path:
            cmd.extend(["--calibration-session", str(session_path)])
        self.set_status("正在启动车端 YOLOv8m + AT128 测距推理后端…")

        def _after_worker(ok, msg):
            def _apply():
                if ok:
                    if not self.overview_page.perception_toggle.isChecked():
                        self.overview_page.perception_toggle.setChecked(True)
                    self.set_status("车端 YOLOv8m + AT128 测距检测已启动")
                else:
                    prev = self.air_ground_page.car_yolo_toggle.blockSignals(True)
                    self.air_ground_page.car_yolo_toggle.setChecked(False)
                    self.air_ground_page.car_yolo_toggle.setText("启动车端YOLO")
                    self.air_ground_page.car_yolo_toggle.blockSignals(prev)
                    self.set_status(f"车端 YOLO 后端启动失败：{msg}")
            QTimer.singleShot(0, _apply)

        helper.run_async(cmd, "start yolo", on_done=_after_worker)

    def _air_ground_layout(self, fullscreen):
        if fullscreen:
            self._air_ground_ui_before = self.sidebar_toggle_button.isChecked(), self.shared_log_panel.isVisible()
            if not self.sidebar_toggle_button.isChecked():
                self.sidebar_toggle_button.click()
            self.shared_log_panel.hide()
        else:
            sidebar, logs = getattr(self, "_air_ground_ui_before", (False, True))
            if self.sidebar_toggle_button.isChecked() != sidebar:
                self.sidebar_toggle_button.click()
            self.shared_log_panel.setVisible(logs)

    def open_detection_debug(self):
        self.show_page(PAGE_CAMERA)
        self.camera_tasks.setCurrentWidget(self.detection_debug)
        self.detection_debug.load_values()

    def choose_radar_points_file(self):
        current = self.args.radar_points.expanduser().resolve()
        path, _filter = QFileDialog.getSaveFileName(
            self, "选择或新建毫米波雷达点位文件", str(current), "CSV 点位文件 (*.csv)")
        if not path:
            return
        selected = Path(path).expanduser()
        if selected.suffix.lower() != ".csv":
            selected = selected.with_suffix(".csv")
        selected = selected.resolve()
        if selected == current:
            return
        if self.radar_records:
            answer = QMessageBox.question(
                self, "切换点位文件",
                "当前点位已经保存在原文件中。确定切换并载入另一个点位文件吗？")
            if answer != QMessageBox.Yes:
                return
        self.args.radar_points = selected
        self.radar_page.session_label.setText(f"点位文件：{selected.name}")
        self.radar_page.session_label.setToolTip(str(selected))
        self.radar_page.result.clear()
        self.load_radar_points()
        self.set_status(f"已切换点位文件：{selected}")

    def toggle_radar(self):
        running = any(process is not None and process.state() != QProcess.NotRunning
                      for process in (self.radar_probe_process, self.radar_driver_process,
                                      self.radar_process,
                                      self.radar_pointcloud_process))
        if running:
            self.stop_radar()
        else:
            self.start_radar()

    def _radar_start_failed(self, message):
        """Keep startup failures visible on the page even with logs collapsed."""
        self.radar_page.connect_button.setEnabled(True)
        self.radar_page.connect_button.setText("启动雷达驱动")
        self.radar_page.values.setText("启动失败：" + message)
        self.radar_page.values.setToolTip(message)
        self.radar_page.pointcloud_frame.setText("毫米波驱动未就绪；查看上方启动失败原因")
        self.set_status(message)

    def start_radar(self, auto=False):
        workspace = self.args.radar_workspace.expanduser().resolve()
        setup = workspace / "install" / "setup.bash"
        launcher = workspace / "scripts" / "start_calibration.sh"
        network_check = workspace / "scripts" / "check_network.sh"
        if not setup.is_file():
            self._radar_start_failed(f"Nebula 工作空间尚未构建：{setup}；请先构建当前工程的毫米波驱动")
            return
        if not launcher.is_file():
            self._radar_start_failed(f"雷达启动脚本不存在：{launcher}")
            return
        if not network_check.is_file():
            self._radar_start_failed(f"雷达数据检查脚本不存在：{network_check}")
            return
        required = (
            workspace / "install/nebula_continental/lib/nebula_continental/continental_ars548_ros_wrapper_node",
            workspace / "install/nebula_bev_tools/lib/nebula_bev_tools/corner_reflector_node",
        )
        for binary in required:
            if not binary.is_file() or not os.access(binary, os.X_OK):
                self._radar_start_failed(f"毫米波驱动构建不完整：{binary}；请重新构建当前工作空间")
                return
        if self.radar_probe_process is not None:
            return
        self.radar_probe_process = QProcess(self)
        self.radar_probe_process.setProperty("automatic", auto)
        self.radar_probe_process.setProcessChannelMode(QProcess.MergedChannels)
        self.radar_probe_process.finished.connect(self.radar_probe_finished)
        self.radar_probe_process.errorOccurred.connect(self.radar_probe_error)
        self.radar_probe_process.start("/bin/bash", [str(network_check)])
        self.radar_page.connect_button.setEnabled(False)
        self.radar_page.connect_button.setText("检测雷达…")
        self.radar_page.values.setText("正在检查 ARS548 真实数据接入…")

    def radar_probe_error(self, error):
        if error != QProcess.FailedToStart or self.radar_probe_process is None:
            return
        process = self.radar_probe_process
        self.radar_probe_process = None
        self._radar_start_failed("雷达连通性检查无法启动：" + process.errorString())
        process.deleteLater()

    def radar_probe_finished(self, exit_code, _status):
        process = self.radar_probe_process
        automatic = bool(process.property("automatic")) if process is not None else False
        output = (bytes(process.readAllStandardOutput()).decode("utf-8", errors="replace").strip()
                  if process is not None else "")
        self.radar_probe_process = None
        if process is not None:
            process.deleteLater()
        self.radar_page.connect_button.setEnabled(True)
        if exit_code != 0:
            reason = output.splitlines()[-1] if output else "未收到 ARS548 数据，请检查供电与网络"
            self._radar_start_failed(("自动接入未完成：" if automatic else "") + reason)
            return
        self.launch_radar_stack()

    def launch_radar_stack(self):
        workspace = self.args.radar_workspace.expanduser().resolve()
        launcher = workspace / "scripts" / "start_calibration.sh"
        self.radar_driver_process = QProcess(self)
        self.radar_driver_process.setProcessEnvironment(radar_process_environment(workspace))
        self.radar_stopping = False
        self.radar_driver_process.setProcessChannelMode(QProcess.MergedChannels)
        self.radar_driver_process.readyReadStandardOutput.connect(self.drain_radar_driver_output)
        self.radar_driver_process.finished.connect(self.radar_driver_finished)
        self.radar_driver_process.errorOccurred.connect(self.radar_driver_error)
        self.radar_driver_process.start("setsid", [str(launcher)])
        self.radar_page.connect_button.setText("停止雷达驱动")
        self.radar_page.values.setToolTip("")
        self.radar_page.values.setText("正在启动 Nebula 与角反检测…")
        self.set_status("已检测到 ARS548，正在启动毫米波驱动")
        QTimer.singleShot(1500, self.start_radar_bridge)

    def start_radar_bridge(self):
        if (self.radar_driver_process is None or
                self.radar_driver_process.state() == QProcess.NotRunning):
            return
        workspace = self.args.radar_workspace.expanduser().resolve()
        setup = workspace / "install" / "setup.bash"
        command = (
            "source /opt/ros/humble/setup.bash && "
            f"source {shlex.quote(str(setup))} && "
            "exec /usr/bin/python3 -m calibration_system.radar.marker_stream"
        )
        self.radar_process = QProcess(self)
        self.radar_process.setProcessEnvironment(radar_process_environment(workspace))
        self.radar_process.readyReadStandardOutput.connect(self.read_radar_output)
        self.radar_process.readyReadStandardError.connect(self.read_radar_error)
        self.radar_process.finished.connect(self.radar_finished)
        self.radar_process.errorOccurred.connect(self.radar_error)
        self.radar_process.start("/bin/bash", ["-lc", command])
        pointcloud_topic = self.radar_page.pointcloud_topic.text().strip()
        if not pointcloud_topic.startswith("/"):
            pointcloud_topic = "/detection_points"
            self.radar_page.pointcloud_topic.setText(pointcloud_topic)
        pointcloud_command = (
            "source /opt/ros/humble/setup.bash && "
            f"source {shlex.quote(str(setup))} && "
            "exec /usr/bin/python3 -m calibration_system.radar.pointcloud_stream "
            f"--topic {shlex.quote(pointcloud_topic)} "
            "--max-points 12000 --max-output-bytes 1048576"
        )
        self.radar_pointcloud_buffer = ""
        self.radar_pointcloud_received = False
        self.radar_pointcloud_process = QProcess(self)
        self.radar_pointcloud_process.setProcessEnvironment(radar_process_environment(workspace))
        self.radar_pointcloud_process.readyReadStandardOutput.connect(
            self.read_radar_pointcloud_output)
        self.radar_pointcloud_process.readyReadStandardError.connect(
            self.read_radar_pointcloud_error)
        self.radar_pointcloud_process.finished.connect(
            self.radar_pointcloud_finished)
        self.radar_pointcloud_process.errorOccurred.connect(
            self.radar_pointcloud_error)
        self.radar_pointcloud_process.start("/bin/bash", ["-lc", pointcloud_command])
        self.radar_page.values.setText("正在等待角反 Marker…")
        self.radar_page.pointcloud_frame.setText(
            f"等待 {pointcloud_topic or '/detection_points'}")
        self.set_status(
            "正在连接 /radar/calibration/corner_reflector 和 "
            f"{pointcloud_topic or '/detection_points'}")
        self.radar_page.filter_controls.invalidate()
        self.read_radar_parameters()

    def drain_radar_driver_output(self):
        if self.radar_driver_process is not None:
            output = bytes(
                self.radar_driver_process.readAllStandardOutput()
            ).decode("utf-8", errors="replace").strip()
            if output:
                self.log_bus.append(output, LogSource.RADAR)

    def radar_driver_finished(self, exit_code, status):
        self.drain_radar_driver_output()
        self.cancel_radar_parameter_request()
        self.radar_driver_process = None
        for process in (self.radar_process, self.radar_pointcloud_process):
            if process is not None and process.state() != QProcess.NotRunning:
                process.terminate()
        if exit_code != 0 and not self.radar_stopping:
            reason = "进程崩溃" if status == QProcess.CrashExit else f"退出码 {exit_code}"
            self._radar_start_failed(f"毫米波驱动异常退出：{reason}；详情见运行日志")
        else:
            self.radar_page.values.setText("毫米波驱动已停止")
        self.radar_page.connect_button.setText("启动雷达驱动")
        self.update_sensor_statuses()

    def radar_driver_error(self, _error):
        if self.radar_driver_process is not None:
            self._radar_start_failed("毫米波驱动启动失败：" + self.radar_driver_process.errorString())

    def reacquire_radar_target(self):
        controls = self.radar_page.filter_controls
        if not controls.ready:
            self.set_status("请先读取角反节点的当前参数")
            return
        try:
            values = controls.values()
        except ValueError as exc:
            controls.status.setText(str(exc))
            return
        self.start_radar_parameter_request("apply", values)

    def read_radar_parameters(self):
        self.start_radar_parameter_request("read")

    def clear_radar_target_samples(self):
        self.radar_samples.clear()
        self.radar_detection = None
        self.radar_buffer = ""
        if self.radar_process is not None:
            self.radar_process.readAllStandardOutput()
        self.radar_page.view.set_detection(None)
        self.radar_page.range_panel.set_detection(None)
        self.radar_page.range_panel.set_history([])
        self.radar_page.record_button.setEnabled(False)

    def start_radar_parameter_request(self, operation, values=None):
        if self.radar_reacquire_process is not None:
            return
        setup = self.args.radar_workspace.expanduser().resolve() / "install" / "setup.bash"
        if not setup.is_file():
            self.set_status(f"Nebula 工作空间尚未构建：{setup}")
            return
        if operation == "apply":
            self.clear_radar_target_samples()
            self.radar_page.values.setText("正在应用角反参数…")
        command = (
            "source /opt/ros/humble/setup.bash && "
            f"source {shlex.quote(str(setup))} && "
            "exec /usr/bin/python3 -m calibration_system.radar.parameter_client "
            f"{operation} --values {shlex.quote(json.dumps(values))} "
            f"--settings-file {shlex.quote(str(filter_settings_path(self.args.radar_workspace)))}"
        )
        process = QProcess(self)
        process.setProperty("operation", operation)
        process.setProcessEnvironment(radar_process_environment(self.args.radar_workspace))
        self.radar_reacquire_process = process
        process.setProcessChannelMode(QProcess.MergedChannels)
        process.finished.connect(lambda code, status: self.radar_reacquire_finished(process, code, status))
        process.errorOccurred.connect(
            lambda error: self.radar_reacquire_finished(process, -1, QProcess.CrashExit)
            if error == QProcess.FailedToStart else None)
        watchdog = QTimer(process)
        watchdog.setSingleShot(True)
        watchdog.timeout.connect(process.kill)
        process.finished.connect(watchdog.stop)
        controls = self.radar_page.filter_controls
        controls.set_busy(True)
        controls.status.setText("正在读取…" if operation == "read" else "正在应用并回读…")
        self.radar_page.reacquire_button.setEnabled(False)
        process.start("/bin/bash", ["-lc", command])
        watchdog.start(12000)

    def radar_reacquire_finished(self, process, exit_code, _status):
        if process is not self.radar_reacquire_process:
            process.deleteLater()
            return
        output = bytes(process.readAllStandardOutput()).decode("utf-8", errors="replace").strip()
        operation = process.property("operation")
        self.radar_reacquire_process = None
        process.deleteLater()
        controls = self.radar_page.filter_controls
        result = {}
        for line in output.splitlines():
            try:
                value = json.loads(line)
                if isinstance(value, dict):
                    result = value
            except json.JSONDecodeError:
                continue
        try:
            if "parameters" in result:
                controls.set_values(result["parameters"])
                self.radar_page._update_range_targets(controls.applied)
            if exit_code != 0 or not result.get("ok"):
                raise ValueError(result.get("error") or "参数操作失败或超时，请读取节点参数核对")
            if "parameters" not in result:
                raise ValueError("节点未返回参数，请重新读取")
            text = "已读取节点参数"
            if operation == "apply":
                if not result.get("saved"):
                    raise ValueError("参数已应用但未确认保存；重启前请重新应用并核对")
                text = "参数已应用并保存；等待新候选"
        except ValueError as exc:
            text = str(exc)
            self.log_bus.append(output or text, LogSource.RADAR, LogLevel.WARNING)
        if operation == "apply":
            self.clear_radar_target_samples()
            self.radar_page.values.setText("等待新候选；稳定后再采集均值")
        controls.set_busy(False)
        controls.status.setText(text)
        self.radar_page.reacquire_button.setEnabled(controls.ready)
        self.set_status(text)

    def cancel_radar_parameter_request(self):
        process = self.radar_reacquire_process
        self.radar_reacquire_process = None
        if process is not None:
            if process.state() != QProcess.NotRunning:
                process.terminate()
                if not process.waitForFinished(500):
                    process.kill()
                    process.waitForFinished(500)
            process.deleteLater()
        self.radar_page.filter_controls.invalidate()
        self.radar_page.reacquire_button.setEnabled(False)

    def stop_radar(self):
        self.radar_stopping = True
        self.cancel_radar_parameter_request()
        for process in (self.radar_probe_process, self.radar_process,
                        self.radar_pointcloud_process):
            if process is not None and process.state() != QProcess.NotRunning:
                process.terminate()
                if not process.waitForFinished(2000):
                    process.kill()
                    process.waitForFinished(500)
        driver = self.radar_driver_process
        if driver is not None and driver.state() != QProcess.NotRunning:
            try:
                os.killpg(int(driver.processId()), signal.SIGTERM)
            except (ProcessLookupError, PermissionError):
                driver.terminate()
            if not driver.waitForFinished(3000):
                try:
                    os.killpg(int(driver.processId()), signal.SIGKILL)
                except (ProcessLookupError, PermissionError):
                    driver.kill()
                driver.waitForFinished(500)
        self.radar_probe_process = None
        self.radar_process = None
        self.radar_pointcloud_process = None
        self.radar_driver_process = None
        self.radar_stopping = False
        self.radar_buffer = ""
        self.radar_pointcloud_buffer = ""
        self.radar_pointcloud_received = False
        self.radar_detection = None
        self.radar_page.view.set_detection(None)
        self.radar_page.range_panel.set_detection(None)
        self.radar_page.range_panel.set_history([])
        self.radar_page.pointcloud_view.set_points([])
        self.radar_page._pointcloud_meta = None
        self.radar_page.pointcloud_view.set_stream_state("offline")
        self.radar_page.pointcloud_frame.setText("等待消息坐标系")
        self.radar_page.values.setText("尚未连接 /radar/calibration/corner_reflector")
        self.radar_page.record_button.setEnabled(False)
        self.radar_page.connect_button.setEnabled(True)
        self.radar_page.connect_button.setText("启动雷达驱动")
        self.update_sensor_statuses()

    def read_radar_output(self):
        if self.radar_process is None:
            return
        chunk = bytes(self.radar_process.readAllStandardOutput()).decode(
            "utf-8", errors="replace")
        if (self.radar_reacquire_process is not None and
                self.radar_reacquire_process.property("operation") == "apply"):
            self.radar_buffer = ""
            return
        self.radar_buffer += chunk
        lines = self.radar_buffer.split("\n")
        self.radar_buffer = lines.pop()
        for line in lines:
            try:
                data = json.loads(line)
            except json.JSONDecodeError:
                continue
            if not isinstance(data, dict) or "detected" not in data:
                continue
            first_detection = self.radar_detection is None and bool(data["detected"])
            if data["detected"] and "track_id" in data:
                previous = self.radar_detection or {}
                if (data.get("mode"), data["track_id"]) != (previous.get("mode"), previous.get("track_id")):
                    self.radar_samples.clear()
            self.radar_detection = data if data["detected"] else None
            if data["detected"]:
                if first_detection:
                    self.set_status("ARS548 角反候选已捕获，请核对实物位置")
                self.radar_samples.append(data)
            self.radar_page.view.set_detection(data)
            self.radar_page.range_panel.set_detection(data)
            self.radar_page.range_panel.set_history(self.radar_samples)
            self.radar_page.record_button.setEnabled(bool(data["detected"]))
            if data["detected"]:
                self.radar_page.values.setText(
                    f"坐标系 {data.get('frame_id', '-')}\n"
                    f"XYZ = ({data['x']:.3f}, {data['y']:.3f}, {data['z']:.3f}) m\n"
                    f"距离 {data['range']:.3f} m | 方位 {data['azimuth']:.2f}° | "
                    f"俯仰 {data['elevation']:.2f}°\n"
                    f"RCS {data.get('rcs', float('nan')):.0f} dBsm | "
                    f"PPV {data.get('ppv', float('nan')):.0f}%"
                )
            else:
                self.radar_page.values.setText("当前没有满足条件的角反候选")

    def read_radar_error(self):
        if self.radar_process is None:
            return
        output = bytes(self.radar_process.readAllStandardError()).decode(
            "utf-8", errors="replace").strip()
        if output:
            self.log_bus.append(output, LogSource.RADAR, LogLevel.WARNING)

    def read_radar_pointcloud_output(self):
        process = self.radar_pointcloud_process
        if process is None:
            return
        chunk = bytes(process.readAllStandardOutput()).decode(
            "utf-8", errors="replace")
        self.radar_pointcloud_buffer += chunk
        lines = self.radar_pointcloud_buffer.split("\n")
        self.radar_pointcloud_buffer = lines.pop()
        for line in lines:
            try:
                data = json.loads(line)
            except json.JSONDecodeError:
                if line.strip():
                    self.log_bus.append(line[:2000], LogSource.RADAR,
                                         LogLevel.WARNING)
                continue
            if not isinstance(data, dict) or not isinstance(data.get("points"), list):
                continue
            self.radar_pointcloud_received = True
            self.radar_page.set_pointcloud_payload(data)
            self.update_sensor_statuses()

    def read_radar_pointcloud_error(self):
        process = self.radar_pointcloud_process
        if process is None:
            return
        output = bytes(process.readAllStandardError()).decode(
            "utf-8", errors="replace").strip()
        if output:
            self.log_bus.append(output, LogSource.RADAR, LogLevel.WARNING)

    def radar_pointcloud_finished(self, exit_code, _status):
        self.read_radar_pointcloud_output()
        process = self.radar_pointcloud_process
        self.radar_pointcloud_process = None
        if not self.radar_stopping:
            self.radar_page.pointcloud_view.set_stream_state("stale")
            if exit_code != 0:
                self.log_bus.append(
                    f"毫米波点云桥已退出（代码 {exit_code}）；"
                    "当前页面不会伪造点云",
                    LogSource.RADAR, LogLevel.WARNING)
        if process is not None:
            process.deleteLater()
        self.update_sensor_statuses()

    def radar_pointcloud_error(self, _error):
        process = self.radar_pointcloud_process
        if process is not None:
            self.log_bus.append(
                f"毫米波点云桥启动失败：{process.errorString()}",
                LogSource.RADAR, LogLevel.WARNING)

    def radar_finished(self, exit_code, _status):
        self.radar_page.record_button.setEnabled(False)
        if exit_code != 0 and self.radar_driver_process is not None:
            self.set_status(f"雷达显示进程已退出，退出码 {exit_code}")
        self.update_sensor_statuses()

    def radar_error(self, _error):
        if self.radar_process is not None:
            self.set_status(f"雷达显示启动失败：{self.radar_process.errorString()}")

    def record_radar_point(self):
        if self.radar_detection is None:
            self.set_status("当前没有可记录的角反位置")
            return
        point_id = self.radar_page.point_id.text().strip()
        if not point_id:
            self.set_status("请填写点位编号")
            return
        if any(item["point_id"] == point_id for item in self.radar_records):
            self.set_status(f"点位编号 {point_id} 已存在；请使用新编号或先删除旧记录")
            return
        count = self.radar_page.sample_count.value()
        if len(self.radar_samples) < count:
            self.set_status(f"稳定样本不足：需要 {count} 帧，当前只有 {len(self.radar_samples)} 帧")
            return
        samples = list(self.radar_samples)[-count:]
        keys = ("x", "y", "z", "range", "azimuth", "elevation", "rcs", "ppv")
        arrays = {key: np.asarray([item[key] for item in samples], dtype=np.float64)
                  for key in keys}
        range_std = float(arrays["range"].std())
        if range_std > 0.05:
            answer = QMessageBox.question(
                self, "目标不够稳定",
                f"最近 {count} 帧距离标准差为 {range_std:.3f} m，仍然保存吗？")
            if answer != QMessageBox.Yes:
                return
        path = self.args.radar_points.expanduser().resolve()
        path.parent.mkdir(parents=True, exist_ok=True)
        new_file = not path.exists() or path.stat().st_size == 0
        reference = [spin.value() for spin in self.radar_page.reference_spins]
        data = {
            "point_id": point_id,
            "role": self.radar_page.role.currentText(),
            "plan": self.radar_page.plan.currentText(),
            "reference_frame": self.radar_page.reference_frame.currentText().strip()
                               or "calibration_frame",
            "reference_x_m": reference[0], "reference_y_m": reference[1],
            "reference_z_m": reference[2],
            "radar_frame": samples[-1].get("frame_id", "continental"),
            "radar_x_m": float(arrays["x"].mean()),
            "radar_y_m": float(arrays["y"].mean()),
            "radar_z_m": float(arrays["z"].mean()),
            "range_m": float(arrays["range"].mean()),
            "azimuth_deg": float(arrays["azimuth"].mean()),
            "elevation_deg": float(arrays["elevation"].mean()),
            "rcs_dbsm": float(arrays["rcs"].mean()),
            "ppv_percent": float(arrays["ppv"].mean()),
            "sample_count": count, "range_std_m": range_std,
            "x_std_m": float(arrays["x"].std()),
            "y_std_m": float(arrays["y"].std()),
            "z_std_m": float(arrays["z"].std()),
            "host_time_ns": time.time_ns(),
            "radar_stamp_ns": samples[-1].get("stamp_ns", ""),
        }
        with path.open("a", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=RADAR_POINT_FIELDS)
            if new_file:
                writer.writeheader()
            writer.writerow(data)
        data["residual_m"] = None
        self.radar_records.append(data)
        self.refresh_radar_table()
        self.radar_page.point_id.setText(f"P{len(self.radar_records) + 1:02d}")
        self.set_status(
            f"已保存 {point_id}：{count} 帧均值，距离 σ={range_std:.4f} m；{path}")

    def load_radar_points(self):
        path = self.args.radar_points.expanduser().resolve()
        self.radar_records = []
        if path.is_file() and path.stat().st_size:
            try:
                with path.open(newline="", encoding="utf-8") as handle:
                    reader = csv.DictReader(handle)
                    if not set(RADAR_POINT_FIELDS).issubset(reader.fieldnames or []):
                        raise RuntimeError("CSV 是旧格式，请换用新的点位文件路径")
                    for row in reader:
                        for key in RADAR_POINT_FIELDS:
                            if key not in ("point_id", "role", "plan", "reference_frame",
                                           "radar_frame"):
                                row[key] = float(row[key]) if row[key] else 0.0
                        row["residual_m"] = None
                        self.radar_records.append(row)
            except (OSError, ValueError, RuntimeError) as exc:
                self.set_status(f"点位文件未载入：{exc}")
        if self.radar_records:
            self.radar_page.reference_frame.setCurrentText(
                self.radar_records[0]["reference_frame"])
        self.refresh_radar_table()
        self.radar_page.point_id.setText(f"P{len(self.radar_records) + 1:02d}")

    def refresh_radar_table(self):
        table = self.radar_page.table
        self.updating_radar_table = True
        table.blockSignals(True)
        table.setRowCount(len(self.radar_records))
        fields = ("point_id", "role", "plan", "reference_x_m", "reference_y_m",
                  "reference_z_m", "radar_x_m", "radar_y_m", "radar_z_m",
                  "range_m", "azimuth_deg", "elevation_deg", "rcs_dbsm",
                  "ppv_percent", "range_std_m", "residual_m")
        for row_index, record in enumerate(self.radar_records):
            for column, field in enumerate(fields):
                value = record.get(field)
                text = "-" if value is None else (f"{value:.4f}" if isinstance(value, float)
                                                   else str(value))
                item = QTableWidgetItem(text)
                if column not in (3, 4, 5):
                    item.setFlags(item.flags() & ~Qt.ItemIsEditable)
                table.setItem(row_index, column, item)
        table.blockSignals(False)
        self.updating_radar_table = False
        calibration = sum(item["role"] == "标定" for item in self.radar_records)
        validation = sum(item["role"] == "验证" for item in self.radar_records)
        self.radar_page.point_count.setText(
            f"共 {len(self.radar_records)} 点：标定 {calibration}，验证 {validation}")

    def radar_table_item_changed(self, item):
        if self.updating_radar_table or item.column() not in (3, 4, 5):
            return
        row = item.row()
        if not 0 <= row < len(self.radar_records):
            return
        fields = {3: "reference_x_m", 4: "reference_y_m", 5: "reference_z_m"}
        field = fields[item.column()]
        try:
            value = float(item.text().strip())
            if not np.isfinite(value):
                raise ValueError
        except ValueError:
            self.updating_radar_table = True
            item.setText(f"{float(self.radar_records[row][field]):.4f}")
            self.updating_radar_table = False
            self.show_radar_problem("参考坐标必须是有限数值，例如 5.25 或 -1.30")
            return
        record = self.radar_records[row]
        record[field] = value
        record["residual_m"] = None
        self.rewrite_radar_points()
        self.radar_page.result.setPlainText(
            f"已更新 {record['point_id']} 的{self.radar_page.table.horizontalHeaderItem(item.column()).text()}"
            f" = {value:.4f} m；重新计算外参后更新残差。")
        self.set_status(f"已更新点位 {record['point_id']} 的参考坐标")

    def delete_radar_point(self):
        row = self.radar_page.table.currentRow()
        if row < 0:
            self.set_status("请先在点位表中选择一行")
            return
        record = self.radar_records[row]
        answer = QMessageBox.question(
            self, "删除雷达点位", f"删除点位 {record['point_id']}？\n"
            "此操作将更新当前点位文件，不会删除原始传感器数据。",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if answer != QMessageBox.Yes:
            return
        removed = self.radar_records.pop(row)
        self.rewrite_radar_points()
        self.refresh_radar_table()
        self.set_status(f"已删除点位 {removed['point_id']}")

    def update_selected_radar_reference(self):
        row = self.radar_page.table.currentRow()
        if row < 0:
            self.show_radar_problem("请先在点位表中选择需要更新的一行")
            return
        record = self.radar_records[row]
        frame = self.radar_page.reference_frame.currentText().strip()
        if not frame:
            self.show_radar_problem("参考坐标系不能为空")
            return
        values = [spin.value() for spin in self.radar_page.reference_spins]
        previous = ", ".join(f"{record.get('reference_' + axis + '_m', 0):.4f}" for axis in "xyz")
        updated = ", ".join(f"{value:.4f}" for value in values)
        answer = QMessageBox.question(
            self, "确认更新参考坐标", f"点位：{record['point_id']}\n"
            f"原值：{record.get('reference_frame', '')} · ({previous}) m\n"
            f"新值：{frame} · ({updated}) m\n"
            "使用采点面板中的参考值覆盖当前点位，并清除该点残差？",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if answer != QMessageBox.Yes:
            return
        record.update({
            "reference_frame": frame,
            "reference_x_m": values[0],
            "reference_y_m": values[1],
            "reference_z_m": values[2],
            "residual_m": None,
        })
        self.rewrite_radar_points()
        self.refresh_radar_table()
        self.radar_page.table.selectRow(row)
        self.radar_page.result.setPlainText(
            f"已更新 {record['point_id']} 的参考坐标："
            f"{frame} ({values[0]:.4f}, {values[1]:.4f}, {values[2]:.4f}) m")
        self.set_status(f"已更新点位 {record['point_id']} 的参考坐标")

    def show_radar_problem(self, message):
        self.radar_page.result.setPlainText(f"无法计算外参：{message}")
        self.set_status(message)
        QMessageBox.warning(self, "毫米波雷达外参", message)

    def rewrite_radar_points(self):
        path = self.args.radar_points.expanduser().resolve()
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=RADAR_POINT_FIELDS)
            writer.writeheader()
            for record in self.radar_records:
                writer.writerow({key: record.get(key, "") for key in RADAR_POINT_FIELDS})

    def solve_radar_extrinsic(self):
        calibration = [item for item in self.radar_records if item["role"] == "标定"]
        if len(calibration) < 3:
            self.show_radar_problem("至少需要 3 个非共线标定点；建议采集 8-12 个")
            return
        reference_frames = {item["reference_frame"] for item in self.radar_records}
        radar_frames = {item["radar_frame"] for item in self.radar_records}
        if len(reference_frames) != 1 or len(radar_frames) != 1:
            self.show_radar_problem("点位使用了不同坐标系，不能联合求解")
            return
        source = np.asarray([[item["radar_x_m"], item["radar_y_m"], item["radar_z_m"]]
                             for item in calibration])
        target = np.asarray([[item["reference_x_m"], item["reference_y_m"],
                              item["reference_z_m"]] for item in calibration])
        if len(np.unique(np.round(target, decimals=6), axis=0)) < 3:
            self.show_radar_problem(
                "参考XYZ只有不足3个不同位置。当前截图中的7个参考点全部为(0,0,0)，"
                "请为每个点补录其在参考系中的实际XYZ。")
            return
        try:
            rotation, translation = rigid_transform(source, target)
        except RuntimeError as exc:
            self.show_radar_problem(str(exc))
            return

        for record in self.radar_records:
            radar = np.array([record["radar_x_m"], record["radar_y_m"],
                              record["radar_z_m"]])
            reference = np.array([record["reference_x_m"], record["reference_y_m"],
                                  record["reference_z_m"]])
            record["residual_m"] = float(np.linalg.norm(rotation @ radar + translation - reference))
        calibration_errors = [item["residual_m"] for item in calibration]
        validation = [item for item in self.radar_records if item["role"] == "验证"]
        validation_errors = [item["residual_m"] for item in validation]
        rpy_deg = np.degrees(rotation_to_rpy(rotation))
        quaternion = rotation_to_quaternion(rotation)
        result = {
            "created_at": datetime.now().isoformat(timespec="seconds"),
            "transform": f"{next(iter(reference_frames))}_from_{next(iter(radar_frames))}",
            "parent_frame": next(iter(reference_frames)),
            "child_frame": next(iter(radar_frames)),
            "equation": "p_parent = R_parent_child * p_child + t_parent_child",
            "rotation_matrix": rotation.tolist(),
            "translation_m": translation.tolist(),
            "rpy_deg": rpy_deg.tolist(),
            "quaternion_xyzw": quaternion.tolist(),
            "calibration_points": len(calibration),
            "validation_points": len(validation),
            "calibration_rms_m": float(np.sqrt(np.mean(np.square(calibration_errors)))),
            "calibration_max_m": float(max(calibration_errors)),
            "validation_rms_m": (float(np.sqrt(np.mean(np.square(validation_errors))))
                                 if validation_errors else None),
            "validation_max_m": float(max(validation_errors)) if validation_errors else None,
            "source_csv": str(self.args.radar_points.expanduser().resolve()),
        }
        self.save_radar_extrinsic(result)
        self.refresh_radar_table()
        validation_text = (f"验证 RMS={result['validation_rms_m']:.4f} m"
                           if validation_errors else "尚无留出验证点")
        warning = "\n警告：标定点少于建议的 8 个。" if len(calibration) < 8 else ""
        self.radar_page.result.setPlainText(
            f"{result['transform']}\n"
            f"t = ({translation[0]:.6f}, {translation[1]:.6f}, {translation[2]:.6f}) m\n"
            f"RPY = ({rpy_deg[0]:.4f}, {rpy_deg[1]:.4f}, {rpy_deg[2]:.4f}) deg\n"
            f"标定 RMS={result['calibration_rms_m']:.4f} m，"
            f"最大={result['calibration_max_m']:.4f} m；{validation_text}{warning}")
        self.set_status("雷达外参已计算并导出；请检查留出验证误差后再发布 TF")

    def save_radar_extrinsic(self, result):
        folder = self.args.radar_points.expanduser().resolve().parent
        folder.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        json_path = folder / f"radar_extrinsic_{stamp}.json"
        json_path.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n",
                             encoding="utf-8")
        latest_json = folder / "radar_extrinsic_latest.json"
        latest_json.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n",
                               encoding="utf-8")
        r = result["rotation_matrix"]
        t = result["translation_m"]
        q = result["quaternion_xyzw"]
        yaml_text = (
            f"parent_frame: {result['parent_frame']}\nchild_frame: {result['child_frame']}\n"
            "translation_m:\n"
            f"  x: {t[0]:.9f}\n  y: {t[1]:.9f}\n  z: {t[2]:.9f}\n"
            "quaternion_xyzw:\n"
            f"  x: {q[0]:.9f}\n  y: {q[1]:.9f}\n  z: {q[2]:.9f}\n  w: {q[3]:.9f}\n"
            "rotation_matrix:\n" + "\n".join(
                f"  - [{row[0]:.9f}, {row[1]:.9f}, {row[2]:.9f}]" for row in r) + "\n"
            f"calibration_rms_m: {result['calibration_rms_m']:.9f}\n"
            f"validation_rms_m: {result['validation_rms_m']}\n"
            "static_transform_publisher: >-\n"
            f"  ros2 run tf2_ros static_transform_publisher --x {t[0]:.9f} "
            f"--y {t[1]:.9f} --z {t[2]:.9f} --qx {q[0]:.9f} --qy {q[1]:.9f} "
            f"--qz {q[2]:.9f} --qw {q[3]:.9f} --frame-id {result['parent_frame']} "
            f"--child-frame-id {result['child_frame']}\n"
        )
        (folder / "radar_extrinsic_latest.yaml").write_text(yaml_text, encoding="utf-8")

    def update_controls(self):
        serials = self.connected_camera_serials()
        for worker, combo, connect, save, pending in (
                (self.camera, self.camera_combo, self.connect_button, self.save_button, self._pending_primary_serial),
                (self.secondary_camera, self.secondary_camera_combo, self.secondary_connect_button,
                 self.secondary_save_button, self._pending_secondary_serial)):
            serial = combo.currentData()
            connected = worker is not None
            connect.setText("断开相机" if connected else "连接相机")
            available = serial in self.preview_workers or (serial not in serials and self.camera_capacity_available(serial))
            connect.setEnabled(pending is None and (connected or (self.sdk is not None and bool(serial) and available)))
            combo.setEnabled(not connected and pending is None)
            save.setEnabled(connected and bool(worker.active) and self.output_dir is not None)
        self.refresh_button.setEnabled(self.sdk is not None and self._camera_discovery is None)
        for control in (self.gain_slider, self.gain_spin, self.apply_gain_button):
            control.setEnabled(self.camera is not None and bool(self.camera.active))
        for control in (self.secondary_gain_slider, self.secondary_gain_spin, self.secondary_apply_gain_button):
            control.setEnabled(self.secondary_camera is not None and bool(self.secondary_camera.active))
        self.update_debug_titles()
        self.update_sensor_statuses()

    def set_camera_devices(self, cameras, *, start_unbound=True):
        current = [self.selected["serial"] if self.selected else self.camera_combo.currentData(),
                   self.secondary_selected["serial"] if self.secondary_selected else self.secondary_camera_combo.currentData()]
        cameras = list(cameras)
        positions = resolve_positions(cameras, CAMERA_POSITIONS)
        CAMERA_POSITIONS.update(positions)
        self.overview_page.set_camera_positions({s:position_number(s,positions) for s in positions})
        self.cameras = sorted(cameras,key=lambda d:(position_number(d["serial"],CAMERA_POSITIONS),d["serial"]))
        self.camera_enumeration_error = ""
        self.cam_lidar_page.devices=list(self.cameras)
        self.cam_lidar_page.devices_refreshed=True
        entries = {d["serial"]:d for d in self.cameras}
        for worker, selection in ((self.camera,self.selected),(self.secondary_camera,self.secondary_selected)):
            if worker is not None and selection:
                entries.setdefault(selection["serial"],selection)
        for lane, combo in enumerate((self.camera_combo,self.secondary_camera_combo)):
            combo.clear()
            for serial, entry in entries.items():
                name = CAMERA_POSITIONS.get(serial,entry["model"])
                combo.addItem(name,serial)
                combo.setItemData(combo.count()-1,
                    f"{entry['model']} · {serial} · {entry.get('ip','未发现IP')}",Qt.ToolTipRole)
            index = combo.findData(current[lane]) if current[lane] else -1
            if index < 0 and lane == 1:
                index = next((i for i in range(combo.count()) if combo.itemData(i)!=self.camera_combo.currentData()),0)
            if index >= 0: combo.setCurrentIndex(index)
            combo.setToolTip(str(combo.currentData(Qt.ToolTipRole) or ""))
        self.update_controls()
        if start_unbound:
            self._sync_unbound_previews()

    def refresh_cameras(self, _checked=False):
        if self._camera_discovery is not None:
            self.set_status("正在刷新相机设备，请稍候")
            return
        if self.sdk is None:
            return
        try:
            self.set_camera_devices(enumerate_cameras(self.sdk))
            self.set_status(f"发现 {len(unique_camera_serials(self.cameras))} 台相机")
        except (RuntimeError,OSError) as exc:
            self.cameras = []
            self.camera_combo.clear()
            self.secondary_camera_combo.clear()
            self.camera_enumeration_error = str(exc)
            self.set_status(f"枚举相机失败：{exc}")
        self.update_controls()

    def request_camera_discovery(self, _checked=False):
        if self.sdk is None:
            self.set_status("相机SDK不可用，请检查SDK安装；无需启动总览")
            return
        if self._closing or self._camera_discovery is not None:
            return
        self._camera_discovery_attempted = True
        task = CameraDiscoveryTask(self.sdk, enumerate_cameras, self)
        self._camera_discovery = task
        self.refresh_button.setEnabled(False)
        self.set_status("正在刷新相机设备，不会打开相机或启动雷达")
        task.finished.connect(self._camera_discovery_finished)
        task.start()

    def _camera_discovery_finished(self):
        task, self._camera_discovery = self._camera_discovery, None
        if task is None:
            return
        try:
            if not self._closing:
                if task.error:
                    self.cameras = []
                    self.camera_combo.clear()
                    self.secondary_camera_combo.clear()
                    self.camera_enumeration_error = task.error
                    self.set_status(f"枚举相机失败：{task.error}；可点击顶部刷新重试")
                else:
                    self.set_camera_devices(task.devices, start_unbound=False)
                    self.set_status(f"发现 {len(unique_camera_serials(self.cameras))} 台相机；可分别选择和连接")
                self.update_controls()
                if self._start_all_after_discovery:
                    self._start_all_after_discovery = False
                    if not task.error:
                        QTimer.singleShot(0, self.toggle_all_sensors)
        finally:
            task.deleteLater()

    def _radar_is_running(self):
        return any(process is not None and process.state() != QProcess.NotRunning
                   for process in (self.radar_probe_process, self.radar_driver_process,
                                   self.radar_process, self.radar_pointcloud_process))

    def refresh_sensor_toggle(self):
        cameras = self.connected_camera_serials()
        targets = set(unique_camera_serials(self.cameras)[:MAX_CAMERA_STREAMS])
        lidar = all(page.controller.active for page in self.lidar_pages.values())
        any_lidar = any(page.controller.active for page in self.lidar_pages.values()) or self.cam_lidar_page.lidar_controller.active
        radar = self._radar_is_running()
        if not cameras and not any_lidar and not radar and not self._sensor_start_queue:
            self._all_sensors_requested = False
        enabled = self._all_sensors_requested or (
            bool(targets) and targets <= cameras and lidar and radar)
        button = self.overview_page.header.sensors_button
        button.setText("一键断开" if enabled else "一键启用")
        button.setProperty("disconnectSensors", enabled)
        button.setIcon(self.style().standardIcon(QStyle.SP_MediaStop if enabled else QStyle.SP_MediaPlay))
        button.setToolTip("断开全部传感器" if enabled else
                          "启用全部已绑定相机、AT128、QT128 和 ARS548")
        button.setEnabled(not self._stopping_preview_workers and
                          not self.cam_lidar_page.stopping_cameras and
                          not any(page.controller.stopping for page in self.lidar_pages.values()) and
                          not self.cam_lidar_page.lidar_controller.stopping)

    def toggle_all_sensors(self):
        if self._camera_discovery is not None:
            self._start_all_after_discovery = True
            self.set_status("等待相机设备刷新完成后启动传感器")
            return
        if self.cam_lidar_page.has_running_processes():
            self.set_status("联合标定任务运行中，请先停止任务再一键切换设备")
            return
        self.refresh_sensor_toggle()
        if self.overview_page.header.sensors_button.property("disconnectSensors"):
            self._sensor_start_timer.stop()
            self._sensor_start_queue.clear()
            self._all_sensors_requested = False
            self._unbound_preview_paused = getattr(self, "_unbound_preview_paused", set()) | {
                serial for serial in self.connected_camera_serials() if serial not in CAMERA_POSITIONS}
            for serial in list(self.preview_workers):
                self.stop_preview_camera(serial)
            self.disconnect_camera()
            self.cam_lidar_page.disconnect_camera()
            self.cam_lidar_page.stop_preview()
            self.cam_lidar_page.lidar_controller.stop()
            self.stop_all_lidars()
            self.stop_radar()
            self.set_status("已请求断开全部传感器")
        else:
            self._unbound_preview_paused = set()
            self.refresh_cameras()
            serials = unique_camera_serials(self.cameras)
            unbound = set(sorted(serial for serial in serials if serial not in CAMERA_POSITIONS)
                          [:MAX_UNBOUND_STREAMS])
            self._sensor_start_queue = deque(
                serial for serial in serials
                if (serial in CAMERA_POSITIONS or serial in unbound)
                and serial not in self.connected_camera_serials())
            self._all_sensors_requested = True
            for page in self.lidar_pages.values():
                if not page.controller.active:
                    page.start()
            if not self._radar_is_running():
                self.start_radar()
            if self._sensor_start_queue:
                self._sensor_start_timer.start()
            self.set_status("正在启用全部传感器；各设备状态显示在总览中")
        self.refresh_sensor_toggle()

    def stop_all_lidars(self):
        """Stop both native channels, including owned full-cloud subscribers."""
        for page in self.lidar_pages.values():
            page.rosbag.stop_record()
            page.stop_playback()
            page._stop_fusion()
            page.controller.stop()

    def _start_next_sensor_camera(self):
        if not self._sensor_start_queue:
            self._sensor_start_timer.stop()
            return
        serial = self._sensor_start_queue.popleft()
        if serial not in self.connected_camera_serials():
            # Bulk activation belongs to the overview. Routing through the
            # per-card toggle assigns the first two devices to debug cameras.
            self.start_preview_camera(serial)
        if not self._sensor_start_queue:
            self._sensor_start_timer.stop()
        self.refresh_sensor_toggle()

    def toggle_camera(self):
        if self.camera is None:
            self.connect_camera()
        else:
            self.disconnect_primary_camera()

    def connected_camera_serials(self):
        serials = (set(self.preview_workers) | set(self._stopping_preview_workers) |
                   set(self.cam_lidar_page.stopping_cameras) |
                   {w.serial for w in self.cam_lidar_page.workers.values()})
        for camera, selected in ((self.camera, self.selected),
                                 (self.secondary_camera, self.secondary_selected),
                                 (getattr(self.cam_lidar_page, "camera", None),
                                  getattr(self.cam_lidar_page, "camera_selected", None))):
            if camera is not None and selected is not None:
                serials.add(selected["serial"])
        return serials

    def camera_capacity_available(self, serial):
        bound = serial in CAMERA_POSITIONS
        count = sum((s in CAMERA_POSITIONS) == bound for s in self.connected_camera_serials())
        return count < (MAX_CAMERA_STREAMS if bound else MAX_UNBOUND_STREAMS)

    def _sync_unbound_previews(self):
        if self.sdk is None or self._closing:
            return
        paused = getattr(self, "_unbound_preview_paused", set())
        for serial in sorted({d['serial'] for d in self.cameras} - set(CAMERA_POSITIONS))[:MAX_UNBOUND_STREAMS]:
            if serial not in paused and serial not in self.connected_camera_serials():
                self.start_preview_camera(serial)

    def start_preview_camera(self, serial):
        if self._closing:
            return
        if serial in self.connected_camera_serials():
            self.set_status(f"相机 {serial} 已连接或正在关闭")
            return
        if not self.camera_capacity_available(serial):
            self.set_status("对应相机预览位置已满，请先断开一路")
            return
        try:
            selected = select_camera(self.cameras, serial)
        except RuntimeError as exc:
            self.set_status(f"未检测到相机 {serial}：{exc}")
            return
        worker = PreviewCameraWorker(self.sdk, selected, self)
        self.preview_workers[serial] = worker
        worker.stream_started.connect(
            lambda emitted_serial, source=worker: self._on_preview_started(source, emitted_serial))
        worker.stream_error.connect(
            lambda emitted_serial, message, source=worker:
            self._on_preview_error(source, emitted_serial, message))
        worker.finished.connect(lambda source=worker: self._on_preview_finished(source))
        worker.start()
        self.set_status(f"正在连接相机 {serial}")
        self.update_controls()

    def stop_preview_camera(self, serial):
        worker = self.preview_workers.pop(serial, None)
        if worker is None:
            return True
        self._stopping_preview_workers[serial] = worker
        worker.request_stop()
        self.overview_page.clear_camera_frame(serial)
        self.update_controls()
        return True

    def _on_preview_started(self, worker, serial):
        if self.preview_workers.get(serial) is worker:
            self.set_status(f"已连接相机 {serial}")
            self.update_controls()

    def _on_preview_error(self, worker, serial, message):
        if self.preview_workers.get(serial) is worker:
            if serial not in CAMERA_POSITIONS:
                self._unbound_preview_paused = getattr(self, "_unbound_preview_paused", set()) | {serial}
            self.set_status(f"相机 {serial} 连接失败：{message}")

    def _on_preview_finished(self, worker):
        serial = worker.serial
        if self.preview_workers.get(serial) is worker:
            del self.preview_workers[serial]
        if self._stopping_preview_workers.get(serial) is worker:
            del self._stopping_preview_workers[serial]
        if serial not in self.connected_camera_serials():
            self.overview_page.clear_camera_frame(serial)
        worker.deleteLater()
        if self._pending_primary_serial == serial:
            self._pending_primary_serial = None
            if (self.camera is None and not self._closing and
                    self.camera_combo.currentData() == serial):
                self.connect_camera()
        if self._pending_secondary_serial == serial:
            self._pending_secondary_serial = None
            if not self._closing and self.secondary_camera_combo.currentData() == serial:
                self.enable_dual_preview(serial)
        self.update_controls()

    def stop_all_preview_cameras(self):
        for serial in list(self.preview_workers):
            self.stop_preview_camera(serial)
        for worker in list(self._stopping_preview_workers.values()):
            worker.request_stop()

    def toggle_overview_camera(self, serial):
        if not serial:
            return
        calibration = self.cam_lidar_page
        if serial in calibration.stopping_cameras or any(w.serial == serial for w in calibration.workers.values()):
            if calibration.has_running_processes():
                self.set_status("联合标定任务占用中，请在该页停止任务")
            else:
                calibration.disconnect_cameras()
            return
        if serial not in CAMERA_POSITIONS:
            paused = getattr(self, "_unbound_preview_paused", set())
            if serial in self.connected_camera_serials():
                self._unbound_preview_paused = paused | {serial}
            else:
                self._unbound_preview_paused = paused - {serial}
                self.start_preview_camera(serial)
                return
        if serial in self.preview_workers:
            self.stop_preview_camera(serial)
            self.set_status(f"正在断开相机 {serial}")
        elif serial in self._stopping_preview_workers:
            self.set_status(f"相机 {serial} 正在关闭")
        elif (calibration.camera is not None and calibration.camera_selected is not None
                and calibration.camera_selected["serial"] == serial):
            calibration.disconnect_camera()
            self.set_status(f"已断开相机 {serial}")
        elif self.secondary_selected is not None and self.secondary_selected["serial"] == serial:
            self.disable_dual_preview()
            self.set_status(f"已断开相机 {serial}")
        elif self.selected is not None and self.selected["serial"] == serial:
            self.disconnect_primary_camera()
            self.set_status(f"已断开相机 {serial}")
        elif self.camera is None:
            index = self.camera_combo.findData(serial)
            if index < 0:
                self.refresh_cameras()
                index = self.camera_combo.findData(serial)
            if index < 0:
                self.set_status(f"未检测到相机 {serial}")
                return
            self.camera_combo.setCurrentIndex(index)
            self.connect_camera()
        elif self.secondary_camera is None:
            self.enable_dual_preview(serial=serial)
        else:
            self.start_preview_camera(serial)
        self.update_controls()

    def _refresh_primary_camera_controls(self):
        self.gain_min,self.gain_max,actual = self.camera.gain()
        self.last_gain_requested = None
        self.setting_gain_slider = True
        self.gain_slider.setRange(0,max(1,round((self.gain_max-self.gain_min)*10)))
        self.gain_spin.setRange(self.gain_min,self.gain_max)
        self.setting_gain_slider = False
        self.update_gain_display(actual)

    def _new_capture_worker(self, selected, preview_fps=None):
        worker = CameraWorker(self.sdk, selected, self, preview_fps=preview_fps)
        worker.stream_started.connect(lambda _serial, source=worker: self._on_capture_started(source))
        worker.stream_error.connect(
            lambda serial, message, source=worker: self._on_capture_error(source, serial, message))
        worker.gain_changed.connect(
            lambda serial, requested, actual, preserve, source=worker:
            self._on_capture_gain(source, requested, actual, preserve))
        worker.finished.connect(lambda source=worker: self._on_capture_finished(source))
        return worker

    def _on_capture_started(self, worker):
        if not worker.active:
            return
        if self.camera is worker:
            self._refresh_primary_camera_controls()
        elif self.secondary_camera is worker:
            self.secondary_gain_min,self.secondary_gain_max,actual = worker.gain()
            self.setting_secondary_gain = True
            self.secondary_gain_slider.setRange(0,max(1,round((self.secondary_gain_max-self.secondary_gain_min)*10)))
            self.secondary_gain_spin.setRange(self.secondary_gain_min,self.secondary_gain_max)
            self.setting_secondary_gain = False
            self.update_secondary_gain_display(actual)
        else:
            return
        self.sync_debug_timer()
        self.set_status(f"已连接 {worker.selected['model']} / {worker.serial}")
        self.update_controls()

    def _on_capture_error(self, worker, serial, message):
        if worker in (self.camera, self.secondary_camera) or self._stopping_preview_workers.get(serial) is worker:
            self.set_status(f"相机 {serial}：{message}")

    def _on_capture_gain(self, worker, requested, actual, preserve):
        if self.camera is worker:
            self.update_gain_display(actual, preserve_input=preserve)
        elif self.secondary_camera is worker:
            self.update_secondary_gain_display(actual,preserve)
        else:
            return
        if preserve and abs(actual - requested) >= 0.005:
            self.set_status(f"请求增益 {requested:.2f}，相机实际回读 {actual:.4f}；设备可能使用离散增益档位")

    def _retire_camera(self, worker):
        if worker is None:
            return
        self._stopping_preview_workers[worker.serial] = worker
        worker.request_stop()
        self.overview_page.clear_camera_frame(worker.serial)

    def _on_capture_finished(self, worker):
        if self.camera is worker:
            self.disconnect_primary_camera()
        elif self.secondary_camera is worker:
            self.disable_dual_preview()
        if self._stopping_preview_workers.get(worker.serial) is worker:
            self._stopping_preview_workers.pop(worker.serial)
        if worker.serial not in self.connected_camera_serials():
            self.overview_page.clear_camera_frame(worker.serial)
        worker.deleteLater()
        self.update_controls()

    def connect_camera(self):
        serial = self.camera_combo.currentData()
        if self.sdk is None or not serial or self._closing:
            self.set_status("请先选择相机")
            return
        if self.camera is None and serial in self.preview_workers:
            # Explicit debug connection takes ownership only after the overview
            # worker has released its SDK handle. Bulk startup never calls here.
            self._pending_primary_serial = serial
            self.stop_preview_camera(serial)
            self.set_status(f"正在释放总览预览，随后连接相机调试：{serial}")
            return
        if self.camera is not None or serial in self.connected_camera_serials() or not self.camera_capacity_available(serial):
            self.set_status(f"相机 {serial} 已连接或正在释放，或对应采集位置已满")
            return
        try:
            self.selected = select_camera(self.cameras, serial)
            self.camera = self._new_capture_worker(self.selected,DUAL_PREVIEW_FPS if self.secondary_camera else None)
            if self.secondary_camera:
                self.secondary_camera.request_preview_rate(DUAL_PREVIEW_FPS)
            self._current_snapshot = None
            self.camera.start()
            self.set_status(f"正在连接相机 {serial}")
            self.update_directory_label()
        except (RuntimeError, OSError, ValueError, KeyError) as exc:
            self.disconnect_primary_camera()
            self.set_status(f"连接失败：{exc}")
        self.update_controls()

    def disconnect_primary_camera(self):
        self._pending_primary_serial = None
        worker,self.camera = self.camera,None
        self.selected = None
        self._retire_camera(worker)
        self._current_snapshot = None
        self.current_frame = self.current_frame_info = self.current_frame_host_ns = None
        self.video_label.clear()
        self.video_label.setText("等待左路相机画面")
        self.gain_label.setText("未连接")
        self.last_gain_requested = None
        self.intrinsics = self.intrinsics_path = None
        if worker is not None and self.secondary_camera:
            self.secondary_camera.request_preview_rate(None)
        self.sync_debug_timer()
        self.update_directory_label()
        self.update_controls()

    def disconnect_camera(self):
        """Release both debug lanes for global stop/shutdown."""
        self.disconnect_primary_camera()
        self.disable_dual_preview()

    def toggle_secondary_camera(self):
        if self.secondary_camera is not None:
            self.disable_dual_preview()
        else:
            self.enable_dual_preview()

    def update_debug_titles(self):
        if not hasattr(self,"primary_video_title"):
            return
        for label,role,selection in ((self.primary_video_title,"左路",self.selected),
                                     (self.secondary_video_title,"右路",self.secondary_selected)):
            label.setText(role+" · "+(CAMERA_POSITIONS.get(selection["serial"],"未绑定") if selection else "未连接"))
            label.setToolTip(f"{selection['model']} · {selection['serial']} · {selection.get('ip','')}" if selection else "")

    def sync_debug_timer(self):
        if self.camera is not None or self.secondary_camera is not None:
            self.timer.start(33 if self.camera is not None and self.secondary_camera is not None else 50)
        else:
            self.timer.stop()

    def enable_dual_preview(self, serial=None):
        """Open the explicitly selected right lane, including without a left camera."""
        serial = serial or self.secondary_camera_combo.currentData()
        if self.sdk is None or not serial or self._closing or self.secondary_camera is not None:
            return
        if serial == (self.selected or {}).get("serial") or serial == self._pending_primary_serial:
            self.set_status("同一台相机不能同时用于左路和右路，请选择另一台")
            return
        index = self.secondary_camera_combo.findData(serial)
        if index >= 0:self.secondary_camera_combo.setCurrentIndex(index)
        if serial in self.preview_workers:
            self._pending_secondary_serial = serial
            self.stop_preview_camera(serial)
            self.set_status(f"正在释放总览预览，随后连接右路：{serial}")
            return
        if serial in self.connected_camera_serials():
            self.set_status(f"相机 {serial} 已被占用或正在释放")
            return
        if not self.camera_capacity_available(serial):
            self.set_status("对应相机预览位置已满，请先断开一路")
            return
        try:
            selected = select_camera(self.cameras,serial)
            self.secondary_camera = self._new_capture_worker(selected,DUAL_PREVIEW_FPS if self.camera else None)
            self.secondary_selected = selected
            self._secondary_snapshot = None
            self.secondary_frame = self.secondary_frame_info = self.secondary_frame_host_ns = None
            if self.camera:self.camera.request_preview_rate(DUAL_PREVIEW_FPS)
            self.secondary_camera.start()
            self.sync_debug_timer()
            self.set_status(f"正在连接右路相机 {serial}")
        except (RuntimeError,OSError,ValueError) as exc:
            self.disable_dual_preview()
            self.set_status(f"右路相机无法打开：{exc}")
        self.update_controls()

    def disable_dual_preview(self, restart_primary=True):
        self._pending_secondary_serial = None
        worker,self.secondary_camera = self.secondary_camera,None
        self.secondary_selected = None
        self._retire_camera(worker)
        self._secondary_snapshot = None
        self.secondary_frame = self.secondary_frame_info = self.secondary_frame_host_ns = None
        self.secondary_video_label.clear()
        self.secondary_video_label.setText("等待右路相机画面")
        self.secondary_gain_actual.setText("未连接")
        if self.camera and restart_primary:self.camera.request_preview_rate(None)
        self.sync_debug_timer()
        self.update_directory_label()
        self.update_controls()

    def update_secondary_gain_display(self, value, preserve_input=False):
        self.setting_secondary_gain = True
        self.secondary_gain_slider.setValue(round((value-self.secondary_gain_min)*10))
        if not preserve_input:self.secondary_gain_spin.setValue(value)
        self.secondary_gain_actual.setText(f"相机实际 {value:.4f}")
        self.setting_secondary_gain = False

    def set_secondary_gain(self, value):
        if not self.setting_secondary_gain and self.secondary_camera is not None and self.secondary_camera.active:
            self.secondary_camera.request_gain(value,preserve_input=True)

    def set_secondary_gain_slider(self, position):
        if not self.setting_secondary_gain and self.secondary_camera is not None and self.secondary_camera.active:
            value = min(self.secondary_gain_max,self.secondary_gain_min+position/10.)
            self.secondary_camera.request_gain(value)

    def apply_secondary_gain_input(self):
        self.secondary_gain_spin.interpretText()
        self.set_secondary_gain(self.secondary_gain_spin.value())

    def update_gain_display(self, value, preserve_input=False):
        self.setting_gain_slider = True
        self.gain_slider.setValue(round((value - self.gain_min) * 10))
        if not preserve_input:
            self.gain_spin.setValue(value)
        self.gain_label.setText(f"相机实际 {value:.4f}")
        self.setting_gain_slider = False

    def set_gain(self, position):
        if self.setting_gain_slider or self.camera is None:
            return
        requested = min(self.gain_max, self.gain_min + position / 10.0)
        self.write_gain(requested)

    def set_gain_value(self, value):
        if not self.setting_gain_slider and self.camera is not None:
            self.write_gain(value, preserve_input=True)

    def apply_gain_input(self):
        if self.camera is None:
            return
        self.setting_gain_slider = True
        self.gain_spin.interpretText()
        self.setting_gain_slider = False
        requested = self.gain_spin.value()
        if self.last_gain_requested is None or abs(requested - self.last_gain_requested) > 1e-6:
            self.write_gain(requested, preserve_input=True)

    def write_gain(self, requested, preserve_input=False):
        if self.camera is not None and self.camera.active:
            self.last_gain_requested = requested
            self.camera.request_gain(requested, preserve_input)

    def update_frame(self):
        summaries = []
        for worker,selected,label,snapshot_name,frame_name,info_name,time_name,role in (
            (self.camera,self.selected,self.video_label,"_current_snapshot","current_frame","current_frame_info","current_frame_host_ns","左路"),
            (self.secondary_camera,self.secondary_selected,self.secondary_video_label,"_secondary_snapshot","secondary_frame","secondary_frame_info","secondary_frame_host_ns","右路")):
            if worker is None or selected is None:
                continue
            shot = worker.latest_frame()
            if (shot is not None and shot.generation==worker.generation and shot.serial==selected["serial"]
                    and shot is not getattr(self,snapshot_name)):
                setattr(self,snapshot_name,shot)
                setattr(self,frame_name,shot.image)
                setattr(self,info_name,shot.info)
                setattr(self,time_name,shot.host_unix_ns)
            if (shot is not None and shot.generation == worker.generation
                    and shot.serial == selected['serial'] and label.isVisible()):
                self.display_debug_detection(label, shot)
            stats = worker.stats()
            summaries.append(f"{role} 完整 {stats['frames']-stats['incomplete']}/{stats['frames']}，丢包 {stats['lost_packets']}，未取到帧 {stats['read_errors']}")
        text = "取帧质量："+" | ".join(summaries) if summaries else "取帧质量：尚未取帧"
        self.stream_quality_label.setText(text)
        self.stream_quality_label.setToolTip(text)

    def display_debug_detection(self, label, shot):
        page = self.overview_page
        bridge = page._perception_bridge
        enabled = page.perception_toggle.isChecked() and self.detection_debug.overlay.isChecked()
        camera = CAMERA_POSITIONS.get(shot.serial)
        value = bridge.latest(camera, shot) if enabled and bridge and camera else None
        image = shot.image
        if value:
            result, image = value
            config = result.get('inference_config', {})
            note = (f"检测 {result.get('display_fps', 0):.1f}FPS · "
                    f"{max(0, time.monotonic()-result['received_monotonic'])*1000:.0f}ms · "
                    f"{len(result['detections'])} 个目标 · 尺寸 {config.get('imgsz', '—')}")
            label.set_detections(result['detections'], (result['width'], result['height']),
                                 page.distance_toggle.isChecked(), note)
            key = ('detection', result['request_id'], label.width(), label.height())
        else:
            note = ('等待识别结果' if camera else '该相机不属于cam1–10检测范围') if enabled else ''
            label.set_detections(note=note)
            key = ('raw', shot.key, label.width(), label.height())
        if label.presentation_key != key:
            self.display_frame(label, image)
            label.presentation_key = key

    @staticmethod
    def display_frame(label, display):
        rgb = cv2.cvtColor(display, cv2.COLOR_BGR2RGB)
        height, width = rgb.shape[:2]
        qimage = QImage(rgb.data, width, height, rgb.strides[0], QImage.Format_RGB888).copy()
        label.setPixmap(QPixmap.fromImage(qimage).scaled(
            label.contentsRect().size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

    def set_output_dir(self, path):
        folder = Path(path).expanduser().resolve()
        folder.mkdir(parents=True, exist_ok=True)
        self.output_dir = folder
        self.update_directory_label()
        self.update_controls()

    def update_directory_label(self):
        self.folder_label.setText(f"普通调试图片：{self.output_dir / 'debug_preview'}" if self.output_dir else "图片目录：未选择")
        self.folder_label.setToolTip(self.folder_label.text())

    def debug_capture_directory(self, selected):
        serial = selected["serial"]
        if not serial or Path(serial).name != serial or serial in (".", ".."):
            raise ValueError("相机序列号不能用作保存目录")
        name = CAMERA_POSITIONS.get(selected["serial"],"unbound")
        return self.output_dir / "debug_preview" / f"{name}_{selected['serial']}"

    def camera_position(self, serial):
        return camera_position(serial)

    def matching_intrinsics_path(self, selected):
        if (self.selected is not None and selected["serial"] == self.selected["serial"]
                and self.intrinsics is not None and self.intrinsics_path):
            return self.intrinsics_path
        camera = (self.secondary_camera if self.secondary_selected is not None
                  and selected["serial"] == self.secondary_selected["serial"] else None)
        settings = camera.settings() if camera is not None else None
        candidates = find_intrinsics_files(selected, settings, self.output_dir)
        recommended = next((path for path, _ in candidates if "calibration_recommended" in str(path)), None)
        return recommended or (candidates[0][0] if candidates else None)

    def choose_folder(self):
        start = str(capture_root(self.output_dir) if self.output_dir else Path.home() / "桌面")
        name = QFileDialog.getExistingDirectory(
            self, "选择普通调试图片保存目录", start,
            options=QFileDialog.ShowDirsOnly | QFileDialog.DontUseNativeDialog)
        if name:
            try:
                self.set_output_dir(name)
                self.set_status(f"已选择图片目录：{name}")
            except OSError as exc:
                self.set_status(f"文件夹不可用：{exc}")

    def save_frame(self, lane=None):
        if self.output_dir is None:
            self.set_status("请先选择普通图片保存文件夹")
            return
        owners = [(self.camera,self.selected,"left"),(self.secondary_camera,self.secondary_selected,"right")]
        chosen = [owners[lane]] if lane in (0,1) else [o for o in owners if o[0] is not None]
        created = []
        try:
            if not chosen:raise RuntimeError("请先连接左路或右路相机")
            captures = []
            for worker,selected,side in chosen:
                shot = worker.latest_frame() if worker else None
                if (worker is None or selected is None or not worker.active or shot is None or
                        shot.serial!=selected["serial"] or shot.generation!=worker.generation):
                    raise RuntimeError("所选相机没有当前连接的完整画面")
                if time.time_ns()-shot.host_unix_ns>1_000_000_000:
                    raise RuntimeError("所选相机画面不新鲜，请等待采集恢复")
                if shot.info.get("lost_packets",0):raise RuntimeError("所选相机画面不完整")
                captures.append((selected,side,shot))
            for selected,side,shot in captures:
                folder = self.debug_capture_directory(selected)
                folder.mkdir(parents=True,exist_ok=True)
                validate_capture_folder(folder,selected["model"],selected["serial"])
                image_path = next_frame_path(folder)
                created.append(image_path)
                if not cv2.imwrite(str(image_path),shot.image):raise RuntimeError(f"无法保存图像：{image_path}")
                gray = cv2.cvtColor(shot.image,cv2.COLOR_BGR2GRAY)
                metadata = dict(capture_app="mvs_gui_debug",capture_kind="ordinary_debug",debug_lane=side,
                    camera_model=selected["model"],camera_serial=selected["serial"],camera_ip=selected.get("ip"),
                    host_interface_ip=selected.get("host_interface_ip"),sdk_version=f"0x{self.sdk.MvCamera.MV_CC_GetSDKVersion():08x}",
                    settings=shot.settings,frame=shot.info,connection_generation=shot.generation,
                    image_stats=dict(mean=float(np.mean(gray)),min=int(gray.min()),max=int(gray.max())),
                    conversion="MVS RGB8 then OpenCV BGR8",capture_unix_ns=time.time_ns(),frame_host_unix_ns=shot.host_unix_ns)
                target = image_path.with_suffix(".json")
                created.append(target)
                target.write_text(json.dumps(metadata,ensure_ascii=False,indent=2),encoding="utf-8")
            self.set_status("已保存普通调试原图及JSON："+"、".join(str(p) for p in created if p.suffix==".png"))
        except (RuntimeError,OSError,ValueError,cv2.error) as exc:
            for target in reversed(created):target.unlink(missing_ok=True)
            self.set_status(f"保存失败：{exc}")

    def start_calibration(self):
        self.open_joint_calibration(1)

    def open_joint_calibration(self, step=0):
        self.show_page(PAGE_CAM_LIDAR)
        self.cam_lidar_page.tabs.setCurrentIndex(step)
        if self.selected is not None and step in (1, 2):
            serial = self.selected["serial"]
            ordered = list(self.cam_lidar_page.session.data["cameras"]) if self.cam_lidar_page.session else []
            if step == 1 and self.cam_lidar_page.session and serial in self.cam_lidar_page.session.data["cameras"].values():
                camera = next(c for c in ordered if self.cam_lidar_page.session.data["cameras"][c] == serial)
                self.cam_lidar_page.tasks.selectRow(ordered.index(camera))

    def set_intrinsics(self, path, selected=None, settings=None):
        path = Path(path).expanduser().resolve()
        model = selected["model"] if selected else None
        serial = selected["serial"] if selected else None
        size = ((int(settings["Width"]), int(settings["Height"])) if settings else None)
        intrinsics = read_intrinsics(path, model, serial, size)
        original_settings = intrinsics[0].get("camera_settings") or {}
        if settings:
            for key in ("OffsetX", "OffsetY", "BinningHorizontal", "BinningVertical",
                        "DecimationHorizontal", "DecimationVertical"):
                if key in original_settings and key in settings and int(original_settings[key]) != int(settings[key]):
                    raise RuntimeError(f"当前相机的 {key} 与内参标定时不一致")
        self.intrinsics = intrinsics
        self.intrinsics_path = path
        self.camera_intrinsics_paths[intrinsics[0]["camera_serial"]] = path
        self.update_controls()

    def open_stereo_dialog(self):
        self.open_joint_calibration(2)

    def closeEvent(self, event):
        if self.cam_lidar_page.has_running_processes():
            self.set_status("请先在联合标定中停止任务，等待文件和设备释放后再退出")
            event.ignore()
            return
        if self._shutdown_complete:
            event.accept()
            return
        running_intrinsics = self.calibration_process is not None and self.calibration_process.state() != QProcess.NotRunning
        running_stereo = (self.stereo_dialog is not None and self.stereo_dialog.process is not None
                          and self.stereo_dialog.process.state() != QProcess.NotRunning)
        running_cam_lidar = (
            hasattr(self, "cam_lidar_page") and
            self.cam_lidar_page.has_running_processes()
        )
        if not self._closing and (running_intrinsics or running_stereo):
            answer = QMessageBox.question(
                self, "标定仍在进行",
                "退出将中断正在进行的标定或采集任务，确定退出吗？")
            if answer != QMessageBox.Yes:
                event.ignore()
                return
        self._closing = True
        if self._camera_discovery is not None and self._camera_discovery.isRunning():
            event.ignore()
            self._close_retry_timer.start(50)
            return
        self.air_ground_page.shutdown()
        self.overview_page.shutdown_perception()
        self._sensor_start_timer.stop()
        self._sensor_start_queue.clear()
        self.stop_all_preview_cameras()
        self.disconnect_camera()
        self.cam_lidar_page.disconnect_camera()
        if (self._stopping_preview_workers or self.cam_lidar_page.stopping_cameras or
                self.overview_page._perception_stopping):
            event.ignore()
            self._close_retry_timer.start(50)
            return
        if running_intrinsics:
            self.calibration_process.terminate()
            self.calibration_process.waitForFinished(2000)
        if running_stereo:
            self.stereo_dialog.process.terminate()
            self.stereo_dialog.process.waitForFinished(2000)
        if (self.radar_reacquire_process is not None and
                self.radar_reacquire_process.state() != QProcess.NotRunning):
            self.radar_reacquire_process.terminate()
            self.radar_reacquire_process.waitForFinished(1000)
        self.stop_radar()
        self.stop_all_preview_cameras()
        self.disconnect_camera()
        if not getattr(self, '_lidar_shutdown_started', False):
            self._lidar_shutdown_started = True
            for page in self.lidar_pages.values():
                page.shutdown()
        if any(page.fusion_process.state() != QProcess.NotRunning for page in self.lidar_pages.values()):
            # Allow the bridge to publish stopped history and release ROS before
            # Qt destroys its owned QProcess; keep the event loop responsive.
            event.ignore()
            self._close_retry_timer.start(50)
            return
        if hasattr(self, "cam_lidar_page"):
            self.cam_lidar_page.shutdown()
        if self.sdk is not None:
            self.sdk.MvCamera.MV_CC_Finalize()
        self._shutdown_complete = True
        self._close_retry_timer.stop()
        event.accept()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--integrated-session", type=Path, help="集成系统自己的标定会话目录")
    parser.add_argument("--air-ground-replay", type=Path, help="打开双端离线录制")
    parser.add_argument("--air-ground-xsim", type=Path, help="读取现有 XSIM predictions.jsonl")
    parser.add_argument("--air-ground-bev", type=Path, help="读取具有 AT128 帧外参的 BEV result.json")
    parser.add_argument("--serial", help="initial camera serial number")
    parser.add_argument("--output-dir", type=Path, help="initial image folder; can be changed in GUI")
    parser.add_argument("--intrinsics", type=Path, help="initial intrinsics JSON; can be changed in GUI")
    parser.add_argument("--square-mm", type=float, default=50.0)
    parser.add_argument("--mvs-root", type=Path, default=DEFAULT_MVS)
    parser.add_argument("--radar-workspace", type=Path,
                        default=Path(__file__).resolve().parents[2] /
                        "drivers" / "ars548_nebula")
    parser.add_argument(
        "--radar-points", type=Path,
        default=Path(__file__).resolve().parents[2] / "data" / "radar" /
        "calibration" / "radar_calibration_points.csv")
    parser.add_argument(
        "--cam1-at128p-session", type=Path,
        help="旧入口参数；请在联合标定中使用“导入会话副本”")
    args = parser.parse_args()
    if args.square_mm <= 0:
        parser.error("--square-mm must be positive")
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps, True)
    app = QApplication(sys.argv[:1])
    apply_theme(app)
    app.setWindowIcon(lab_brand_icon())
    window = JointCalibrationWindow(args)
    window.showMaximized()
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())
