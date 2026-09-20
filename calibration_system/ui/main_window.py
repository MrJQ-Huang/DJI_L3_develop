#!/usr/bin/env python3
"""Hikrobot camera GUI for paired capture, calibration, and live board pose."""

import argparse
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from ctypes import c_bool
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
from PyQt5.QtCore import QProcess, QPointF, QRectF, Qt, QTimer
from PyQt5.QtGui import (QBrush, QColor, QFont, QImage, QKeySequence,
                         QPainter, QPen, QPixmap)
from PyQt5.QtWidgets import (QApplication, QCheckBox, QComboBox, QDoubleSpinBox,
                             QFileDialog, QHBoxLayout, QInputDialog,
                             QHeaderView, QLabel, QLineEdit, QMainWindow, QMessageBox,
                             QPlainTextEdit, QPushButton, QSizePolicy, QSlider,
                             QShortcut, QSpinBox, QStackedWidget, QTableWidget,
                             QTableWidgetItem, QVBoxLayout, QWidget)

from calibration_system.camera.intrinsic_calibration import object_grid
from calibration_system.camera.hikrobot_capture import (
    DEFAULT_MVS, camera_metadata, check, enumerate_cameras, grab_frame,
    load_sdk, select_camera)
from calibration_system.camera.stereo_dialog import StereoCalibrationDialog
from calibration_system.core.theme import apply_theme
from calibration_system.lidar.page import LidarPage
from calibration_system.radar.calibration import (
    POINT_FIELDS as RADAR_POINT_FIELDS, rigid_transform,
    rotation_to_quaternion, rotation_to_rpy)


WINDOW_TITLE = "空地感知联合调试系统"
CAMERA_POSITIONS = {"DB2189859": "cam1", "DB2189878": "cam2"}
DUAL_PREVIEW_FPS = 6.0
DUAL_PACKET_DELAY_US = 50.0
def _legacy_rigid_transform(source, target):
    """Return R, t for target = R @ source + t using paired Nx3 points."""
    source = np.asarray(source, dtype=np.float64)
    target = np.asarray(target, dtype=np.float64)
    source_center = source.mean(axis=0)
    target_center = target.mean(axis=0)
    source_zero = source - source_center
    target_zero = target - target_center
    if np.linalg.matrix_rank(source_zero) < 2 or np.linalg.matrix_rank(target_zero) < 2:
        raise RuntimeError("标定点接近共线；需要增加左右位置或不同高度位置")
    u, _singular, vt = np.linalg.svd(source_zero.T @ target_zero)
    rotation = vt.T @ u.T
    if np.linalg.det(rotation) < 0:
        vt[-1, :] *= -1
        rotation = vt.T @ u.T
    translation = target_center - rotation @ source_center
    return rotation, translation


def _legacy_rotation_to_rpy(rotation):
    """Return intrinsic XYZ roll/pitch/yaw radians for a rotation matrix."""
    pitch = np.arctan2(-rotation[2, 0], np.hypot(rotation[0, 0], rotation[1, 0]))
    if abs(np.cos(pitch)) > 1e-8:
        roll = np.arctan2(rotation[2, 1], rotation[2, 2])
        yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
    else:
        roll = np.arctan2(-rotation[1, 2], rotation[1, 1])
        yaw = 0.0
    return np.array([roll, pitch, yaw])


def _legacy_rotation_to_quaternion(rotation):
    """Return quaternion x, y, z, w for a proper rotation matrix."""
    trace = np.trace(rotation)
    if trace > 0:
        scale = np.sqrt(trace + 1.0) * 2
        qw = 0.25 * scale
        qx = (rotation[2, 1] - rotation[1, 2]) / scale
        qy = (rotation[0, 2] - rotation[2, 0]) / scale
        qz = (rotation[1, 0] - rotation[0, 1]) / scale
    else:
        index = int(np.argmax(np.diag(rotation)))
        if index == 0:
            scale = np.sqrt(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]) * 2
            qw = (rotation[2, 1] - rotation[1, 2]) / scale
            qx = 0.25 * scale
            qy = (rotation[0, 1] + rotation[1, 0]) / scale
            qz = (rotation[0, 2] + rotation[2, 0]) / scale
        elif index == 1:
            scale = np.sqrt(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]) * 2
            qw = (rotation[0, 2] - rotation[2, 0]) / scale
            qx = (rotation[0, 1] + rotation[1, 0]) / scale
            qy = 0.25 * scale
            qz = (rotation[1, 2] + rotation[2, 1]) / scale
        else:
            scale = np.sqrt(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]) * 2
            qw = (rotation[1, 0] - rotation[0, 1]) / scale
            qx = (rotation[0, 2] + rotation[2, 0]) / scale
            qy = (rotation[1, 2] + rotation[2, 1]) / scale
            qz = 0.25 * scale
    return np.array([qx, qy, qz, qw])


def frame_rate_state(camera, sdk):
    enabled = c_bool()
    check(camera.MV_CC_GetBoolValue("AcquisitionFrameRateEnable", enabled), "read frame rate mode")
    value = sdk.MVCC_FLOATVALUE()
    check(camera.MV_CC_GetFloatValue("AcquisitionFrameRate", value), "read frame rate")
    return bool(enabled.value), float(value.fCurValue)


def set_frame_rate_state(camera, enabled, fps):
    check(camera.MV_CC_SetBoolValue("AcquisitionFrameRateEnable", True), "enable frame rate control")
    check(camera.MV_CC_SetFloatValue("AcquisitionFrameRate", float(fps)), "set frame rate")
    check(camera.MV_CC_SetBoolValue("AcquisitionFrameRateEnable", bool(enabled)), "restore frame rate mode")


def configure_packet_pacing(camera, sdk):
    delay = sdk.MVCC_INTVALUE_EX()
    check(camera.MV_CC_GetIntValueEx("GevSCPD", delay), "read packet delay")
    frequency = sdk.MVCC_INTVALUE_EX()
    check(camera.MV_CC_GetIntValueEx("GevTimestampTickFrequency", frequency), "read camera clock rate")
    target = round(float(frequency.nCurValue) * DUAL_PACKET_DELAY_US / 1_000_000)
    target = max(int(delay.nMin), min(int(delay.nMax), target))
    check(camera.MV_CC_SetIntValueEx("GevSCPD", target), "pace GigE packets")
    return int(delay.nCurValue), target


def restore_packet_pacing(camera, original_ticks):
    check(camera.MV_CC_SetIntValueEx("GevSCPD", int(original_ticks)), "restore GigE packet delay")


def unique_camera_serials(cameras):
    return sorted({entry["serial"] for entry in cameras})


def camera_position(serial):
    position = CAMERA_POSITIONS.get(serial)
    if position is None:
        raise RuntimeError(f"相机 {serial} 尚未绑定 cam1/cam2 物理位置")
    return position


def capture_root(folder):
    """A selected camera folder and its parent share the same capture root."""
    if folder.name.startswith(tuple(f"cam{i}_parm_{kind}_" for i in (1, 2)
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
    paths = set()
    for root in roots:
        if root.is_dir():
            paths.update(path.resolve() for path in root.rglob("intrinsics.json"))
    if output_dir is not None:
        paths.update(path.resolve() for path in output_dir.glob("calibration_*/intrinsics.json"))
        if serial in CAMERA_POSITIONS:
            inside_dir = capture_directory(output_dir, serial, "inside")
            paths.update(path.resolve() for path in inside_dir.glob("calibration_*/intrinsics.json"))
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


def estimate_board_pose(image, K, D, square_mm):
    """Return detected corners, pose, board-center XYZ/range, and RMS."""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    found, corners = cv2.findChessboardCornersSB(gray, (9, 6))
    if not found:
        return None
    grid = object_grid(square_mm)
    success, rvec, tvec = cv2.solvePnP(grid, corners, K, D)
    if not success:
        return None
    R, _ = cv2.Rodrigues(rvec)
    center = (R @ np.array([[4 * square_mm], [2.5 * square_mm], [0.0]]) + tvec).reshape(3)
    projected, _ = cv2.projectPoints(grid, rvec, tvec, K, D)
    residual = projected.reshape(-1, 2) - corners.reshape(-1, 2)
    rms = float(np.sqrt(np.mean(np.sum(residual ** 2, axis=1))))
    return {"corners": corners, "rvec": rvec, "tvec": tvec,
            "center_mm": center, "range_mm": float(np.linalg.norm(center)), "rms_px": rms}


class RadarTopDownView(QWidget):
    """Compact top-down view of the tracked corner reflector."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.detection = None
        self.max_range_m = 20.0
        self.setMinimumSize(320, 360)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def set_detection(self, detection):
        self.detection = detection
        self.update()

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor("#f8fafc"))
        margin = 28.0
        area = QRectF(margin, margin, max(1.0, self.width() - 2 * margin),
                      max(1.0, self.height() - 2 * margin))
        origin = QPointF(area.center().x(), area.bottom())
        scale = min(area.height() / self.max_range_m,
                    area.width() / (2.0 * self.max_range_m))

        painter.setFont(QFont("Sans", 8))
        for distance in range(0, int(self.max_range_m) + 1, 5):
            y = origin.y() - distance * scale
            painter.setPen(QPen(QColor("#d0d5dd"), 1))
            painter.drawLine(QPointF(area.left(), y), QPointF(area.right(), y))
            painter.setPen(QColor("#667085"))
            painter.drawText(QPointF(area.left() + 3, y - 3), f"{distance} m")
        for lateral in range(-int(self.max_range_m), int(self.max_range_m) + 1, 5):
            x = origin.x() - lateral * scale
            painter.setPen(QPen(QColor("#eaecf0"), 1))
            painter.drawLine(QPointF(x, area.top()), QPointF(x, area.bottom()))

        painter.setPen(QPen(QColor("#175cd3"), 2))
        painter.setBrush(QBrush(QColor("#175cd3")))
        painter.drawEllipse(origin, 4, 4)
        painter.drawText(QPointF(origin.x() + 7, origin.y() - 5), "ARS548")

        if not self.detection or not self.detection.get("detected"):
            painter.setPen(QColor("#667085"))
            painter.setFont(QFont("Sans", 11))
            painter.drawText(area, Qt.AlignCenter, "等待角反检测")
            return

        target = QPointF(origin.x() - self.detection["y"] * scale,
                         origin.y() - self.detection["x"] * scale)
        painter.setPen(QPen(QColor("#f79009"), 2))
        painter.drawLine(origin, target)
        painter.setPen(QPen(QColor("#ffffff"), 2))
        painter.setBrush(QBrush(QColor("#d92d20")))
        painter.drawEllipse(target, 8, 8)


class RadarPage(QWidget):
    """Full-page radar controls and status."""

    def __init__(self, parent=None):
        super().__init__(parent)
        layout = QVBoxLayout(self)
        title = QLabel("ARS548 毫米波雷达调试")
        title.setStyleSheet("font-size: 20px; font-weight: 600; padding: 4px 0")
        layout.addWidget(title)
        controls = QHBoxLayout()
        self.connect_button = QPushButton("连接雷达显示")
        controls.addWidget(self.connect_button)
        controls.addWidget(QLabel("距离提示(m，0=自动)"))
        self.expected_range = QDoubleSpinBox()
        self.expected_range.setRange(0.0, 20.0)
        self.expected_range.setDecimals(1)
        self.expected_range.setValue(0.0)
        controls.addWidget(self.expected_range)
        controls.addWidget(QLabel("±"))
        self.range_tolerance = QDoubleSpinBox()
        self.range_tolerance.setRange(0.2, 10.0)
        self.range_tolerance.setDecimals(1)
        self.range_tolerance.setValue(1.5)
        controls.addWidget(self.range_tolerance)
        self.reacquire_button = QPushButton("重新捕获角反")
        self.reacquire_button.setToolTip("角反移动并停稳后点击；清空旧样本并在下一帧重新选择目标")
        controls.addWidget(self.reacquire_button)
        self.session_label = QLabel("点位文件：未设置")
        self.session_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        controls.addWidget(self.session_label, 1)
        self.choose_session_button = QPushButton("选择/新建点位文件")
        controls.addWidget(self.choose_session_button)
        layout.addLayout(controls)

        live_row = QHBoxLayout()
        self.view = RadarTopDownView()
        live_row.addWidget(self.view, 3)
        acquisition = QWidget()
        form = QVBoxLayout(acquisition)
        form.addWidget(QLabel("点位信息与参考坐标"))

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
        row = QHBoxLayout()
        for axis in "XYZ":
            row.addWidget(QLabel(f"{axis} (m)"))
            spin = QDoubleSpinBox()
            spin.setRange(-1000.0, 1000.0)
            spin.setDecimals(4)
            spin.setSingleStep(0.05)
            row.addWidget(spin)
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
        self.values.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.values.setWordWrap(True)
        form.addWidget(self.values)
        self.point_count = QLabel("已记录 0 个点位")
        form.addWidget(self.point_count)
        form.addStretch(1)
        live_row.addWidget(acquisition, 2)
        layout.addLayout(live_row, 3)

        table_controls = QHBoxLayout()
        table_controls.addWidget(QLabel("点位数据集"))
        self.delete_button = QPushButton("删除选中")
        table_controls.addWidget(self.delete_button)
        self.update_reference_button = QPushButton("更新选中参考坐标")
        self.update_reference_button.setToolTip(
            "使用右上方当前参考系和 XYZ，更新表格选中点；不重新采集雷达数据")
        table_controls.addWidget(self.update_reference_button)
        self.solve_button = QPushButton("计算并导出外参")
        table_controls.addWidget(self.solve_button)
        table_controls.addStretch(1)
        layout.addLayout(table_controls)

        columns = ("编号", "用途", "建议位置", "参考X", "参考Y", "参考Z",
                   "雷达X", "雷达Y", "雷达Z", "距离", "方位", "俯仰",
                   "RCS", "PPV", "σ距离", "残差")
        self.table = QTableWidget(0, len(columns))
        self.table.setHorizontalHeaderLabels(columns)
        self.table.setSelectionBehavior(QTableWidget.SelectRows)
        self.table.setSelectionMode(QTableWidget.SingleSelection)
        self.table.setEditTriggers(QTableWidget.DoubleClicked | QTableWidget.EditKeyPressed)
        self.table.setToolTip("双击参考X、参考Y或参考Z可直接修改；雷达实测字段保持只读")
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
        self.table.horizontalHeader().setStretchLastSection(True)
        layout.addWidget(self.table, 2)

        self.result = QPlainTextEdit()
        self.result.setReadOnly(True)
        self.result.setMaximumHeight(120)
        self.result.setPlaceholderText("至少采集 3 个非共线标定点后可求解；建议使用 8-12 个标定点和 3-4 个留出验证点。")
        layout.addWidget(self.result)


class JointCalibrationWindow(QMainWindow):
    def __init__(self, args):
        super().__init__()
        self.args = args
        self.sdk = None
        self.camera = None
        self.secondary_camera = None
        self.cameras = []
        self.selected = None
        self.secondary_selected = None
        self.trigger_original = None
        self.secondary_trigger_original = None
        self.primary_rate_before_dual = None
        self.secondary_rate_before_dual = None
        self.primary_packet_delay_before_dual = None
        self.secondary_packet_delay_before_dual = None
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
        self.calibration_process = None
        self.calibration_output = None
        self.stereo_dialog = None
        self.radar_probe_process = None
        self.radar_driver_process = None
        self.radar_process = None
        self.radar_stopping = False
        self.radar_reacquire_process = None
        self.radar_buffer = ""
        self.radar_detection = None
        self.radar_samples = deque(maxlen=300)
        self.radar_records = []
        self.updating_radar_table = False
        self.pose_executor = ThreadPoolExecutor(max_workers=1)
        self.pose_future = None
        self.pose_visualization = None
        self.setting_gain_slider = False
        self.gain_min = 0.0
        self.gain_max = 1.0
        self.last_gain_requested = None
        self.timer = QTimer(self)
        self.timer.setInterval(50)
        self.timer.timeout.connect(self.update_frame)

        self.setWindowTitle(WINDOW_TITLE)
        self.setWindowFlag(Qt.WindowMaximizeButtonHint, True)
        self.resize(1400, 900)
        QShortcut(QKeySequence(Qt.Key_F11), self, activated=self.toggle_fullscreen)
        QShortcut(QKeySequence(Qt.Key_Escape), self, activated=self.leave_fullscreen)
        root = QWidget(self)
        root.setObjectName("cameraPage")
        layout = QVBoxLayout(root)
        layout.setContentsMargins(20, 20, 20, 20)
        layout.setSpacing(10)

        camera_row = QHBoxLayout()
        camera_row.addWidget(QLabel("相机"))
        self.camera_combo = QComboBox()
        camera_row.addWidget(self.camera_combo, 1)
        self.refresh_button = QPushButton("刷新设备")
        self.refresh_button.clicked.connect(self.refresh_cameras)
        camera_row.addWidget(self.refresh_button)
        self.connect_button = QPushButton("连接相机")
        self.connect_button.clicked.connect(self.toggle_camera)
        camera_row.addWidget(self.connect_button)
        layout.addLayout(camera_row)

        folder_row = QHBoxLayout()
        self.folder_label = QLabel("图片目录：未选择")
        self.folder_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        folder_row.addWidget(self.folder_label, 1)
        self.folder_button = QPushButton("选择图片文件夹")
        self.folder_button.clicked.connect(self.choose_folder)
        folder_row.addWidget(self.folder_button)
        self.save_button = QPushButton("保存图片 + JSON")
        self.save_button.clicked.connect(self.save_frame)
        folder_row.addWidget(self.save_button)
        QShortcut(QKeySequence(Qt.Key_Space), self, activated=self.save_frame)
        layout.addLayout(folder_row)

        pair_row = QHBoxLayout()
        self.pair_toggle = QCheckBox("外参配对采集")
        pair_row.addWidget(self.pair_toggle)
        self.pair_toggle.toggled.connect(self.on_pair_toggled)
        pair_row.addWidget(QLabel("组号"))
        self.pair_spin = QSpinBox()
        self.pair_spin.setRange(1, 999999)
        self.pair_spin.setEnabled(False)
        self.pair_toggle.toggled.connect(self.pair_spin.setEnabled)
        pair_row.addWidget(self.pair_spin)
        next_pair = QPushButton("下一组")
        next_pair.clicked.connect(lambda: self.pair_spin.setValue(self.pair_spin.value() + 1))
        pair_row.addWidget(next_pair)
        pair_hint = QLabel("两台相机时左右预览、空格保存一组；固定棋盘后拍摄，再点“下一组”")
        pair_row.addWidget(pair_hint, 1)
        self.stereo_button = QPushButton("双相机棋盘格外参…")
        self.stereo_button.clicked.connect(self.open_stereo_dialog)
        pair_row.addWidget(self.stereo_button)
        layout.addLayout(pair_row)

        calibration_row = QHBoxLayout()
        calibration_row.addWidget(QLabel("棋盘格距 (mm)"))
        self.square_spin = QDoubleSpinBox()
        self.square_spin.setRange(0.01, 1000.0)
        self.square_spin.setDecimals(3)
        self.square_spin.setValue(args.square_mm)
        calibration_row.addWidget(self.square_spin)
        self.calibrate_button = QPushButton("一键生成内参")
        self.calibrate_button.clicked.connect(self.start_calibration)
        calibration_row.addWidget(self.calibrate_button)
        calibration_row.addWidget(QLabel("内参文件"))
        self.intrinsics_label = QLineEdit()
        self.intrinsics_label.setReadOnly(True)
        self.intrinsics_label.setPlaceholderText("连接相机后自动查找 intrinsics.json")
        calibration_row.addWidget(self.intrinsics_label, 1)
        self.find_intrinsics_button = QPushButton("查找已有内参")
        self.find_intrinsics_button.clicked.connect(self.choose_found_intrinsics)
        calibration_row.addWidget(self.find_intrinsics_button)
        self.intrinsics_button = QPushButton("浏览内参文件…")
        self.intrinsics_button.clicked.connect(self.choose_intrinsics)
        calibration_row.addWidget(self.intrinsics_button)
        self.pose_toggle = QCheckBox("实时位姿")
        self.pose_toggle.setEnabled(False)
        self.pose_toggle.toggled.connect(self.on_pose_toggled)
        calibration_row.addWidget(self.pose_toggle)
        layout.addLayout(calibration_row)

        gain_row = QHBoxLayout()
        gain_row.addWidget(QLabel("增益"))
        self.gain_slider = QSlider(Qt.Horizontal)
        self.gain_slider.setEnabled(False)
        self.gain_slider.valueChanged.connect(self.set_gain)
        gain_row.addWidget(self.gain_slider, 1)
        gain_row.addWidget(QLabel("输入"))
        self.gain_spin = QDoubleSpinBox()
        self.gain_spin.setDecimals(2)
        self.gain_spin.setSingleStep(0.1)
        self.gain_spin.setKeyboardTracking(False)
        self.gain_spin.setEnabled(False)
        self.gain_spin.valueChanged.connect(self.set_gain_value)
        gain_row.addWidget(self.gain_spin)
        self.apply_gain_button = QPushButton("应用增益")
        self.apply_gain_button.setEnabled(False)
        self.apply_gain_button.clicked.connect(self.apply_gain_input)
        gain_row.addWidget(self.apply_gain_button)
        self.gain_label = QLabel("未连接")
        self.gain_label.setToolTip("相机 SDK 读取的实际增益；设备可能只支持离散档位")
        gain_row.addWidget(self.gain_label)
        self.secondary_gain_label = QLabel("相机 2 增益")
        self.secondary_gain_spin = QDoubleSpinBox()
        self.secondary_gain_spin.setDecimals(2)
        self.secondary_gain_spin.setSingleStep(0.1)
        self.secondary_gain_spin.setKeyboardTracking(False)
        self.secondary_gain_spin.valueChanged.connect(self.set_secondary_gain)
        self.secondary_gain_actual = QLabel("")
        for widget in (self.secondary_gain_label, self.secondary_gain_spin, self.secondary_gain_actual):
            gain_row.addWidget(widget)
            widget.hide()
        layout.addLayout(gain_row)

        video_row = QHBoxLayout()
        primary_video = QVBoxLayout()
        self.primary_video_title = QLabel("")
        self.primary_video_title.setAlignment(Qt.AlignCenter)
        self.primary_video_title.hide()
        primary_video.addWidget(self.primary_video_title)
        self.video_label = QLabel("等待相机画面")
        self.video_label.setAlignment(Qt.AlignCenter)
        # Keep the preview responsive on 1366x768 laptops and scaled desktops.
        # The pixmap is already fitted to the current label size when rendered.
        self.video_label.setMinimumSize(320, 180)
        self.video_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.video_label.setStyleSheet("background: #17191c; color: #ddd")
        primary_video.addWidget(self.video_label, 1)
        video_row.addLayout(primary_video, 1)
        secondary_video = QVBoxLayout()
        self.secondary_video_title = QLabel("")
        self.secondary_video_title.setAlignment(Qt.AlignCenter)
        secondary_video.addWidget(self.secondary_video_title)
        self.secondary_video_label = QLabel("等待第二台相机画面")
        self.secondary_video_label.setAlignment(Qt.AlignCenter)
        self.secondary_video_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.secondary_video_label.setStyleSheet("background: #17191c; color: #ddd")
        secondary_video.addWidget(self.secondary_video_label, 1)
        self.secondary_video_panel = QWidget()
        self.secondary_video_panel.setLayout(secondary_video)
        self.secondary_video_panel.hide()
        video_row.addWidget(self.secondary_video_panel, 1)
        layout.addLayout(video_row, 1)
        self.stream_quality_label = QLabel("取帧质量：尚未取帧")
        layout.addWidget(self.stream_quality_label)
        self.pose_label = QLabel("位姿显示已关闭")
        layout.addWidget(self.pose_label)
        self.status_label = QLabel("就绪")
        layout.addWidget(self.status_label)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumHeight(110)
        layout.addWidget(self.log)
        shell = QWidget(self)
        shell.setObjectName("appShell")
        shell_layout = QHBoxLayout(shell)
        shell_layout.setContentsMargins(0, 0, 0, 0)
        shell_layout.setSpacing(0)

        sidebar = QWidget(shell)
        sidebar.setObjectName("sidebar")
        sidebar.setFixedWidth(230)
        navigation = QVBoxLayout(sidebar)
        navigation.setContentsMargins(18, 24, 18, 18)
        navigation.setSpacing(8)
        brand = QLabel("空地感知")
        brand.setObjectName("brandTitle")
        navigation.addWidget(brand)
        brand_subtitle = QLabel("联合标定与调试系统")
        brand_subtitle.setObjectName("brandSubtitle")
        navigation.addWidget(brand_subtitle)
        navigation.addSpacing(24)
        self.page_buttons = []
        for index, name in enumerate(("相机调试", "毫米波雷达调试", "激光雷达调试")):
            button = QPushButton(name)
            button.setObjectName("navButton")
            button.setCheckable(True)
            button.setMinimumHeight(38)
            button.clicked.connect(lambda _checked, page=index: self.show_page(page))
            navigation.addWidget(button)
            self.page_buttons.append(button)
        navigation.addStretch(1)
        system_label = QLabel("SYSTEM  /  v1.0")
        system_label.setObjectName("mutedText")
        navigation.addWidget(system_label)
        shell_layout.addWidget(sidebar)

        content = QWidget(shell)
        content_layout = QVBoxLayout(content)
        content_layout.setContentsMargins(24, 18, 24, 24)
        content_layout.setSpacing(12)
        header = QHBoxLayout()
        heading = QVBoxLayout()
        self.page_title = QLabel()
        self.page_title.setObjectName("pageTitle")
        self.page_subtitle = QLabel()
        self.page_subtitle.setObjectName("pageSubtitle")
        heading.addWidget(self.page_title)
        heading.addWidget(self.page_subtitle)
        header.addLayout(heading)
        header.addStretch(1)
        self.system_status = QLabel("系统就绪")
        self.system_status.setObjectName("statusBadge")
        header.addWidget(self.system_status)
        content_layout.addLayout(header)
        self.pages = QStackedWidget()
        self.pages.setObjectName("pageStack")
        self.pages.addWidget(root)
        self.radar_page = RadarPage(self)
        self.radar_page.session_label.setText(f"点位文件：{args.radar_points.expanduser()}")
        self.radar_page.session_label.setToolTip(str(args.radar_points.expanduser()))
        self.pages.addWidget(self.radar_page)
        self.lidar_page = LidarPage(self)
        self.pages.addWidget(self.lidar_page)
        content_layout.addWidget(self.pages, 1)
        shell_layout.addWidget(content, 1)
        self.setCentralWidget(shell)

        self.radar_page.connect_button.clicked.connect(self.toggle_radar)
        self.radar_page.reacquire_button.clicked.connect(self.reacquire_radar_target)
        self.radar_page.choose_session_button.clicked.connect(self.choose_radar_points_file)
        self.radar_page.record_button.clicked.connect(self.record_radar_point)
        self.radar_page.delete_button.clicked.connect(self.delete_radar_point)
        self.radar_page.update_reference_button.clicked.connect(
            self.update_selected_radar_reference)
        self.radar_page.table.itemChanged.connect(self.radar_table_item_changed)
        self.radar_page.solve_button.clicked.connect(self.solve_radar_extrinsic)
        self.load_radar_points()
        self.show_page(0)

        if args.output_dir:
            self.set_output_dir(args.output_dir)
        if args.intrinsics:
            self.set_intrinsics(args.intrinsics)
        try:
            self.sdk = load_sdk(args.mvs_root)
            check(self.sdk.MvCamera.MV_CC_Initialize(), "initialize MVS")
            self.refresh_cameras()
        except (RuntimeError, OSError) as exc:
            self.sdk = None
            self.set_status(f"相机 SDK 不可用：{exc}；仍可从现有照片计算内参")
        if args.serial and self.sdk:
            index = self.camera_combo.findData(args.serial)
            if index >= 0:
                self.camera_combo.setCurrentIndex(index)
                self.connect_camera()
        self.update_controls()
        QTimer.singleShot(0, lambda: self.start_radar(auto=True))

    def set_status(self, message):
        self.status_label.setText(message)
        self.system_status.setText(message if len(message) <= 24 else "运行中")
        self.log.appendPlainText(message)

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
        titles = ("相机标定与采集", "ARS548 毫米波雷达", "激光雷达")
        subtitles = (
            "海康相机连接、图像采集、内参与双目外参标定",
            "角反检测、参考点管理与雷达到联合坐标系外参求解",
            "禾赛 AT128 点云采集、预览与设备端进程控制",
        )
        self.page_title.setText(titles[index])
        self.page_subtitle.setText(subtitles[index])
        for page, button in enumerate(self.page_buttons):
            button.setChecked(page == index)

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
        self.radar_page.session_label.setText(f"点位文件：{selected}")
        self.radar_page.session_label.setToolTip(str(selected))
        self.radar_page.result.clear()
        self.load_radar_points()
        self.set_status(f"已切换点位文件：{selected}")

    def toggle_radar(self):
        running = any(process is not None and process.state() != QProcess.NotRunning
                      for process in (self.radar_probe_process, self.radar_driver_process,
                                      self.radar_process))
        if running:
            self.stop_radar()
        else:
            self.start_radar()

    def start_radar(self, auto=False):
        workspace = self.args.radar_workspace.expanduser().resolve()
        setup = workspace / "install" / "setup.bash"
        launcher = workspace / "scripts" / "start_calibration.sh"
        if not setup.is_file():
            self.set_status(f"Nebula 工作空间尚未构建：{setup}")
            return
        if not launcher.is_file():
            self.set_status(f"雷达启动脚本不存在：{launcher}")
            return
        if self.radar_probe_process is not None:
            return
        self.radar_probe_process = QProcess(self)
        self.radar_probe_process.setProperty("automatic", auto)
        self.radar_probe_process.setProcessChannelMode(QProcess.MergedChannels)
        self.radar_probe_process.finished.connect(self.radar_probe_finished)
        probe_command = (
            "for attempt in 1 2 3; do "
            "ping -c 1 -W 1 10.13.1.113 >/dev/null 2>&1 && exit 0; "
            "done; exit 1"
        )
        self.radar_probe_process.start("/bin/bash", ["-lc", probe_command])
        self.radar_page.connect_button.setEnabled(False)
        self.radar_page.connect_button.setText("检测雷达…")
        self.radar_page.values.setText("正在检测 ARS548 10.13.1.113…")

    def radar_probe_finished(self, exit_code, _status):
        process = self.radar_probe_process
        automatic = bool(process.property("automatic")) if process is not None else False
        self.radar_probe_process = None
        self.radar_page.connect_button.setEnabled(True)
        if exit_code != 0:
            self.radar_page.connect_button.setText("启动雷达驱动")
            self.radar_page.values.setText("ARS548 未连接；相机功能不受影响")
            self.set_status("未检测到 ARS548，已跳过毫米波驱动启动"
                            if automatic else "ARS548 10.13.1.113 不可达，请检查供电与网络")
            return
        self.launch_radar_stack()

    def launch_radar_stack(self):
        workspace = self.args.radar_workspace.expanduser().resolve()
        launcher = workspace / "scripts" / "start_calibration.sh"
        self.radar_driver_process = QProcess(self)
        self.radar_stopping = False
        self.radar_driver_process.setProcessChannelMode(QProcess.MergedChannels)
        self.radar_driver_process.readyReadStandardOutput.connect(self.drain_radar_driver_output)
        self.radar_driver_process.finished.connect(self.radar_driver_finished)
        self.radar_driver_process.errorOccurred.connect(self.radar_driver_error)
        self.radar_driver_process.start("setsid", [str(launcher)])
        self.radar_page.connect_button.setText("停止雷达驱动")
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
        self.radar_process.readyReadStandardOutput.connect(self.read_radar_output)
        self.radar_process.readyReadStandardError.connect(self.read_radar_error)
        self.radar_process.finished.connect(self.radar_finished)
        self.radar_process.errorOccurred.connect(self.radar_error)
        self.radar_process.start("/bin/bash", ["-lc", command])
        self.radar_page.values.setText("正在等待角反 Marker…")
        self.set_status("正在连接 /radar/calibration/corner_reflector")

    def drain_radar_driver_output(self):
        if self.radar_driver_process is not None:
            output = bytes(
                self.radar_driver_process.readAllStandardOutput()
            ).decode("utf-8", errors="replace").strip()
            if output:
                self.log.appendPlainText(output)

    def radar_driver_finished(self, exit_code, status):
        self.drain_radar_driver_output()
        self.radar_driver_process = None
        if self.radar_process is not None and self.radar_process.state() != QProcess.NotRunning:
            self.radar_process.terminate()
        if exit_code != 0 and not self.radar_stopping:
            reason = "进程崩溃" if status == QProcess.CrashExit else f"退出码 {exit_code}"
            self.set_status(f"毫米波驱动异常退出：{reason}；详情见日志")
        self.radar_page.connect_button.setText("启动雷达驱动")

    def radar_driver_error(self, _error):
        if self.radar_driver_process is not None:
            self.set_status(f"毫米波驱动启动失败：{self.radar_driver_process.errorString()}")

    def reacquire_radar_target(self):
        setup = self.args.radar_workspace.expanduser().resolve() / "install" / "setup.bash"
        if not setup.is_file():
            self.set_status(f"Nebula 工作空间尚未构建：{setup}")
            return
        self.radar_samples.clear()
        self.radar_detection = None
        self.radar_page.view.set_detection(None)
        self.radar_page.record_button.setEnabled(False)
        self.radar_page.values.setText("正在重新捕获角反并积累稳定帧…")
        expected = self.radar_page.expected_range.value()
        tolerance = self.radar_page.range_tolerance.value()
        command = (
            "source /opt/ros/humble/setup.bash && "
            f"source {shlex.quote(str(setup))} && "
            "ros2 param set /corner_reflector_detector range_min_m 0.2 && "
            "ros2 param set /corner_reflector_detector range_max_m 20.0 && "
            f"ros2 param set /corner_reflector_detector expected_range_m {expected:.3f} && "
            f"ros2 param set /corner_reflector_detector expected_range_tolerance_m {tolerance:.3f} && "
            "ros2 param set /corner_reflector_detector min_ppv_percent 50.0 && "
            "ros2 service call /radar/calibration/reacquire std_srvs/srv/Trigger '{}'"
        )
        process = QProcess(self)
        self.radar_reacquire_process = process
        process.setProcessChannelMode(QProcess.MergedChannels)
        process.finished.connect(self.radar_reacquire_finished)
        process.start("/bin/bash", ["-lc", command])
        hint = ("自动选择" if expected <= 0.0
                else f"优先 {expected:.1f}±{tolerance:.1f} m")
        self.set_status(
            f"已清空旧样本，正在{hint}重新捕获角反")

    def radar_reacquire_finished(self, exit_code, _status):
        if self.radar_reacquire_process is not None:
            output = bytes(self.radar_reacquire_process.readAllStandardOutput()).decode(
                "utf-8", errors="replace").strip()
            if output:
                self.log.appendPlainText(output)
        self.radar_reacquire_process = None
        if exit_code == 0:
            self.set_status("角反已重新捕获；请等待至少30帧后再采集稳定均值")
        else:
            self.set_status("重新捕获失败；请确认角反节点和服务正在运行")

    def stop_radar(self):
        self.radar_stopping = True
        for process in (self.radar_probe_process, self.radar_process):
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
        self.radar_driver_process = None
        self.radar_stopping = False
        self.radar_buffer = ""
        self.radar_detection = None
        self.radar_page.view.set_detection(None)
        self.radar_page.values.setText("尚未连接 /radar/calibration/corner_reflector")
        self.radar_page.record_button.setEnabled(False)
        self.radar_page.connect_button.setEnabled(True)
        self.radar_page.connect_button.setText("启动雷达驱动")

    def read_radar_output(self):
        if self.radar_process is None:
            return
        chunk = bytes(self.radar_process.readAllStandardOutput()).decode(
            "utf-8", errors="replace")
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
            self.radar_detection = data if data["detected"] else None
            if data["detected"]:
                if first_detection:
                    self.set_status("ARS548 驱动已启动，角反数据正常")
                self.radar_samples.append(data)
            self.radar_page.view.set_detection(data)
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
            self.log.appendPlainText(output)

    def radar_finished(self, exit_code, _status):
        self.radar_page.record_button.setEnabled(False)
        if exit_code != 0 and self.radar_driver_process is not None:
            self.set_status(f"雷达显示进程已退出，退出码 {exit_code}")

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
        connected = self.camera is not None
        self.connect_button.setText("断开相机" if connected else "连接相机")
        self.connect_button.setEnabled(connected or self.camera_combo.count() > 0)
        self.refresh_button.setEnabled(self.sdk is not None)
        self.camera_combo.setEnabled(not connected)
        dual_expected = self.pair_toggle.isChecked() and len(unique_camera_serials(self.cameras)) >= 2
        self.save_button.setEnabled(connected and self.output_dir is not None and
                                    (not dual_expected or self.secondary_camera is not None))
        self.gain_slider.setEnabled(connected)
        self.gain_spin.setEnabled(connected)
        self.apply_gain_button.setEnabled(connected)
        self.find_intrinsics_button.setEnabled(connected)
        self.pose_toggle.setEnabled(connected and self.intrinsics is not None)
        if not connected or self.intrinsics is None:
            self.pose_toggle.setChecked(False)
        busy = self.calibration_process is not None and self.calibration_process.state() != QProcess.NotRunning
        self.calibrate_button.setEnabled(self.output_dir is not None and not busy)

    def refresh_cameras(self):
        if self.sdk is None:
            return
        try:
            current_serial = self.selected["serial"] if self.selected else self.camera_combo.currentData()
            self.cameras = enumerate_cameras(self.sdk)
            self.camera_combo.clear()
            seen = set()
            for entry in self.cameras:
                if entry["serial"] in seen:
                    continue
                seen.add(entry["serial"])
                self.camera_combo.addItem(f"{entry['model']}  {entry['serial']}  {entry['ip']}", entry["serial"])
            if current_serial:
                index = self.camera_combo.findData(current_serial)
                if index >= 0:
                    self.camera_combo.setCurrentIndex(index)
            self.set_status(f"发现 {len(seen)} 台相机")
            if self.camera is not None and self.pair_toggle.isChecked() and self.secondary_camera is None:
                self.enable_dual_preview()
        except (RuntimeError, OSError) as exc:
            self.set_status(f"枚举相机失败：{exc}")
        self.update_controls()

    def toggle_camera(self):
        if self.camera is None:
            self.connect_camera()
        else:
            self.disconnect_camera()

    def connect_camera(self):
        serial = self.camera_combo.currentData()
        if self.sdk is None or not serial:
            self.set_status("请先选择相机")
            return
        try:
            self.selected = select_camera(self.cameras, serial)
            if self.output_dir is not None:
                try:
                    capture_directory(self.output_dir, serial, "inside")
                except (RuntimeError, ValueError) as exc:
                    self.output_dir = None
                    self.folder_label.setText("图片目录：请为当前相机重新选择")
                    self.set_status(f"原图片目录不能用于当前相机：{exc}")
            self.camera = self.sdk.MvCamera()
            check(self.camera.MV_CC_CreateHandle(self.selected["device_info"]), "create camera handle")
            check(self.camera.MV_CC_OpenDevice(self.sdk.MV_ACCESS_Exclusive, 0), "open camera")
            trigger = self.sdk.MVCC_ENUMVALUE()
            if self.camera.MV_CC_GetEnumValue("TriggerMode", trigger) == 0:
                self.trigger_original = int(trigger.nCurValue)
            check(self.camera.MV_CC_SetEnumValue("TriggerMode", self.sdk.MV_TRIGGER_MODE_OFF), "disable trigger")
            gain_auto = self.sdk.MVCC_ENUMVALUE()
            if self.camera.MV_CC_GetEnumValue("GainAuto", gain_auto) == 0 and gain_auto.nCurValue != 0:
                check(self.camera.MV_CC_SetEnumValue("GainAuto", 0), "disable automatic gain")
            gain = self.sdk.MVCC_FLOATVALUE()
            check(self.camera.MV_CC_GetFloatValue("Gain", gain), "read gain")
            self.gain_min, self.gain_max = float(gain.fMin), float(gain.fMax)
            self.last_gain_requested = None
            self.setting_gain_slider = True
            self.gain_slider.setRange(0, max(1, round((self.gain_max - self.gain_min) * 10)))
            self.gain_spin.setRange(self.gain_min, self.gain_max)
            self.setting_gain_slider = False
            self.update_gain_display(float(gain.fCurValue))
            settings = camera_metadata(self.camera, self.sdk)
            if self.intrinsics_path:
                try:
                    self.set_intrinsics(self.intrinsics_path, self.selected, settings)
                except (RuntimeError, KeyError, ValueError) as exc:
                    self.intrinsics = None
                    self.intrinsics_label.setText("当前相机尚未选择匹配内参")
                    self.set_status(f"当前相机不能使用已选内参：{exc}")
            if self.intrinsics is None:
                candidates = find_intrinsics_files(self.selected, settings, self.output_dir)
                recommended = next((path for path, _ in candidates if "calibration_recommended" in str(path)), None)
                chosen = recommended or (candidates[0][0] if len(candidates) == 1 else None)
                if chosen is not None:
                    self.set_intrinsics(chosen, self.selected, settings)
                    self.set_status(f"已自动载入此相机的内参：{chosen}")
                elif candidates:
                    self.set_status(f"找到 {len(candidates)} 份内参；点击“查找已有内参”选择")
            check(self.camera.MV_CC_StartGrabbing(), "start grabbing")
            self.timer.start()
            self.set_status(f"已连接 {self.selected['model']} / {serial}")
            if self.pair_toggle.isChecked():
                self.enable_dual_preview()
            self.update_directory_label()
        except (RuntimeError, cv2.error, OSError) as exc:
            self.disconnect_camera()
            self.set_status(f"连接失败：{exc}")
        self.update_controls()

    def disconnect_camera(self):
        self.timer.stop()
        self.disable_dual_preview(restart_primary=False)
        if self.camera is not None:
            operations = [lambda: self.camera.MV_CC_StopGrabbing()]
            if self.primary_rate_before_dual is not None:
                operations.append(lambda: set_frame_rate_state(self.camera, *self.primary_rate_before_dual))
            if self.primary_packet_delay_before_dual is not None:
                operations.append(lambda: restore_packet_pacing(self.camera, self.primary_packet_delay_before_dual))
            if self.trigger_original is not None:
                operations.append(lambda: self.camera.MV_CC_SetEnumValue("TriggerMode", self.trigger_original))
            operations += [lambda: self.camera.MV_CC_CloseDevice(), lambda: self.camera.MV_CC_DestroyHandle()]
            for operation in operations:
                try:
                    operation()
                except Exception as exc:
                    self.set_status(f"关闭相机时出错：{exc}")
        self.camera = None
        self.selected = None
        self.current_frame = None
        self.current_frame_info = None
        self.current_frame_host_ns = None
        self.trigger_original = None
        self.primary_rate_before_dual = None
        self.primary_packet_delay_before_dual = None
        self.video_label.setText("等待相机画面")
        self.pose_label.setText("位姿显示已关闭")
        self.pose_visualization = None
        self.pose_future = None
        self.last_gain_requested = None
        self.gain_label.setText("未连接")
        self.setWindowTitle(WINDOW_TITLE)
        self.update_directory_label()
        self.update_controls()

    def on_pair_toggled(self, enabled):
        if self.camera is not None:
            if enabled:
                self.enable_dual_preview()
            else:
                self.disable_dual_preview()
        self.update_directory_label()
        self.update_controls()

    def set_dual_layout(self, enabled):
        if enabled:
            self.video_label.setMinimumSize(0, 240)
        else:
            self.video_label.setMinimumSize(320, 180)
        self.primary_video_title.setText(
            f"{camera_position(self.selected['serial'])}：{self.selected['serial']}" if self.selected else "")
        self.secondary_video_title.setText(
            f"{camera_position(self.secondary_selected['serial'])}：{self.secondary_selected['serial']}"
            if self.secondary_selected else "")
        self.primary_video_title.setVisible(enabled)
        self.secondary_video_panel.setVisible(enabled)
        for widget in (self.secondary_gain_label, self.secondary_gain_spin, self.secondary_gain_actual):
            widget.setVisible(enabled)
        if not enabled:
            self.secondary_video_label.clear()

    def enable_dual_preview(self):
        if self.camera is None or self.secondary_camera is not None or not self.pair_toggle.isChecked():
            return
        serials = [serial for serial in unique_camera_serials(self.cameras) if serial != self.selected["serial"]]
        if not serials:
            self.set_dual_layout(False)
            return
        secondary = None
        created = opened = grabbing = False
        primary_stopped = False
        secondary_rate_before_dual = None
        secondary_packet_delay_before_dual = None
        try:
            selected = select_camera(self.cameras, serials[0])
            self.timer.stop()
            check(self.camera.MV_CC_StopGrabbing(), "stop camera 1 for dual preview")
            primary_stopped = True
            self.primary_rate_before_dual = frame_rate_state(self.camera, self.sdk)
            set_frame_rate_state(self.camera, True, DUAL_PREVIEW_FPS)
            self.primary_packet_delay_before_dual, _ = configure_packet_pacing(self.camera, self.sdk)
            check(self.camera.MV_CC_StartGrabbing(), "restart camera 1 at dual frame rate")
            primary_stopped = False

            secondary = self.sdk.MvCamera()
            check(secondary.MV_CC_CreateHandle(selected["device_info"]), "create camera 2 handle")
            created = True
            check(secondary.MV_CC_OpenDevice(self.sdk.MV_ACCESS_Exclusive, 0), "open camera 2")
            opened = True
            trigger = self.sdk.MVCC_ENUMVALUE()
            secondary_trigger_original = (int(trigger.nCurValue) if
                                          secondary.MV_CC_GetEnumValue("TriggerMode", trigger) == 0 else None)
            check(secondary.MV_CC_SetEnumValue("TriggerMode", self.sdk.MV_TRIGGER_MODE_OFF),
                  "disable camera 2 trigger")
            secondary_rate_before_dual = frame_rate_state(secondary, self.sdk)
            set_frame_rate_state(secondary, True, DUAL_PREVIEW_FPS)
            secondary_packet_delay_before_dual, _ = configure_packet_pacing(secondary, self.sdk)
            check(secondary.MV_CC_StartGrabbing(), "start camera 2")
            grabbing = True

            self.secondary_camera = secondary
            self.secondary_selected = selected
            self.secondary_trigger_original = secondary_trigger_original
            self.secondary_rate_before_dual = secondary_rate_before_dual
            self.secondary_packet_delay_before_dual = secondary_packet_delay_before_dual
            self.secondary_frame = None
            self.secondary_frame_info = None
            self.secondary_frame_host_ns = None
            self.current_frame = None
            self.current_frame_info = None
            self.current_frame_host_ns = None
            self.frame_stats = new_frame_stats()
            gain = self.sdk.MVCC_FLOATVALUE()
            if secondary.MV_CC_GetFloatValue("Gain", gain) == 0:
                self.secondary_gain_spin.blockSignals(True)
                self.secondary_gain_spin.setRange(float(gain.fMin), float(gain.fMax))
                self.secondary_gain_spin.setValue(float(gain.fCurValue))
                self.secondary_gain_spin.blockSignals(False)
                self.secondary_gain_actual.setText(f"实际 {gain.fCurValue:.4f}")
            self.set_dual_layout(True)
            self.timer.setInterval(165)
            self.timer.start()
            self.set_status(f"双相机预览：{self.selected['serial']} | {selected['serial']}，"
                            f"均限速 {DUAL_PREVIEW_FPS:g} fps，包间隔 {DUAL_PACKET_DELAY_US:g} µs")
        except (RuntimeError, OSError, ValueError) as exc:
            cleanup_errors = []
            steps = []
            if grabbing:
                steps.append(lambda: secondary.MV_CC_StopGrabbing())
            if opened:
                if secondary_rate_before_dual is not None:
                    steps.append(lambda: set_frame_rate_state(secondary, *secondary_rate_before_dual))
                if secondary_packet_delay_before_dual is not None:
                    steps.append(lambda: restore_packet_pacing(secondary, secondary_packet_delay_before_dual))
                steps.append(lambda: secondary.MV_CC_CloseDevice())
            if created:
                steps.append(lambda: secondary.MV_CC_DestroyHandle())
            if self.primary_rate_before_dual is not None:
                if not primary_stopped:
                    steps.append(lambda: self.camera.MV_CC_StopGrabbing())
                state = self.primary_rate_before_dual
                steps.append(lambda state=state: set_frame_rate_state(self.camera, *state))
                self.primary_rate_before_dual = None
                primary_stopped = True
            if self.primary_packet_delay_before_dual is not None:
                ticks = self.primary_packet_delay_before_dual
                steps.append(lambda ticks=ticks: restore_packet_pacing(self.camera, ticks))
                self.primary_packet_delay_before_dual = None
            if primary_stopped:
                steps.append(lambda: self.camera.MV_CC_StartGrabbing())
            for step in steps:
                try:
                    step()
                except Exception as cleanup_exc:
                    cleanup_errors.append(str(cleanup_exc))
            self.timer.setInterval(50)
            self.timer.start()
            self.set_dual_layout(False)
            detail = f"；恢复时出错：{'; '.join(cleanup_errors)}" if cleanup_errors else ""
            self.set_status(f"第二台相机无法打开，保持单画面：{exc}{detail}；检查相机 IP 或是否被其他程序占用")
        self.update_controls()

    def disable_dual_preview(self, restart_primary=True):
        if self.secondary_camera is not None:
            secondary = self.secondary_camera
            self.secondary_camera = None
            operations = [lambda: secondary.MV_CC_StopGrabbing()]
            if self.secondary_rate_before_dual is not None:
                operations.append(lambda: set_frame_rate_state(secondary, *self.secondary_rate_before_dual))
            if self.secondary_packet_delay_before_dual is not None:
                operations.append(lambda: restore_packet_pacing(secondary, self.secondary_packet_delay_before_dual))
            if self.secondary_trigger_original is not None:
                operations.append(lambda: secondary.MV_CC_SetEnumValue("TriggerMode", self.secondary_trigger_original))
            operations += [lambda: secondary.MV_CC_CloseDevice(), lambda: secondary.MV_CC_DestroyHandle()]
            for operation in operations:
                try:
                    operation()
                except Exception as exc:
                    self.set_status(f"关闭第二台相机时出错：{exc}")
        self.secondary_selected = None
        self.secondary_rate_before_dual = None
        self.secondary_packet_delay_before_dual = None
        self.secondary_trigger_original = None
        self.secondary_frame = None
        self.secondary_frame_info = None
        self.secondary_frame_host_ns = None
        self.current_frame = None
        self.current_frame_info = None
        self.current_frame_host_ns = None
        self.frame_stats = new_frame_stats()
        self.stream_quality_label.setText("取帧质量：尚未取帧")
        self.set_dual_layout(False)
        if self.camera is not None and (self.primary_rate_before_dual is not None or
                                        self.primary_packet_delay_before_dual is not None):
            try:
                self.timer.stop()
                self.camera.MV_CC_StopGrabbing()
                if self.primary_rate_before_dual is not None:
                    set_frame_rate_state(self.camera, *self.primary_rate_before_dual)
                if self.primary_packet_delay_before_dual is not None:
                    restore_packet_pacing(self.camera, self.primary_packet_delay_before_dual)
                self.primary_rate_before_dual = None
                self.primary_packet_delay_before_dual = None
                if restart_primary:
                    check(self.camera.MV_CC_StartGrabbing(), "restart camera 1")
                    self.timer.setInterval(50)
                    self.timer.start()
            except (RuntimeError, OSError) as exc:
                self.set_status(f"恢复相机 1 帧率失败：{exc}")
        self.update_controls()

    def set_secondary_gain(self, value):
        if self.secondary_camera is None:
            return
        result = self.secondary_camera.MV_CC_SetFloatValue("Gain", value)
        if result:
            self.set_status(f"设置相机 2 增益失败：0x{result:08x}")
            return
        gain = self.sdk.MVCC_FLOATVALUE()
        if self.secondary_camera.MV_CC_GetFloatValue("Gain", gain) == 0:
            self.secondary_gain_actual.setText(f"实际 {gain.fCurValue:.4f}")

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
        result = self.camera.MV_CC_SetFloatValue("Gain", requested)
        if result:
            self.set_status(f"设置增益失败：0x{result:08x}")
            return
        self.last_gain_requested = requested
        gain = self.sdk.MVCC_FLOATVALUE()
        if self.camera.MV_CC_GetFloatValue("Gain", gain) == 0:
            actual = float(gain.fCurValue)
            self.update_gain_display(actual, preserve_input=preserve_input)
            if preserve_input and abs(actual - requested) >= 0.005:
                self.set_status(f"请求增益 {requested:.2f}，相机实际回读 {actual:.4f}；设备可能使用离散增益档位")
        else:
            self.set_status("增益已写入，但读取相机实际增益失败")

    def update_frame(self):
        if self.camera is None:
            return
        try:
            frame, info = grab_frame(self.camera, self.sdk, 100)
        except RuntimeError:
            frame = info = None
        self.record_frame_stats("camera1", info)
        if info is not None and not info["lost_packets"]:
            self.current_frame, self.current_frame_info = frame, info
            self.current_frame_host_ns = time.time_ns()
            display = frame
            if self.pose_toggle.isChecked() and self.intrinsics is not None:
                if self.pose_future is not None and self.pose_future.done():
                    try:
                        self.pose_visualization, message = self.pose_future.result()
                        self.pose_label.setText(message)
                    except (RuntimeError, cv2.error, ValueError) as exc:
                        self.pose_label.setText(f"位姿计算失败：{exc}")
                    self.pose_future = None
                if self.pose_future is None:
                    _, K, D, square_mm = self.intrinsics
                    self.pose_future = self.pose_executor.submit(
                        self.process_pose_frame, frame.copy(), K.copy(), D.copy(), square_mm)
                if self.pose_visualization is not None:
                    display = self.pose_visualization
            self.display_frame(self.video_label, display)
        if self.secondary_camera is not None:
            try:
                second_frame, second_info = grab_frame(self.secondary_camera, self.sdk, 100)
            except RuntimeError:
                second_frame = second_info = None
            self.record_frame_stats("camera2", second_info)
            if second_info is not None and not second_info["lost_packets"]:
                self.secondary_frame, self.secondary_frame_info = second_frame, second_info
                self.secondary_frame_host_ns = time.time_ns()
                self.display_frame(self.secondary_video_label, second_frame)
        summaries = []
        for name, label in (("camera1", "相机 1"), ("camera2", "相机 2")):
            if name == "camera2" and self.secondary_camera is None:
                continue
            stats = self.frame_stats[name]
            summaries.append(f"{label} 完整 {stats['frames'] - stats['incomplete']}/{stats['frames']}，"
                             f"丢包 {stats['lost_packets']}，未取到帧 {stats['read_errors']}")
        self.stream_quality_label.setText("取帧质量：" + " | ".join(summaries))

    def record_frame_stats(self, name, info):
        stats = self.frame_stats[name]
        if info is None:
            stats["read_errors"] += 1
        else:
            stats["frames"] += 1
            lost = int(info["lost_packets"])
            stats["lost_packets"] += lost
            if lost:
                stats["incomplete"] += 1

    @staticmethod
    def display_frame(label, display):
        rgb = cv2.cvtColor(display, cv2.COLOR_BGR2RGB)
        height, width = rgb.shape[:2]
        qimage = QImage(rgb.data, width, height, rgb.strides[0], QImage.Format_RGB888).copy()
        label.setPixmap(QPixmap.fromImage(qimage).scaled(
            label.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

    @staticmethod
    def process_pose_frame(frame, K, D, square_mm):
        pose = estimate_board_pose(frame, K, D, square_mm)
        if pose is None:
            return frame, "当前画面未检出完整 9×6 棋盘"
        cv2.drawChessboardCorners(frame, (9, 6), pose["corners"], True)
        cv2.drawFrameAxes(frame, K, D, pose["rvec"], pose["tvec"], 2 * square_mm, 2)
        x, y, z = pose["center_mm"]
        message = (f"棋盘中心 X={x:.1f}  Y={y:.1f}  Z={z:.1f} mm  |  "
                   f"光心距离={pose['range_mm']:.1f} mm  |  重投影 RMS={pose['rms_px']:.3f} px")
        return frame, message

    def set_output_dir(self, path):
        folder = Path(path).expanduser().resolve()
        folder.mkdir(parents=True, exist_ok=True)
        self.output_dir = folder
        self.update_directory_label()
        self.update_controls()

    def update_directory_label(self):
        if self.output_dir is None:
            self.folder_label.setText("图片目录：未选择")
            return
        if self.selected is None:
            self.folder_label.setText(f"图片目录根路径：{capture_root(self.output_dir)}")
            return
        kind = "outside" if self.pair_toggle.isChecked() else "inside"
        try:
            folder = capture_directory(self.output_dir, self.selected["serial"], kind)
            self.folder_label.setText(f"图片保存目录：{folder}")
        except RuntimeError as exc:
            self.folder_label.setText(str(exc))

    def intrinsic_directory(self):
        if self.output_dir is None or self.selected is None:
            return None
        return capture_directory(self.output_dir, self.selected["serial"], "inside")

    def pair_directory(self, selected):
        if self.output_dir is None or selected is None:
            return None
        return capture_directory(self.output_dir, selected["serial"], "outside")

    def camera_position(self, serial):
        return camera_position(serial)

    def matching_intrinsics_path(self, selected):
        if (self.selected is not None and selected["serial"] == self.selected["serial"]
                and self.intrinsics is not None and self.intrinsics_path):
            return self.intrinsics_path
        camera = (self.secondary_camera if self.secondary_selected is not None
                  and selected["serial"] == self.secondary_selected["serial"] else None)
        settings = camera_metadata(camera, self.sdk) if camera is not None else None
        candidates = find_intrinsics_files(selected, settings, self.output_dir)
        recommended = next((path for path, _ in candidates if "calibration_recommended" in str(path)), None)
        return recommended or (candidates[0][0] if candidates else None)

    def choose_folder(self):
        start = str(capture_root(self.output_dir) if self.output_dir else Path.home() / "桌面")
        name = QFileDialog.getExistingDirectory(
            self, "选择图片保存与标定目录", start,
            options=QFileDialog.ShowDirsOnly | QFileDialog.DontUseNativeDialog)
        if name:
            try:
                self.set_output_dir(name)
                self.set_status(f"已选择图片目录：{name}")
            except OSError as exc:
                self.set_status(f"文件夹不可用：{exc}")

    def secondary_pair_directory(self):
        return self.pair_directory(self.secondary_selected)

    def save_frame(self):
        if self.output_dir is None or self.camera is None or self.current_frame is None:
            self.set_status("请先连接相机并选择图片文件夹")
            return
        created_paths = []
        try:
            pair_id = self.pair_spin.value() if self.pair_toggle.isChecked() else None
            dual_expected = pair_id is not None and len(unique_camera_serials(self.cameras)) >= 2
            if dual_expected and self.secondary_camera is None:
                raise RuntimeError("已发现两台相机，但第二台未连接；本组不保存不完整配对")
            primary_dir = self.pair_directory(self.selected) if pair_id is not None else self.intrinsic_directory()
            captures = [(self.camera, self.selected, self.current_frame, self.current_frame_info,
                         self.current_frame_host_ns, primary_dir)]
            if pair_id is not None and self.secondary_camera is not None:
                second_dir = self.secondary_pair_directory()
                captures.append((self.secondary_camera, self.secondary_selected, self.secondary_frame,
                                 self.secondary_frame_info, self.secondary_frame_host_ns, second_dir))
                now = time.time_ns()
                times = [capture[4] for capture in captures]
                if any(capture[2] is None or capture[3] is None or timestamp is None or
                       now - timestamp > 1_000_000_000 for capture, timestamp in zip(captures, times)):
                    raise RuntimeError("两台相机没有新鲜的完整画面；请等待预览恢复后重试")
                if abs(times[0] - times[1]) > 300_000_000:
                    raise RuntimeError("两台相机最近帧的接收时间相差超过 300 ms；本组未保存")
            for camera, selected, frame, info, host_ns, folder in captures:
                folder.mkdir(parents=True, exist_ok=True)
                validate_capture_folder(folder, selected["model"], selected["serial"])
                if pair_id is not None:
                    for path in folder.glob("frame_*.json"):
                        if json.loads(path.read_text(encoding="utf-8")).get("pair_id") == pair_id:
                            raise RuntimeError(f"{selected['serial']} 的外参组号 {pair_id} 已保存")
                    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                    if not cv2.findChessboardCornersSB(gray, (9, 6))[0]:
                        raise RuntimeError(f"{selected['serial']} 未检出完整 9×6 棋盘，本组未保存")
            pair_capture_ns = time.time_ns()
            saved = []
            for camera, selected, frame, info, host_ns, folder in captures:
                image_path = next_frame_path(folder)
                created_paths.append(image_path)
                if not cv2.imwrite(str(image_path), frame):
                    raise RuntimeError(f"无法保存图像：{image_path}")
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                metadata = {
                    "capture_app": "mvs_gui",
                    "camera_model": selected["model"], "camera_serial": selected["serial"],
                    "camera_ip": selected["ip"],
                    "host_interface_ip": selected["host_interface_ip"],
                    "sdk_version": f"0x{self.sdk.MvCamera.MV_CC_GetSDKVersion():08x}",
                    "settings": camera_metadata(camera, self.sdk), "frame": info,
                    "image_stats": {"mean": float(np.mean(gray)), "min": int(gray.min()),
                                    "max": int(gray.max())},
                    "conversion": "MVS RGB8 then OpenCV BGR8", "capture_unix_ns": pair_capture_ns,
                    "frame_host_unix_ns": host_ns,
                }
                if pair_id is not None:
                    metadata["pair_id"] = pair_id
                if len(captures) == 2:
                    metadata["paired_camera_serial"] = next(
                        item[1]["serial"] for item in captures if item[1]["serial"] != selected["serial"])
                json_path = image_path.with_suffix(".json")
                created_paths.append(json_path)
                json_path.write_text(json.dumps(metadata, indent=2, ensure_ascii=False), encoding="utf-8")
                saved.append(image_path)
            label = f"外参组 {pair_id}" if pair_id is not None else "普通采集"
            self.set_status(f"已保存 {label}：{', '.join(str(path) for path in saved)}（各有同名 JSON）")
        except (RuntimeError, OSError, ValueError, json.JSONDecodeError, cv2.error) as exc:
            for path in reversed(created_paths):
                path.unlink(missing_ok=True)
            self.set_status(f"保存失败：{exc}")

    def start_calibration(self):
        if self.output_dir is None:
            self.set_status("请先选择含棋盘图像的文件夹")
            return
        if self.calibration_process is not None and self.calibration_process.state() != QProcess.NotRunning:
            return
        try:
            images_dir = self.intrinsic_directory() if self.selected else self.output_dir
            images = calibration_images(images_dir, self.selected)
        except (RuntimeError, OSError, ValueError, json.JSONDecodeError) as exc:
            self.set_status(f"标定输入不可用：{exc}")
            return
        if len(images) < 15:
            self.set_status(f"当前目录只有 {len(images)} 张图像；至少需要 15 张有效棋盘照片")
            return
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.calibration_output = images_dir / f"calibration_{stamp}"
        self.calibration_process = QProcess(self)
        self.calibration_process.setProcessChannelMode(QProcess.MergedChannels)
        self.calibration_process.readyReadStandardOutput.connect(self.read_calibration_output)
        self.calibration_process.finished.connect(self.calibration_finished)
        self.calibration_process.errorOccurred.connect(self.calibration_error)
        arguments = ["-m", "calibration_system.camera.intrinsic_calibration",
                     "--images", str(images_dir), "--output", str(self.calibration_output),
                     "--square-mm", str(self.square_spin.value()), "--fix-k3"]
        self.calibration_process.start(sys.executable, arguments)
        self.set_status(f"正在计算内参，输入 {len(images)} 张图像；结果目录 {self.calibration_output}")
        self.update_controls()

    def calibration_error(self, _error):
        self.set_status(f"标定程序启动或运行失败：{self.calibration_process.errorString()}")
        self.update_controls()

    def read_calibration_output(self):
        if self.calibration_process is None:
            return
        output = bytes(self.calibration_process.readAllStandardOutput()).decode("utf-8", errors="replace")
        for line in output.splitlines():
            self.log.appendPlainText(line)

    def calibration_finished(self, exit_code, _status):
        self.read_calibration_output()
        path = self.calibration_output / "intrinsics.json"
        if exit_code == 0 and path.is_file():
            try:
                self.set_intrinsics(path, self.selected,
                                    camera_metadata(self.camera, self.sdk) if self.camera else None)
                data = self.intrinsics[0]
                self.set_status(f"内参已生成：有效 {data['used_images']} 张，RMS {data['calibration_rms_px']:.4f} px")
            except (RuntimeError, KeyError, ValueError, OSError) as exc:
                self.set_status(f"内参已生成，但未载入实时位姿：{exc}")
        else:
            self.set_status(f"标定失败，退出码 {exit_code}；请查看下方日志")
        self.update_controls()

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
        self.pose_visualization = None
        self.pose_future = None
        self.intrinsics_label.setText(str(path))
        self.intrinsics_label.setToolTip(
            f"{path}\n相机 {intrinsics[0]['camera_serial']} | "
            f"{intrinsics[0]['image_width']}×{intrinsics[0]['image_height']} | "
            f"RMS {intrinsics[0].get('calibration_rms_px', float('nan')):.4f} px")
        self.update_controls()

    def choose_found_intrinsics(self):
        if self.selected is None or self.camera is None:
            self.set_status("请先连接要使用内参的相机")
            return
        settings = camera_metadata(self.camera, self.sdk)
        candidates = find_intrinsics_files(self.selected, settings, self.output_dir)
        if not candidates:
            self.set_status("未找到此相机的内参；可点击“浏览内参文件…”手动选择 intrinsics.json")
            return
        labels = [f"{item['camera_serial']} | {item['image_width']}×{item['image_height']} | "
                  f"RMS {item.get('calibration_rms_px', float('nan')):.4f} px | {path}"
                  for path, item in candidates]
        choice, ok = QInputDialog.getItem(self, "选择已有内参", "请选择与当前镜头及对焦设置对应的结果：",
                                          labels, 0, False)
        if ok:
            path = candidates[labels.index(choice)][0]
            try:
                self.set_intrinsics(path, self.selected, settings)
                self.set_status(f"已载入内参：{path}")
            except (RuntimeError, KeyError, ValueError, OSError) as exc:
                self.set_status(f"内参不能使用：{exc}")

    def choose_intrinsics(self):
        start = str(self.intrinsics_path or self.output_dir or Path.home())
        name, _ = QFileDialog.getOpenFileName(self, "选择内参 JSON", start, "JSON (*.json)")
        if name:
            try:
                settings = camera_metadata(self.camera, self.sdk) if self.camera else None
                self.set_intrinsics(name, self.selected, settings)
                self.set_status(f"已载入内参：{name}")
            except (RuntimeError, KeyError, ValueError, OSError) as exc:
                self.set_status(f"内参不能使用：{exc}")

    def open_stereo_dialog(self):
        if self.stereo_dialog is None:
            self.stereo_dialog = StereoCalibrationDialog(self)
        if self.selected is not None:
            for index in range(2):
                if not self.stereo_dialog.folders[index].text():
                    self.stereo_dialog.use_current(index)
        self.stereo_dialog.show()
        self.stereo_dialog.raise_()
        self.stereo_dialog.activateWindow()

    def on_pose_toggled(self, enabled):
        if not enabled:
            self.pose_visualization = None
            self.pose_future = None
            self.pose_label.setText("位姿显示已关闭")
        else:
            self.pose_label.setText("正在检测完整 9×6 棋盘…")

    def closeEvent(self, event):
        running_intrinsics = self.calibration_process is not None and self.calibration_process.state() != QProcess.NotRunning
        running_stereo = (self.stereo_dialog is not None and self.stereo_dialog.process is not None
                          and self.stereo_dialog.process.state() != QProcess.NotRunning)
        if running_intrinsics or running_stereo:
            answer = QMessageBox.question(self, "标定仍在进行", "退出将中断正在进行的标定计算，确定退出吗？")
            if answer != QMessageBox.Yes:
                event.ignore()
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
        self.disconnect_camera()
        self.lidar_page.shutdown()
        self.pose_executor.shutdown(wait=False, cancel_futures=True)
        if self.sdk is not None:
            self.sdk.MvCamera.MV_CC_Finalize()
        event.accept()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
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
    args = parser.parse_args()
    if args.square_mm <= 0:
        parser.error("--square-mm must be positive")
    app = QApplication(sys.argv[:1])
    apply_theme(app)
    window = JointCalibrationWindow(args)
    window.showMaximized()
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())
