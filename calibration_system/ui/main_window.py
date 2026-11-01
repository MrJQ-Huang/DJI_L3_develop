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
from threading import Event
import time

import cv2
import numpy as np
from PyQt5.QtCore import QProcess, QPointF, QRectF, QSize, Qt, QThread, QTimer, pyqtSignal
from PyQt5.QtGui import (QBrush, QColor, QFont, QImage, QKeySequence,
                         QPainter, QPen, QPixmap)
from PyQt5.QtWidgets import (QApplication, QCheckBox, QComboBox, QDoubleSpinBox,
                             QFileDialog, QHBoxLayout, QInputDialog,
                             QGridLayout, QHeaderView, QLabel, QLineEdit,
                             QMainWindow, QMessageBox,
                             QPlainTextEdit, QPushButton, QSizePolicy, QSlider,
                             QScrollArea, QShortcut, QSpinBox, QStackedWidget, QStyle,
                             QTabWidget, QSplitter,
                             QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget)

from calibration_system.camera.intrinsic_calibration import object_grid
from calibration_system.camera.hikrobot_capture import (
    DEFAULT_MVS, camera_metadata, check, enumerate_cameras, grab_frame,
    load_sdk, select_camera, verify_camera_identity)
from calibration_system.camera.stereo_dialog import StereoCalibrationDialog
from calibration_system.core.theme import COLORS, apply_theme
from calibration_system.lidar.cam1_at128p_page import Cam1At128pCalibPage
from calibration_system.lidar.page import LidarPage
from calibration_system.radar.calibration import (
    POINT_FIELDS as RADAR_POINT_FIELDS, rigid_transform,
    rotation_to_quaternion, rotation_to_rpy)
from calibration_system.radar.view import RadarPointCloudView, RadarRangePanel
from calibration_system.ui.components import (
    Panel, SectionHeader, SharedLogPanel, SharedLogProxy, StatusChip, ViewportLayout,
    configure_readout)
from calibration_system.ui.overview_page import OverviewPage
from calibration_system.ui.icons import lab_brand_icon, navigation_icon, sidebar_toggle_icon
from calibration_system.ui.shared_logging import LogLevel, LogSource, SharedLogBus


WINDOW_TITLE = "空地感知联合调试系统"
PAGE_OVERVIEW = 0
PAGE_CAMERA = 1
PAGE_RADAR = 2
PAGE_LIDAR = 3
PAGE_CAM_LIDAR = 4
CAMERA_POSITIONS = {
    "DB2189859": "cam1",
    "DB2189878": "cam2",
    "DB2189768": "cam3",
    "DB2189776": "cam4",
    "DB2189853": "cam5",
    "DB2189874": "cam6",
}
MAX_CAMERA_STREAMS = 6
DUAL_PREVIEW_FPS = 30.0
CAMERA_PACKET_DELAY_TICKS = 400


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
    # Verified on the six installed cameras; their timestamp clocks differ,
    # so timestamp frequency is not a reliable packet-delay conversion.
    target = CAMERA_PACKET_DELAY_TICKS
    target = max(int(delay.nMin), min(int(delay.nMax), target))
    check(camera.MV_CC_SetIntValueEx("GevSCPD", target), "pace GigE packets")
    return int(delay.nCurValue), target


def restore_packet_pacing(camera, original_ticks):
    check(camera.MV_CC_SetIntValueEx("GevSCPD", int(original_ticks)), "restore GigE packet delay")


def unique_camera_serials(cameras):
    return sorted({entry["serial"] for entry in cameras},
                  key=lambda serial: (CAMERA_POSITIONS.get(serial, "cam9"), serial))


def camera_position(serial):
    position = CAMERA_POSITIONS.get(serial)
    if position is None:
        raise RuntimeError(f"相机 {serial} 尚未绑定物理位置")
    return position


def capture_root(folder):
    """A selected camera folder and its parent share the same capture root."""
    if folder.name.startswith(tuple(f"{position}_parm_{kind}_" for position in CAMERA_POSITIONS.values()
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


class PreviewCameraWorker(QThread):
    frame_ready = pyqtSignal(str, object)
    stream_started = pyqtSignal(str)
    stream_error = pyqtSignal(str, str)

    def __init__(self, sdk, selected, parent=None):
        super().__init__(parent)
        self.sdk = sdk
        self.selected = selected
        self.serial = selected["serial"]
        self.active = False
        self._stop = Event()

    def request_stop(self):
        self._stop.set()

    def run(self):
        camera = None
        created = opened = grabbing = False
        original_trigger = original_rate = original_delay = None
        try:
            camera = self.sdk.MvCamera()
            check(camera.MV_CC_CreateHandle(self.selected["device_info"]), "create preview handle")
            created = True
            check(camera.MV_CC_OpenDevice(self.sdk.MV_ACCESS_Exclusive, 0), "open preview camera")
            opened = True
            verify_camera_identity(camera, self.sdk, self.serial)
            trigger = self.sdk.MVCC_ENUMVALUE()
            if camera.MV_CC_GetEnumValue("TriggerMode", trigger) == 0:
                original_trigger = int(trigger.nCurValue)
            check(camera.MV_CC_SetEnumValue("TriggerMode", self.sdk.MV_TRIGGER_MODE_OFF),
                  "disable preview trigger")
            original_rate = frame_rate_state(camera, self.sdk)
            set_frame_rate_state(camera, True, DUAL_PREVIEW_FPS)
            original_delay, _ = configure_packet_pacing(camera, self.sdk)
            if self._stop.is_set():
                return
            check(camera.MV_CC_StartGrabbing(), "start preview camera")
            grabbing = True
            self.active = True
            self.stream_started.emit(self.serial)
            while not self._stop.is_set():
                started = time.monotonic()
                try:
                    frame, info = grab_frame(camera, self.sdk, 100)
                    if not info["lost_packets"] and not self._stop.is_set():
                        self.frame_ready.emit(self.serial, frame)
                except RuntimeError:
                    pass
                self._stop.wait(max(0.0, 1.0 / DUAL_PREVIEW_FPS - (time.monotonic() - started)))
        except (RuntimeError, OSError, ValueError) as exc:
            if not self._stop.is_set():
                self.stream_error.emit(self.serial, str(exc))
        finally:
            self.active = False
            if camera is not None:
                operations = []
                if grabbing:
                    operations.append(lambda: camera.MV_CC_StopGrabbing())
                if opened:
                    if original_rate is not None:
                        operations.append(lambda: set_frame_rate_state(camera, *original_rate))
                    if original_delay is not None:
                        operations.append(lambda: restore_packet_pacing(camera, original_delay))
                    if original_trigger is not None:
                        operations.append(lambda: camera.MV_CC_SetEnumValue("TriggerMode", original_trigger))
                    operations.append(lambda: camera.MV_CC_CloseDevice())
                if created:
                    operations.append(lambda: camera.MV_CC_DestroyHandle())
                for operation in operations:
                    try:
                        operation()
                    except (RuntimeError, OSError):
                        pass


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
        self.setMinimumSize(320, 280)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def set_detection(self, detection):
        self.detection = detection
        self.update()

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor(COLORS["canvas"]))
        margin = 28.0
        area = QRectF(margin, margin, max(1.0, self.width() - 2 * margin),
                      max(1.0, self.height() - 2 * margin))
        origin = QPointF(area.center().x(), area.bottom())
        scale = min(area.height() / self.max_range_m,
                    area.width() / (2.0 * self.max_range_m))

        painter.setFont(QFont("Sans", 10))
        for distance in range(0, int(self.max_range_m) + 1, 5):
            y = origin.y() - distance * scale
            painter.setPen(QPen(QColor(COLORS["plot_grid_major"]), 1))
            painter.drawLine(QPointF(area.left(), y), QPointF(area.right(), y))
            painter.setPen(QColor(COLORS["canvas_text"]))
            painter.drawText(QPointF(area.left() + 3, y - 3), f"{distance} m")
        for lateral in range(-int(self.max_range_m), int(self.max_range_m) + 1, 5):
            x = origin.x() - lateral * scale
            painter.setPen(QPen(QColor(COLORS["plot_grid"]), 1))
            painter.drawLine(QPointF(x, area.top()), QPointF(x, area.bottom()))

        painter.setPen(QPen(QColor(COLORS["primary"]), 2))
        painter.setBrush(QBrush(QColor(COLORS["primary"])))
        painter.drawEllipse(origin, 4, 4)
        painter.setPen(QColor(COLORS["canvas_title"]))
        painter.drawText(QPointF(origin.x() + 7, origin.y() - 5), "ARS548")

        if not self.detection or not self.detection.get("detected"):
            painter.setPen(QColor(COLORS["canvas_text"]))
            painter.setFont(QFont("Sans", 12))
            painter.drawText(area, Qt.AlignCenter, "等待角反检测")
            return

        target = QPointF(origin.x() - self.detection["y"] * scale,
                         origin.y() - self.detection["x"] * scale)
        painter.setPen(QPen(QColor(COLORS["warning"]), 2))
        painter.drawLine(origin, target)
        painter.setPen(QPen(QColor(COLORS["surface"]), 2))
        painter.setBrush(QBrush(QColor(COLORS["error"])))
        painter.drawEllipse(target, 8, 8)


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
        distance_row = QHBoxLayout()
        distance_row.addWidget(QLabel("距离 (m，0=自动)"))
        self.expected_range = QDoubleSpinBox()
        self.expected_range.setRange(0.0, 20.0)
        self.expected_range.setDecimals(1)
        self.expected_range.setValue(0.0)
        distance_row.addWidget(self.expected_range)
        distance_row.addWidget(QLabel("±"))
        self.range_tolerance = QDoubleSpinBox()
        self.range_tolerance.setRange(0.2, 10.0)
        self.range_tolerance.setDecimals(1)
        self.range_tolerance.setValue(1.5)
        distance_row.addWidget(self.range_tolerance)
        self.reacquire_button = QPushButton("重新捕获角反")
        self.reacquire_button.setToolTip("角反移动并停稳后点击；清空旧样本并在下一帧重新选择目标")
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
        self.expected_range.valueChanged.connect(self._update_range_targets)
        self.range_tolerance.valueChanged.connect(self._update_range_targets)
        self._update_range_targets()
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
        data_source = QWidget()
        source_layout = QVBoxLayout(data_source)
        source_layout.addLayout(distance_row)
        # Vertical arrangement keeps topic and frame names readable in the inspector.
        while stream_row.count():
            item = stream_row.takeAt(0)
            if item.widget() is not None:
                source_layout.addWidget(item.widget())
        source_layout.addStretch(1)
        right_column.addTab(data_source, "数据源")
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

    def _update_range_targets(self):
        self.range_panel.set_targets(
            self.expected_range.value(), self.range_tolerance.value())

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
        self.camera = None
        self.secondary_camera = None
        self.preview_workers = {}
        self._stopping_preview_workers = {}
        self._all_sensors_requested = False
        self._sensor_start_queue = deque()
        self._sensor_start_timer = QTimer(self)
        self._sensor_start_timer.setInterval(150)
        self._sensor_start_timer.timeout.connect(self._start_next_sensor_camera)
        self.cameras = []
        self.camera_enumeration_error = ""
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

        controls_panel = Panel(root)
        controls_layout = QVBoxLayout(controls_panel)
        controls_layout.setContentsMargins(14, 10, 14, 10)
        controls_layout.setSpacing(6)

        camera_row = QHBoxLayout()
        camera_row.setSpacing(6)
        camera_row.addWidget(QLabel("设备"))
        self.camera_combo = QComboBox()
        self.camera_combo.setMinimumWidth(0)
        self.camera_combo.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        camera_row.addWidget(self.camera_combo, 1)
        self.refresh_button = QPushButton("刷新设备")
        self.refresh_button.clicked.connect(self.refresh_cameras)
        camera_row.addWidget(self.refresh_button)
        self.connect_button = QPushButton("连接相机")
        self.connect_button.setObjectName("primaryButton")
        self.connect_button.clicked.connect(self.toggle_camera)
        camera_row.addWidget(self.connect_button)

        folder_row = QHBoxLayout()
        folder_row.setSpacing(6)
        self.folder_label = QLabel("图片目录：未选择")
        self.folder_label.setObjectName("mutedText")
        self.folder_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.folder_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        folder_row.addWidget(self.folder_label, 1)
        self.folder_button = QPushButton("选择图片文件夹")
        self.folder_button.clicked.connect(self.choose_folder)
        folder_row.addWidget(self.folder_button)
        self.save_button = QPushButton("保存图片 + JSON")
        self.save_button.setObjectName("primaryButton")
        self.save_button.clicked.connect(self.save_frame)
        camera_row.addWidget(self.save_button)
        QShortcut(QKeySequence(Qt.Key_Space), self, activated=self.save_frame)

        pair_row = QHBoxLayout()
        pair_row.setSpacing(6)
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
        pair_hint.setObjectName("mutedText")
        pair_hint.setWordWrap(True)
        pair_hint.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        pair_hint.setMinimumWidth(0)
        pair_row.addStretch(1)
        self.stereo_button = QPushButton("双相机棋盘格外参…")
        self.stereo_button.clicked.connect(self.open_stereo_dialog)
        pair_row.addWidget(self.stereo_button)

        calibration_row = QHBoxLayout()
        calibration_row.setSpacing(6)
        calibration_row.addWidget(QLabel("棋盘格距 (mm)"))
        self.square_spin = QDoubleSpinBox()
        self.square_spin.setRange(0.01, 1000.0)
        self.square_spin.setDecimals(3)
        self.square_spin.setValue(args.square_mm)
        calibration_row.addWidget(self.square_spin)
        self.calibrate_button = QPushButton("一键生成内参")
        self.calibrate_button.clicked.connect(self.start_calibration)
        calibration_row.addWidget(self.calibrate_button)
        self.pose_toggle = QCheckBox("实时位姿")
        self.pose_toggle.setEnabled(False)
        self.pose_toggle.toggled.connect(self.on_pose_toggled)
        calibration_row.addWidget(self.pose_toggle)
        calibration_row.addStretch(1)

        intrinsics_row = QHBoxLayout()
        intrinsics_row.setSpacing(6)
        intrinsics_row.addWidget(QLabel("内参文件"))
        self.intrinsics_label = QLineEdit()
        self.intrinsics_label.setReadOnly(True)
        self.intrinsics_label.setPlaceholderText("连接相机后自动查找 intrinsics.json")
        intrinsics_row.addWidget(self.intrinsics_label, 1)
        self.find_intrinsics_button = QPushButton("查找已有内参")
        self.find_intrinsics_button.clicked.connect(self.choose_found_intrinsics)
        intrinsics_row.addWidget(self.find_intrinsics_button)
        self.intrinsics_button = QPushButton("浏览内参文件…")
        self.intrinsics_button.clicked.connect(self.choose_intrinsics)
        intrinsics_row.addWidget(self.intrinsics_button)

        gain_row = QHBoxLayout()
        gain_row.setSpacing(6)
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
        controls_layout.addLayout(camera_row)
        layout.addWidget(controls_panel)
        self.camera_tasks = QTabWidget()
        self.camera_tasks.setObjectName("workbenchTabs")
        for title, rows in (("采集与配对", (folder_row, pair_row)),
                            ("内参与棋盘位姿", (calibration_row, intrinsics_row)),
                            ("图像参数", (gain_row,))):
            pane = QWidget()
            pane_layout = QVBoxLayout(pane)
            pane_layout.setContentsMargins(12, 9, 12, 9)
            pane_layout.setSpacing(7)
            for row in rows:
                pane_layout.addLayout(row)
            if title == "采集与配对":
                pane_layout.addWidget(pair_hint)
            pane_layout.addStretch(1)
            self.camera_tasks.addTab(pane, title)
        self.camera_tasks.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Maximum)

        preview_panel = Panel(root, "visualPanel")
        preview_panel.setMinimumHeight(160)
        preview_panel.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        preview_layout = QVBoxLayout(preview_panel)
        preview_layout.setContentsMargins(12, 10, 12, 12)
        preview_layout.setSpacing(6)
        preview_layout.addWidget(SectionHeader("相机实时预览"))
        preview_panel.setToolTip("当前接收帧和可选棋盘位姿叠加；预览保持原始图像比例")

        self.preview_grid = QGridLayout()
        self.preview_grid.setContentsMargins(0, 0, 0, 0)
        self.preview_grid.setHorizontalSpacing(10)
        self.preview_grid.setVerticalSpacing(8)
        self.preview_grid.setColumnStretch(0, 1)
        self.preview_grid.setColumnStretch(1, 0)
        self.preview_grid.setRowStretch(0, 1)

        primary_video = QVBoxLayout()
        primary_video.setContentsMargins(0, 0, 0, 0)
        primary_video.setSpacing(4)
        self.primary_video_title = QLabel("")
        self.primary_video_title.setObjectName("previewTitle")
        self.primary_video_title.setAlignment(Qt.AlignCenter)
        self.primary_video_title.hide()
        primary_video.addWidget(self.primary_video_title)
        self.video_label = QLabel("等待相机画面")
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
        self.secondary_video_title = QLabel("")
        self.secondary_video_title.setObjectName("previewTitle")
        self.secondary_video_title.setAlignment(Qt.AlignCenter)
        secondary_video.addWidget(self.secondary_video_title)
        self.secondary_video_label = QLabel("等待第二台相机画面")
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
        self.secondary_video_panel.hide()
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
        self.pose_label = QLabel("位姿显示已关闭")
        self.pose_label.setObjectName("mutedText")
        self.pose_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.pose_label.setMinimumWidth(0)
        status_layout.addWidget(self.pose_label, 2)
        self.status_label = QLabel("就绪", status_strip)
        configure_readout(self.status_label)
        self.status_label.setSizePolicy(
            QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.status_label.setMinimumWidth(0)
        self.status_label.setWordWrap(True)
        # The same status is already visible in the persistent footer and log.
        self.status_label.hide()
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
        self.top_subtitle = top_subtitle
        top_layout.addWidget(top_subtitle)
        top_layout.addStretch(1)
        self.camera_chip = StatusChip("Camera", "待连接", top_bar, "camera")
        self.lidar_chip = StatusChip("LiDAR", "未启动", top_bar, "lidar")
        self.radar_chip = StatusChip("Radar", "未启动", top_bar, "radar")
        top_layout.addWidget(self.camera_chip)
        top_layout.addWidget(self.lidar_chip)
        top_layout.addWidget(self.radar_chip)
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
        self.page_buttons = []
        for index, name in enumerate((
                "总览", "相机调试", "毫米波雷达", "激光雷达",
                "FAST-Calib标定")):
            button = QPushButton(name)
            button.setObjectName("navButton")
            button.setCheckable(True)
            button.setMinimumHeight(44)
            button.setToolTip(name)
            button.setIcon(navigation_icon(index))
            button.setIconSize(QSize(20, 20))
            button.clicked.connect(lambda _checked, page=index: self.show_page(page))
            navigation.addWidget(button)
            self.page_buttons.append(button)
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
        self.lidar_page = LidarPage(self, log_bus=self.log_bus)
        self.pages.addWidget(_page_scroll_container(self.lidar_page))
        self.cam_lidar_page = Cam1At128pCalibPage(
            self, log_bus=self.log_bus,
            initial_session=args.cam1_at128p_session)
        self.pages.addWidget(_page_scroll_container(self.cam_lidar_page))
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
        self.overview_page.sensors_toggle_requested.connect(self.toggle_all_sensors)
        self.lidar_page.controller.status.connect(self.on_lidar_status)
        self.lidar_page.controller.active_changed.connect(
            lambda _active: self.update_sensor_statuses())
        self.lidar_page.presentation_changed.connect(self.update_sensor_statuses)
        self.cam_lidar_page.status.connect(self.set_status)
        self.cam_lidar_page.camera_frame.connect(self.overview_page.set_camera_frame)
        self.cam_lidar_page.devices_enumerated.connect(self.set_camera_devices)
        self.cam_lidar_page.active_changed.connect(
            lambda _active: self.update_sensor_statuses())
        self.cam_lidar_page.presentation_changed.connect(self.update_sensor_statuses)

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
        self.show_page(PAGE_OVERVIEW)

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
        self._sidebar_collapsed_override = not self._sidebar_collapsed
        self._apply_camera_controls_layout()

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
        for button, name in zip(self.page_buttons, (
                "总览", "相机调试", "毫米波雷达", "激光雷达", "FAST-Calib标定")):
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
        self.top_layout.setContentsMargins(
            8 if narrow_chrome else 16,
            5 if narrow_chrome else 7,
            8 if narrow_chrome else 16,
            5 if narrow_chrome else 7)
        self.top_layout.setSpacing(8 if narrow_chrome else 14)
        for chip in (self.camera_chip, self.lidar_chip, self.radar_chip):
            chip.setMinimumWidth(92 if narrow_chrome else 104)
        self.bottom_layout.setContentsMargins(
            10 if narrow_chrome else 20,
            5 if narrow_chrome else 6,
            10 if narrow_chrome else 20,
            5 if narrow_chrome else 6)
        # The page header repeats the persistent top-bar state.  On the
        # smallest supported desktop widths the page title gets priority.
        self.system_status.setVisible(logical_width >= 720)
        self.content_layout.setContentsMargins(
            8 if narrow_chrome else 16,
            8 if narrow_chrome else 12,
            8 if narrow_chrome else 16,
            8 if narrow_chrome else 12)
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
                "已连接", f"已连接 {len(camera_serials)} 台相机；实时帧状态见六路预览", "online")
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
        lidar = self.lidar_page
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
        lidar_detail = f"{source} · {detail or lidar_value}"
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
        QTimer.singleShot(0, self._apply_camera_controls_layout)
        titles = (
            "系统总览", "相机标定与采集", "ARS548 毫米波雷达",
            "激光雷达", "FAST-Calib标定")
        subtitles = (
            "六路相机同屏预览 · 双击画面进入相机工作台",
            "海康相机连接、图像采集、内参与双目外参标定",
            "角反检测、参考点管理与雷达到联合坐标系外参求解",
            "禾赛 AT128 点云采集、预览与设备端进程控制",
            "所选相机实时画面、AT128P 点云观测、ROI 检查和 FAST-Calib 外参求解",
        )
        self.page_title.setText(titles[index])
        self.page_subtitle.setText(subtitles[index])
        page_names = ("overview", "camera", "radar", "lidar", "cam_lidar")
        self.page_title.setProperty("page", page_names[index])
        self.page_kicker.setProperty("page", page_names[index])
        for widget in (self.page_title, self.page_kicker):
            widget.style().unpolish(widget)
            widget.style().polish(widget)
            widget.update()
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

    def drain_radar_driver_output(self):
        if self.radar_driver_process is not None:
            output = bytes(
                self.radar_driver_process.readAllStandardOutput()
            ).decode("utf-8", errors="replace").strip()
            if output:
                self.log_bus.append(output, LogSource.RADAR)

    def radar_driver_finished(self, exit_code, status):
        self.drain_radar_driver_output()
        self.radar_driver_process = None
        for process in (self.radar_process, self.radar_pointcloud_process):
            if process is not None and process.state() != QProcess.NotRunning:
                process.terminate()
        if exit_code != 0 and not self.radar_stopping:
            reason = "进程崩溃" if status == QProcess.CrashExit else f"退出码 {exit_code}"
            self.set_status(f"毫米波驱动异常退出：{reason}；详情见日志")
        self.radar_page.connect_button.setText("启动雷达驱动")
        self.update_sensor_statuses()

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
        self.radar_page.range_panel.set_detection(None)
        self.radar_page.range_panel.set_history([])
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
                self.log_bus.append(output, LogSource.RADAR)
        self.radar_reacquire_process = None
        if exit_code == 0:
            self.set_status("角反已重新捕获；请等待至少30帧后再采集稳定均值")
        else:
            self.set_status("重新捕获失败；请确认角反节点和服务正在运行")

    def stop_radar(self):
        self.radar_stopping = True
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
            frame_id = data.get("frame_id") or "continental"
            points = data.get("points") or []
            self.radar_page.pointcloud_view.set_source_label("RADAR", frame_id)
            self.radar_page.pointcloud_view.set_points(points)
            self.radar_page.pointcloud_view.set_stream_state("online")
            self.radar_page.pointcloud_frame.setText(
                f"{frame_id} · {len(points):,} 预览点")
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
        connected = self.camera is not None
        self.connect_button.setText("断开相机" if connected else "连接相机")
        self.connect_button.setEnabled(connected or (self.camera_combo.count() > 0 and
                                        len(self.connected_camera_serials()) < MAX_CAMERA_STREAMS))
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
        self.update_sensor_statuses()

    def set_camera_devices(self, cameras):
        """Use the latest successful enumeration, including FAST-Calib refreshes.

        Replace, do not merge snapshots: a disappeared camera must not be
        resurrected by an older page's cache. Open owners retain their identity.
        """
        current_serial = self.selected["serial"] if self.selected else self.camera_combo.currentData()
        self.cameras = list(cameras)
        self.camera_enumeration_error = ""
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
        self.update_controls()

    def refresh_cameras(self):
        if self.sdk is None:
            return
        try:
            self.set_camera_devices(enumerate_cameras(self.sdk))
            seen = unique_camera_serials(self.cameras)
            self.set_status(f"发现 {len(seen)} 台相机")
            if self.camera is not None and self.pair_toggle.isChecked() and self.secondary_camera is None:
                self.enable_dual_preview()
        except (RuntimeError, OSError) as exc:
            self.cameras = []
            self.camera_combo.clear()
            self.camera_enumeration_error = str(exc)
            self.set_status(f"枚举相机失败：{exc}")
        self.update_controls()

    def _radar_is_running(self):
        return any(process is not None and process.state() != QProcess.NotRunning
                   for process in (self.radar_probe_process, self.radar_driver_process,
                                   self.radar_process, self.radar_pointcloud_process))

    def refresh_sensor_toggle(self):
        cameras = self.connected_camera_serials()
        targets = set(unique_camera_serials(self.cameras)[:MAX_CAMERA_STREAMS])
        lidar = self.lidar_page.controller.active or self.cam_lidar_page.lidar_controller.active
        radar = self._radar_is_running()
        if not cameras and not lidar and not radar and not self._sensor_start_queue:
            self._all_sensors_requested = False
        enabled = self._all_sensors_requested or (
            bool(targets) and targets <= cameras and lidar and radar)
        button = self.overview_page.header.sensors_button
        button.setText("一键断开" if enabled else "一键启用")
        button.setProperty("disconnectSensors", enabled)
        button.setIcon(self.style().standardIcon(QStyle.SP_MediaStop if enabled else QStyle.SP_MediaPlay))
        button.setToolTip("断开全部传感器" if enabled else "启用六路相机、AT128 和 ARS548")
        button.setEnabled(not self._stopping_preview_workers and
                          not self.lidar_page.controller.stopping and
                          not self.cam_lidar_page.lidar_controller.stopping)

    def toggle_all_sensors(self):
        self.refresh_sensor_toggle()
        if self.overview_page.header.sensors_button.property("disconnectSensors"):
            self._sensor_start_timer.stop()
            self._sensor_start_queue.clear()
            self._all_sensors_requested = False
            for serial in list(self.preview_workers):
                self.stop_preview_camera(serial)
            self._clear_pair_capture()
            self.disconnect_camera()
            self.cam_lidar_page.disconnect_camera()
            self.cam_lidar_page.stop_preview()
            self.cam_lidar_page.lidar_controller.stop()
            self.lidar_page.rosbag.stop_record()
            self.lidar_page.controller.stop()
            self.stop_radar()
            self.set_status("已请求断开全部传感器")
        else:
            self.refresh_cameras()
            self._sensor_start_queue = deque(
                serial for serial in unique_camera_serials(self.cameras)[:MAX_CAMERA_STREAMS]
                if serial not in self.connected_camera_serials())
            self._all_sensors_requested = True
            if not (self.lidar_page.controller.active or self.cam_lidar_page.lidar_controller.active):
                self.lidar_page.start()
            if not self._radar_is_running():
                self.start_radar()
            if self._sensor_start_queue:
                self._sensor_start_timer.start()
            self.set_status("正在启用全部传感器；各设备状态显示在总览中")
        self.refresh_sensor_toggle()

    def _start_next_sensor_camera(self):
        if not self._sensor_start_queue:
            self._sensor_start_timer.stop()
            return
        serial = self._sensor_start_queue.popleft()
        if serial not in self.connected_camera_serials():
            self.toggle_overview_camera(serial)
        if not self._sensor_start_queue:
            self._sensor_start_timer.stop()
        self.refresh_sensor_toggle()

    def toggle_camera(self):
        if self.camera is None:
            self.connect_camera()
        else:
            self.disconnect_camera()

    def connected_camera_serials(self):
        serials = set(self.preview_workers) | set(self._stopping_preview_workers)
        for camera, selected in ((self.camera, self.selected),
                                 (self.secondary_camera, self.secondary_selected),
                                 (getattr(self.cam_lidar_page, "camera", None),
                                  getattr(self.cam_lidar_page, "camera_selected", None))):
            if camera is not None and selected is not None:
                serials.add(selected["serial"])
        return serials

    def start_preview_camera(self, serial):
        if serial in self.connected_camera_serials():
            self.set_status(f"相机 {serial} 已连接或正在关闭")
            return
        if len(self.connected_camera_serials()) >= MAX_CAMERA_STREAMS:
            self.set_status("六路相机已连接，请先断开一路")
            return
        try:
            selected = select_camera(self.cameras, serial)
        except RuntimeError as exc:
            self.set_status(f"未检测到相机 {serial}：{exc}")
            return
        worker = PreviewCameraWorker(self.sdk, selected, self)
        self.preview_workers[serial] = worker
        worker.frame_ready.connect(
            lambda emitted_serial, frame, source=worker:
            self._on_preview_frame(source, emitted_serial, frame))
        worker.stream_started.connect(
            lambda emitted_serial, source=worker: self._on_preview_started(source, emitted_serial))
        worker.stream_error.connect(
            lambda emitted_serial, message, source=worker:
            self._on_preview_error(source, emitted_serial, message))
        worker.finished.connect(lambda source=worker: self._on_preview_finished(source))
        worker.start()
        self.set_status(f"正在连接相机 {serial}")
        self.update_controls()

    def stop_preview_camera(self, serial, wait=False):
        worker = self.preview_workers.pop(serial, None)
        if worker is None:
            return True
        self._stopping_preview_workers[serial] = worker
        worker.request_stop()
        self.overview_page.clear_camera_frame(serial)
        self.update_controls()
        if wait:
            if not worker.wait(5000):
                self.set_status(f"相机 {serial} 仍在关闭，请稍后重试")
                return False
            self._stopping_preview_workers.pop(serial, None)
        return True

    def _on_preview_frame(self, worker, serial, frame):
        if self.preview_workers.get(serial) is worker and worker.active:
            self.overview_page.set_camera_frame(serial, frame)

    def _on_preview_started(self, worker, serial):
        if self.preview_workers.get(serial) is worker:
            self.set_status(f"已连接相机 {serial}")
            self.update_controls()

    def _on_preview_error(self, worker, serial, message):
        if self.preview_workers.get(serial) is worker:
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
        self.update_controls()

    def stop_all_preview_cameras(self):
        workers = list(self.preview_workers.values()) + list(self._stopping_preview_workers.values())
        for worker in workers:
            worker.request_stop()
        for worker in workers:
            worker.wait()
        self.preview_workers.clear()
        self._stopping_preview_workers.clear()

    def toggle_overview_camera(self, serial):
        if not serial:
            return
        calibration = self.cam_lidar_page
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
            self._clear_pair_capture()
            self.disable_dual_preview()
            self.set_status(f"已断开相机 {serial}")
        elif self.selected is not None and self.selected["serial"] == serial:
            self._clear_pair_capture()
            if self.secondary_camera is None:
                self.disconnect_camera()
            else:
                self._disconnect_primary_keep_secondary()
            self.set_status(f"已断开相机 {serial}")
        elif self.camera is None:
            index = self.camera_combo.findData(serial)
            if index < 0:
                self.refresh_cameras()
                index = self.camera_combo.findData(serial)
            if index < 0:
                self.set_status(f"未检测到相机 {serial}")
                return
            self._clear_pair_capture()
            self.camera_combo.setCurrentIndex(index)
            self.connect_camera()
        elif self.secondary_camera is None:
            self.enable_dual_preview(serial=serial)
        else:
            self.start_preview_camera(serial)
        self.update_controls()

    def _clear_pair_capture(self):
        self.pair_toggle.blockSignals(True)
        self.pair_toggle.setChecked(False)
        self.pair_toggle.blockSignals(False)
        self.pair_spin.setEnabled(False)
        self.update_directory_label()

    def _disconnect_primary_keep_secondary(self):
        # Transfer ownership before closing the old primary via the secondary cleanup.
        self.timer.stop()
        for primary, secondary in (
                ("camera", "secondary_camera"), ("selected", "secondary_selected"),
                ("trigger_original", "secondary_trigger_original"),
                ("primary_rate_before_dual", "secondary_rate_before_dual"),
                ("primary_packet_delay_before_dual", "secondary_packet_delay_before_dual")):
            old = getattr(self, primary)
            setattr(self, primary, getattr(self, secondary))
            setattr(self, secondary, old)
        self.intrinsics = None
        self.intrinsics_path = self.camera_intrinsics_paths.get(self.selected["serial"])
        self.pose_visualization = self.pose_future = None
        self.disable_dual_preview()
        self.camera_combo.setCurrentIndex(self.camera_combo.findData(self.selected["serial"]))
        try:
            self._refresh_primary_camera_controls()
        except (RuntimeError, OSError, ValueError, KeyError) as exc:
            self.set_status(f"相机继续采集，控件更新失败：{exc}")
        self.timer.start(50)
        self.update_directory_label()
        self.update_controls()

    def _refresh_primary_camera_controls(self):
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
        path = self.camera_intrinsics_paths.get(self.selected["serial"], self.intrinsics_path)
        self.intrinsics = None
        self.intrinsics_label.setText("当前相机尚未选择匹配内参")
        if path:
            try:
                self.set_intrinsics(path, self.selected, settings)
            except (RuntimeError, KeyError, ValueError) as exc:
                self.set_status(f"当前相机不能使用已选内参：{exc}")
        if self.intrinsics is None:
            candidates = find_intrinsics_files(self.selected, settings, self.output_dir)
            recommended = next((path for path, _ in candidates if "calibration_recommended" in str(path)), None)
            chosen = recommended or (candidates[0][0] if len(candidates) == 1 else None)
            if chosen is not None:
                self.set_intrinsics(chosen, self.selected, settings)
            elif candidates:
                self.set_status(f"找到 {len(candidates)} 份内参；点击“查找已有内参”选择")

    def connect_camera(self):
        serial = self.camera_combo.currentData()
        if self.sdk is None or not serial:
            self.set_status("请先选择相机")
            return
        if serial in self.connected_camera_serials() or len(self.connected_camera_serials()) >= MAX_CAMERA_STREAMS:
            self.set_status(f"相机 {serial} 已连接，或六路采集已满")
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
            verify_camera_identity(self.camera, self.sdk, serial)
            trigger = self.sdk.MVCC_ENUMVALUE()
            if self.camera.MV_CC_GetEnumValue("TriggerMode", trigger) == 0:
                self.trigger_original = int(trigger.nCurValue)
            check(self.camera.MV_CC_SetEnumValue("TriggerMode", self.sdk.MV_TRIGGER_MODE_OFF), "disable trigger")
            gain_auto = self.sdk.MVCC_ENUMVALUE()
            if self.camera.MV_CC_GetEnumValue("GainAuto", gain_auto) == 0 and gain_auto.nCurValue != 0:
                check(self.camera.MV_CC_SetEnumValue("GainAuto", 0), "disable automatic gain")
            self._refresh_primary_camera_controls()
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
        primary_serial = self.selected["serial"] if self.selected is not None else None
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
        if primary_serial:
            self.overview_page.clear_camera_frame(primary_serial)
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
        # Keep one shared responsive layout: one camera occupies the full
        # width, while two cameras divide the same row evenly.
        self.preview_grid.setColumnStretch(0, 1)
        self.preview_grid.setColumnStretch(1, 1 if enabled else 0)
        self.video_label.setMinimumWidth(0)
        self.secondary_video_label.setMinimumWidth(0)
        self.primary_video_title.setText(
            f"{camera_position(self.selected['serial'])}：{self.selected['serial']}" if self.selected else "")
        self.secondary_video_title.setText(
            f"{camera_position(self.secondary_selected['serial'])}：{self.secondary_selected['serial']}"
            if self.secondary_selected else "")
        self.primary_video_title.setVisible(enabled)
        self.secondary_video_panel.setVisible(enabled)
        for widget in (self.secondary_gain_label, self.secondary_gain_spin, self.secondary_gain_actual):
            widget.setVisible(enabled)
        self._apply_camera_controls_layout()
        if not enabled:
            self.secondary_video_label.clear()

    def enable_dual_preview(self, serial=None):
        if self.camera is None or self.secondary_camera is not None or (serial is None and not self.pair_toggle.isChecked()):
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
            selected = select_camera(self.cameras, serial or serials[0])
            if selected["serial"] in self.preview_workers:
                if not self.stop_preview_camera(selected["serial"], wait=True):
                    return
            elif selected["serial"] in self.connected_camera_serials():
                self.set_status(f"相机 {selected['serial']} 已在其他工作台连接")
                return
            elif len(self.connected_camera_serials()) >= MAX_CAMERA_STREAMS:
                self.set_status("六路相机已连接，请先断开一路")
                return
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
            verify_camera_identity(secondary, self.sdk, selected["serial"])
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
            self.timer.setInterval(round(1000 / DUAL_PREVIEW_FPS))
            self.timer.start()
            self.set_status(f"双相机预览：{self.selected['serial']} | {selected['serial']}，"
                            f"均限速 {DUAL_PREVIEW_FPS:g} fps，包间隔 {CAMERA_PACKET_DELAY_TICKS} ticks")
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
        secondary_serial = (self.secondary_selected["serial"]
                            if self.secondary_selected is not None else None)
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
        if secondary_serial:
            self.overview_page.clear_camera_frame(secondary_serial)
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
            self.overview_page.set_camera_frame(self.selected["serial"], frame)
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
                self.overview_page.set_camera_frame(self.secondary_selected["serial"], second_frame)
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
            label.contentsRect().size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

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
            self.folder_label.setToolTip("")
            return
        if self.selected is None:
            self.folder_label.setText(f"图片目录根路径：{capture_root(self.output_dir)}")
            self.folder_label.setToolTip(self.folder_label.text())
            return
        kind = "outside" if self.pair_toggle.isChecked() else "inside"
        try:
            folder = capture_directory(self.output_dir, self.selected["serial"], kind)
            self.folder_label.setText(f"图片保存目录：{folder}")
        except RuntimeError as exc:
            self.folder_label.setText(str(exc))
        self.folder_label.setToolTip(self.folder_label.text())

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
            self.log_bus.append(line, LogSource.CAMERA)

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
        self.camera_intrinsics_paths[intrinsics[0]["camera_serial"]] = path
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
            self.stereo_dialog = StereoCalibrationDialog(self, log_bus=self.log_bus)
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
        running_cam_lidar = (
            hasattr(self, "cam_lidar_page") and
            self.cam_lidar_page.has_running_processes()
        )
        if running_intrinsics or running_stereo or running_cam_lidar:
            answer = QMessageBox.question(
                self, "标定仍在进行",
                "退出将中断正在进行的标定或采集任务，确定退出吗？")
            if answer != QMessageBox.Yes:
                event.ignore()
                return
        self._sensor_start_timer.stop()
        self._sensor_start_queue.clear()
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
        self.lidar_page.shutdown()
        if hasattr(self, "cam_lidar_page"):
            self.cam_lidar_page.shutdown()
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
    parser.add_argument(
        "--cam1-at128p-session", type=Path,
        help="initial cam1-AT128P FAST-Calib session folder")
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
