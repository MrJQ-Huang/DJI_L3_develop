"""Qt dialog for paired chessboard extrinsic calibration."""

import json
from pathlib import Path
import sys
import time

from PyQt5.QtCore import QProcess, Qt, QTimer
from PyQt5.QtWidgets import (QDialog, QDoubleSpinBox, QFileDialog, QFormLayout, QFrame, QGridLayout,
                             QHBoxLayout, QLabel, QLineEdit, QPlainTextEdit,
                             QPushButton, QScrollArea, QSizePolicy, QVBoxLayout, QWidget)

from calibration_system.ui.components import (
    Panel, SectionHeader, SharedLogProxy, configure_readout)
from calibration_system.ui.shared_logging import LogSource


class StereoCalibrationDialog(QDialog):
    def __init__(self, camera_window, log_bus=None):
        super().__init__(camera_window)
        self.camera_window = camera_window
        self.log_bus = log_bus
        self.process = None
        self.output = None
        self._input_columns = None
        self.setWindowTitle("双相机棋盘格外参标定")
        self.setSizeGripEnabled(True)
        self.setMinimumSize(520, 360)
        screen = self.screen()
        available = screen.availableGeometry() if screen is not None else None
        self.resize(min(1040, int(available.width() * .9)) if available else 1040,
                    min(720, int(available.height() * .9)) if available else 720)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(18, 16, 18, 16)
        layout.setSpacing(12)
        layout.addWidget(SectionHeader("双相机外参", "配对图片 + 独立内参 → 相机间旋转与平移"))

        self.scroll = QScrollArea(self)
        self.scroll.setObjectName("pageScrollArea")
        self.scroll.setWidgetResizable(True)
        self.scroll.setFrameShape(QFrame.NoFrame)
        self.scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        content = QWidget()
        self.scroll.setWidget(content)
        content_layout = QVBoxLayout(content)
        content_layout.setContentsMargins(0, 0, 6, 0)
        content_layout.setSpacing(12)
        layout.addWidget(self.scroll, 1)

        hint = QLabel("配对采集要求：同一组内固定棋盘，两台相机各拍一张后再移动棋盘并切换组号。"
                      "运动中的棋盘需要双相机同步触发，手动填写相同组号不等于同步。建议采集 10～20 组不同棋盘位姿。")
        hint.setWordWrap(True)
        hint.setObjectName("mutedText")
        content_layout.addWidget(hint)

        self.input_host = QWidget(content)
        self.input_grid = QGridLayout(self.input_host)
        self.input_grid.setContentsMargins(0, 0, 0, 0)
        self.input_grid.setSpacing(12)
        self.camera_panels = []
        self.folders = []
        self.intrinsics = []
        for index in range(2):
            panel = Panel(self.input_host)
            panel_layout = QVBoxLayout(panel)
            panel_layout.setContentsMargins(14, 12, 14, 12)
            panel_layout.setSpacing(8)
            header = QHBoxLayout()
            header.addWidget(SectionHeader(f"相机 {index + 1}", f"cam{index + 1} · 图片与内参保持一致"), 1)
            use_current = QPushButton("填入已连接相机")
            use_current.clicked.connect(lambda _checked=False, i=index: self.use_current(i))
            header.addWidget(use_current)
            panel_layout.addLayout(header)

            folder_header = QHBoxLayout()
            folder_header.addWidget(QLabel("配对图片目录"))
            folder_header.addStretch(1)
            choose_folder = QPushButton("选择目录")
            choose_folder.clicked.connect(lambda _checked=False, i=index: self.choose_folder(i))
            folder_header.addWidget(choose_folder)
            panel_layout.addLayout(folder_header)
            folder = QLineEdit()
            folder.setReadOnly(True)
            folder.setMinimumWidth(0)
            folder.setPlaceholderText("选择该相机的配对图片文件夹")
            folder.textChanged.connect(folder.setToolTip)
            self.folders.append(folder)
            panel_layout.addWidget(folder)

            intrinsic_header = QHBoxLayout()
            intrinsic_header.addWidget(QLabel("相机内参"))
            intrinsic_header.addStretch(1)
            choose_intrinsics = QPushButton("选择 JSON")
            choose_intrinsics.clicked.connect(lambda _checked=False, i=index: self.choose_intrinsics(i))
            intrinsic_header.addWidget(choose_intrinsics)
            panel_layout.addLayout(intrinsic_header)
            intrinsics = QLineEdit()
            intrinsics.setReadOnly(True)
            intrinsics.setMinimumWidth(0)
            intrinsics.setPlaceholderText("intrinsics.json")
            intrinsics.textChanged.connect(intrinsics.setToolTip)
            self.intrinsics.append(intrinsics)
            panel_layout.addWidget(intrinsics)
            self.camera_panels.append(panel)
        content_layout.addWidget(self.input_host)

        options_panel = Panel(content)
        options_layout = QVBoxLayout(options_panel)
        options_layout.setContentsMargins(14, 12, 14, 12)
        options_layout.setSpacing(8)
        options_layout.addWidget(SectionHeader("求解参数"))
        options = QFormLayout()
        options.setRowWrapPolicy(QFormLayout.WrapLongRows)
        options.setFieldGrowthPolicy(QFormLayout.AllNonFixedFieldsGrow)
        self.square_spin = QDoubleSpinBox()
        self.square_spin.setRange(0.01, 1000)
        self.square_spin.setDecimals(3)
        self.square_spin.setValue(camera_window.square_spin.value())
        self.square_spin.setSuffix(" mm")
        options.addRow("实测方格边长", self.square_spin)
        self.angle_spin = QDoubleSpinBox()
        self.angle_spin.setRange(0, 180)
        self.angle_spin.setDecimals(1)
        self.angle_spin.setValue(60)
        self.angle_spin.setSuffix(" °")
        options.addRow("预期水平夹角", self.angle_spin)
        options_layout.addLayout(options)
        content_layout.addWidget(options_panel)

        result_panel = Panel(content)
        result_layout = QVBoxLayout(result_panel)
        result_layout.setContentsMargins(14, 12, 14, 12)
        result_layout.setSpacing(8)
        result_layout.addWidget(SectionHeader("标定结果", "相机间外参，不代表车辆坐标系外参"))
        self.result_label = QLabel("尚未计算 · 选择两组输入后开始求解")
        configure_readout(self.result_label)
        self.result_label.setWordWrap(True)
        self.result_label.setMinimumWidth(0)
        self.result_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        result_layout.addWidget(self.result_label)
        content_layout.addWidget(result_panel)
        if log_bus is None:
            self.log = QPlainTextEdit()
            self.log.setReadOnly(True)
            self.log.setObjectName("logView")
            self.log.setMinimumHeight(110)
            self.log.setMaximumHeight(180)
            content_layout.addWidget(self.log)
        else:
            self.log = SharedLogProxy(log_bus, LogSource.CAMERA)
            log_hint = QLabel("运行输出显示在主窗口「相机」日志中")
            log_hint.setObjectName("mutedText")
            content_layout.addWidget(log_hint)
        content_layout.addStretch(1)

        footer = QHBoxLayout()
        self.task_status = QLabel("就绪")
        self.task_status.setObjectName("mutedText")
        self.task_status.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.task_status.setWordWrap(True)
        footer.addWidget(self.task_status, 1)
        close_button = QPushButton("关闭")
        close_button.clicked.connect(self.reject)
        footer.addWidget(close_button)
        self.run_button = QPushButton("计算双相机外参")
        self.run_button.setObjectName("primaryButton")
        self.run_button.clicked.connect(self.start)
        footer.addWidget(self.run_button)
        layout.addLayout(footer)
        self._apply_input_layout()

    def _apply_input_layout(self):
        columns = 2 if self.scroll.viewport().width() >= 820 else 1
        if self._input_columns == columns:
            return
        self._input_columns = columns
        while self.input_grid.count():
            self.input_grid.takeAt(0)
        for column in range(2):
            self.input_grid.setColumnStretch(column, 1 if column < columns else 0)
        for index, panel in enumerate(self.camera_panels):
            self.input_grid.addWidget(panel, index // columns, index % columns)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if hasattr(self, "scroll"):
            # The scroll viewport receives its geometry after the dialog's
            # resize event, including the very first show on a large screen.
            QTimer.singleShot(0, self._apply_input_layout)

    def choose_folder(self, index):
        current = self.folders[index].text()
        start = str(Path(current).parent if current else Path.home() / "桌面")
        name = QFileDialog.getExistingDirectory(
            self, f"选择相机 {index + 1} 的外参配对照片文件夹", start,
            options=QFileDialog.ShowDirsOnly | QFileDialog.DontUseNativeDialog)
        if name:
            self.folders[index].setText(name)

    def choose_intrinsics(self, index):
        start = self.intrinsics[index].text() or str(Path.home())
        name, _ = QFileDialog.getOpenFileName(self, f"选择相机 {index + 1} 的 intrinsics.json",
                                              start, "内参文件 (intrinsics.json);;JSON (*.json)")
        if name:
            self.intrinsics[index].setText(name)

    def use_current(self, index):
        window = self.camera_window
        if window.selected is None or window.output_dir is None:
            self.log.appendPlainText("请先在主界面连接相机并选择该相机的图片文件夹")
            return
        target = f"cam{index + 1}"
        selected = next((item for item in (window.selected, window.secondary_selected)
                         if item is not None and window.camera_position(item["serial"]) == target), None)
        if selected is None:
            self.log.appendPlainText(f"{target} 尚未连接；请手动选择它的照片目录和内参")
            return
        self.folders[index].setText(str(window.pair_directory(selected)))
        intrinsic_path = window.matching_intrinsics_path(selected)
        if intrinsic_path is not None:
            self.intrinsics[index].setText(str(intrinsic_path))
        else:
            self.log.appendPlainText(f"{target} 尚未找到匹配内参；请点击“选择 intrinsics.json”")

    def start(self):
        if self.process is not None and self.process.state() != QProcess.NotRunning:
            return
        paths = [field.text().strip() for field in self.folders + self.intrinsics]
        if any(not path for path in paths):
            self.task_status.setText("输入未齐全 · 需要两台相机各自的图片和内参")
            self.log.appendPlainText("请填齐两台相机各自的图片文件夹和 intrinsics.json")
            return
        if not all(Path(path).exists() for path in paths):
            self.task_status.setText("输入不可用 · 请检查目录和内参文件")
            self.log.appendPlainText("某个图片文件夹或内参文件不存在")
            return
        if Path(paths[0]).resolve() == Path(paths[1]).resolve():
            self.task_status.setText("输入冲突 · 两台相机不能使用同一图片目录")
            self.log.appendPlainText("两台相机必须使用不同的图片文件夹")
            return
        stamp = time.strftime("%Y%m%d_%H%M%S")
        base = Path(paths[0]).resolve() / f"stereo_{stamp}"
        self.output = base
        suffix = 2
        while self.output.exists():
            self.output = Path(f"{base}_{suffix}")
            suffix += 1
        arguments = ["-m", "calibration_system.camera.stereo_calibration",
                     "--camera1-images", paths[0], "--camera2-images", paths[1],
                     "--intrinsics1", paths[2], "--intrinsics2", paths[3],
                     "--square-mm", str(self.square_spin.value()),
                     "--expected-angle-deg", str(self.angle_spin.value()),
                     "--output", str(self.output)]
        self.process = QProcess(self)
        self.process.setProcessChannelMode(QProcess.MergedChannels)
        self.process.readyReadStandardOutput.connect(self.read_output)
        self.process.finished.connect(self.calibration_finished)
        self.process.errorOccurred.connect(self.error)
        if self.log_bus is None:
            self.log.clear()
        self.log.appendPlainText(f"正在计算，结果目录：{self.output}")
        self.process.start(sys.executable, arguments)
        self.run_button.setEnabled(False)
        self.task_status.setText("正在求解 · 请查看任务日志")

    def read_output(self):
        if self.process is not None:
            output = bytes(self.process.readAllStandardOutput()).decode("utf-8", errors="replace")
            self.log.appendPlainText(output.rstrip())

    def error(self, _error):
        self.log.appendPlainText(f"程序错误：{self.process.errorString()}")
        self.task_status.setText("求解进程异常 · 请查看日志")
        self.run_button.setEnabled(True)

    def calibration_finished(self, exit_code, _status):
        self.read_output()
        path = self.output / "extrinsics.json"
        if exit_code == 0 and path.is_file():
            self.task_status.setText("求解完成 · 请检查标定结果")
            data = json.loads(path.read_text(encoding="utf-8"))
            self.result_label.setText(
                f"外参：{path}\n有效 {data['used_pairs']} 组；RMS {data['stereo_rms_px']:.3f} px；"
                f"基线 {data['baseline_mm']:.1f} mm；偏航角 {data['yaw_about_camera_y_deg']:.2f}°")
        else:
            self.task_status.setText("求解未完成 · 请检查输入和日志")
            review = self.output / "pair_review.json"
            if review.is_file():
                self.result_label.setText(f"配对一致性检查未通过；未生成可用外参。检查 {review}")
            else:
                self.result_label.setText("外参计算失败；请查看下方日志")
        self.run_button.setEnabled(True)
