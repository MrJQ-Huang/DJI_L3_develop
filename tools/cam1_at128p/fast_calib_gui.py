#!/usr/bin/python3
"""Small GUI front end for the reproducible FAST-Calib offline runner."""

import argparse
from pathlib import Path
import sys

from PyQt5.QtCore import QProcess, QProcessEnvironment, Qt
from PyQt5.QtWidgets import (
    QApplication, QFileDialog, QFormLayout, QFrame, QGridLayout, QHBoxLayout,
    QLabel, QLineEdit, QMainWindow, QMessageBox, QPushButton, QScrollArea,
    QSpinBox, QTabWidget, QTextEdit, QVBoxLayout, QWidget,
)

HERE = Path(__file__).resolve().parent
PROJECT_ROOT = HERE.parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from calibration_system.core.theme import apply_theme
from calibration_system.ui.icons import lab_brand_icon
from tools.cam1_at128p.camera_identity import validate_session_identity

# Keep startup independent of ROS; the runner loads ROS only in its subprocess.
# The adapter is the runner's existing default, not a second calibration config.
DEFAULT_ADAPTER = HERE / "fast_calib_offline"


class FastCalibWindow(QMainWindow):
    def __init__(self, session, intrinsics=None, serial=None):
        super().__init__()
        self.setWindowTitle("相机–AT128P FAST-Calib 外参求解")
        self.setWindowIcon(lab_brand_icon())
        available = QApplication.primaryScreen().availableGeometry()
        self.resize(min(980, available.width()), min(680, available.height()))
        self.setMinimumSize(560, 420)
        self.process = None
        self.operation = None
        self.result_path = None

        self.session = QLineEdit(str(session))
        self.intrinsics = QLineEdit(str(intrinsics) if intrinsics else "")
        self.intrinsics.setPlaceholderText("选择与采集相机序列号匹配的内参 JSON")
        self.serial = QLineEdit(str(serial or ""))
        self.serial.setPlaceholderText("留空时从会话与内参元数据核验")
        self.roi_source = QLineEdit(str(session / "calibration_results"))
        self.adapter = QLineEdit(str(DEFAULT_ADAPTER))
        self.holdout = QSpinBox()
        self.holdout.setRange(0, 50)
        self.holdout.setValue(6)

        form = QFormLayout()
        form.setRowWrapPolicy(QFormLayout.WrapLongRows)
        form.setFieldGrowthPolicy(QFormLayout.AllNonFixedFieldsGrow)
        form.setHorizontalSpacing(16)
        form.setVerticalSpacing(10)
        form.addRow("采集会话（含 scene_*）", self.path_row(self.session, "dir"))
        form.addRow("相机序列号", self.serial)
        form.addRow("相机内参 intrinsics.json", self.path_row(self.intrinsics, "file"))
        form.addRow("板面 ROI 辅助目录", self.path_row(self.roi_source, "dir"))
        form.addRow("FAST-Calib 离线适配器", self.path_row(self.adapter, "dir"))
        form.addRow("末尾留出验证组数", self.holdout)

        help_text = QLabel(
            "每组必须含 image.png、capture_result.json 和 at128p/*.db3。ROI 优先读取场景中的 "
            "fast_calib_roi.json，否则读取辅助目录下 NN/board.npz。官方 multi_scene.cpp "
            "只使用最后三个成功训练记录；结果不会自动发布 TF。")
        help_text.setWordWrap(True)
        help_text.setObjectName("mutedText")

        self.roi_button = QPushButton("生成/刷新板面 ROI")
        self.check_button = QPushButton("检查输入")
        self.run_button = QPushButton("开始 FAST-Calib 求解")
        self.run_button.setObjectName("primaryButton")
        self.stop_button = QPushButton("停止")
        self.stop_button.setObjectName("fastCalibDangerButton")
        self.stop_button.setEnabled(False)
        self.open_button = QPushButton("打开结果目录")
        self.open_button.setEnabled(False)
        buttons = QGridLayout()
        buttons.setHorizontalSpacing(8)
        buttons.setVerticalSpacing(8)
        for index, button in enumerate((self.roi_button, self.check_button,
                                        self.run_button, self.open_button, self.stop_button)):
            buttons.addWidget(button, index // 3, index % 3)
        for column in range(3):
            buttons.setColumnStretch(column, 1)

        self.log = QTextEdit()
        self.log.setObjectName("fastCalibLocalLog")
        self.log.setReadOnly(True)
        self.log.document().setMaximumBlockCount(3000)
        layout = QVBoxLayout()
        layout.setContentsMargins(18, 16, 18, 16)
        layout.setSpacing(12)
        title = QLabel("相机 × AT128P · 离线外参求解")
        title.setObjectName("pageTitle")
        title.setWordWrap(True)
        layout.addWidget(title)
        self.task_status = QLabel("工具就绪 · 确认输入后生成 ROI、检查并求解")
        self.task_status.setObjectName("readout")
        self.task_status.setWordWrap(True)
        layout.addWidget(self.task_status)
        self.tabs = QTabWidget()
        self.tabs.setDocumentMode(False)
        inputs = QWidget()
        input_layout = QVBoxLayout(inputs)
        input_layout.setContentsMargins(14, 14, 14, 14)
        input_layout.setSpacing(14)
        input_layout.addLayout(form)
        input_layout.addWidget(help_text)
        note = QLabel("输出为相机—激光雷达外参；不会自动发布 TF，也不代表车辆坐标系标定完成。")
        note.setObjectName("mutedText")
        note.setWordWrap(True)
        input_layout.addWidget(note)
        input_layout.addStretch(1)
        scroll = QScrollArea()
        scroll.setFrameShape(QFrame.NoFrame)
        scroll.setWidgetResizable(True)
        scroll.setWidget(inputs)
        self.tabs.addTab(scroll, "01  输入与 ROI")
        self.tabs.addTab(self.log, "02  任务输出")
        layout.addWidget(self.tabs, 1)
        layout.addLayout(buttons)
        container = QWidget()
        container.setLayout(layout)
        self.setCentralWidget(container)

        self.roi_button.clicked.connect(lambda: self.start("roi"))
        self.check_button.clicked.connect(lambda: self.start("check"))
        self.run_button.clicked.connect(lambda: self.start("solve"))
        self.stop_button.clicked.connect(self.stop)
        self.open_button.clicked.connect(self.open_result)

    def path_row(self, edit, kind):
        edit.setMinimumWidth(0)
        edit.setCursorPosition(0)
        edit.setToolTip(edit.text())
        edit.textChanged.connect(edit.setToolTip)
        row = QWidget()
        layout = QHBoxLayout(row)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(edit, 1)
        button = QPushButton("浏览…")
        button.clicked.connect(lambda: self.browse(edit, kind))
        layout.addWidget(button)
        return row

    def browse(self, edit, kind):
        initial = edit.text() or str(Path.home())
        if kind == "file":
            selected, _ = QFileDialog.getOpenFileName(self, "选择 intrinsics.json", initial, "JSON (*.json)")
        else:
            selected = QFileDialog.getExistingDirectory(self, "选择文件夹", initial)
        if selected:
            edit.setText(selected)

    def command(self, operation):
        identity_args = ["--serial", self.serial.text().strip()] if self.serial.text().strip() else []
        if operation in ("roi", "roi_auto"):
            return [
                str(HERE / "board_roi_extractor.py"), "all",
                "--session", self.session.text(), "--intrinsics", self.intrinsics.text(),
                "--output", self.roi_source.text(), *identity_args,
            ]
        command = [
            str(HERE / "fast_calib_runner.py"), "--session", self.session.text(),
            "--intrinsics", self.intrinsics.text(), "--roi-source", self.roi_source.text(),
            "--adapter", self.adapter.text(), "--holdout", str(self.holdout.value()), *identity_args,
        ]
        if operation == "check":
            command.append("--dry-run")
        return command

    def missing_roi_indices(self):
        try:
            session = Path(self.session.text()).expanduser().resolve()
            roi_source = Path(self.roi_source.text()).expanduser().resolve()
        except OSError:
            return []
        missing = []
        for index, scene in enumerate(sorted(item for item in session.glob("scene_*") if item.is_dir()), 1):
            if not (scene / "fast_calib_roi.json").is_file() and not (roi_source / f"{index:02d}" / "board.npz").is_file():
                missing.append(index)
        return missing

    def scene_count(self):
        try:
            return len([item for item in Path(self.session.text()).expanduser().iterdir()
                        if item.is_dir() and item.name.startswith("scene_")])
        except OSError:
            return 0

    def start(self, operation):
        if self.process is not None:
            return
        try:
            if not self.intrinsics.text().strip():
                raise RuntimeError("请先选择与采集相机匹配的内参 JSON，不能沿用另一台相机内参")
            validate_session_identity(self.session.text(), self.intrinsics.text(),
                                      self.serial.text().strip() or None)
        except RuntimeError as exc:
            QMessageBox.warning(self, "相机身份检查未通过", str(exc))
            return
        if operation == "solve":
            missing = self.missing_roi_indices()
            if missing:
                QMessageBox.information(
                    self, "先生成板面 ROI",
                    "以下组缺少板面 ROI：" + ", ".join(map(str, missing)) + "。\n\n"
                    "现在将自动执行 ROI 提取；完成后请检查每组 planes.png 和 holes.png，"
                    "确认标定板与四个圆孔均正确，再点击‘开始 FAST-Calib 求解’。")
                self.start("roi_auto")
                return
            if self.scene_count() <= 12 and self.holdout.value() > 0:
                self.holdout.setValue(0)
                QMessageBox.information(
                    self, "已调整验证组数",
                    "当前只有前 12 组求解候选数据。已将末尾留出验证组数设为 0；\n"
                    "采完第 13～18 组后，再设为 6 进行独立验证。")
                return
        self.result_path = None
        self.open_button.setEnabled(False)
        self.log.clear()
        messages = {
            "roi": "正在自动提取板面 ROI；完成后必须人工检查各组 planes.png 和 holes.png…",
            "roi_auto": "检测到缺失 ROI，正在自动提取；完成后请检查各组 planes.png 和 holes.png…",
            "check": "正在检查…",
            "solve": "正在运行 FAST-Calib；请勿移动或删除采集目录…",
        }
        self.log.append(messages[operation])
        self.task_status.setText(messages[operation])
        self.tabs.setCurrentIndex(1)
        process = QProcess(self)
        process.setProgram("/usr/bin/python3")
        process.setArguments(self.command(operation))
        environment = QProcessEnvironment.systemEnvironment()
        environment.insert("OPENBLAS_NUM_THREADS", "1")
        # MVS adds its bundled, older libusb to LD_LIBRARY_PATH while the
        # camera preview is running.  PCL then loads that library first and
        # cannot resolve libusb_set_option.  Keep ROS paths but omit MVS here.
        ld_path = environment.value("LD_LIBRARY_PATH")
        environment.insert(
            "LD_LIBRARY_PATH",
            ":".join(part for part in ld_path.split(":") if "/MVS-" not in part),
        )
        process.setProcessEnvironment(environment)
        process.setProcessChannelMode(QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(self.read_output)
        process.finished.connect(self.finished)
        self.process = process
        self.operation = operation
        self.roi_button.setEnabled(False)
        self.check_button.setEnabled(False)
        self.run_button.setEnabled(False)
        self.stop_button.setEnabled(True)
        process.start()

    def read_output(self):
        if self.process is None:
            return
        text = bytes(self.process.readAllStandardOutput()).decode("utf-8", errors="replace")
        for line in text.splitlines():
            self.log.append(line)
            if line.startswith("RESULT_JSON "):
                self.result_path = Path(line[len("RESULT_JSON "):].strip())

    def finished(self, code, _status):
        self.read_output()
        operation = self.operation
        if code == 0 and operation == "roi_auto":
            self.log.append("\nROI 已生成。请检查各组 planes.png 和 holes.png，再点击‘开始 FAST-Calib 求解’。")
        else:
            self.log.append("\n完成。" if code == 0 else f"\n失败，退出码 {code}。请查看上方最后一条 ERROR 和各组 run.log。")
        self.process = None
        self.operation = None
        self.task_status.setText("任务完成 · 请查看输出并检查结果" if code == 0
                                 else f"任务失败 · 退出码 {code}，请检查任务输出")
        self.roi_button.setEnabled(True)
        self.check_button.setEnabled(True)
        self.run_button.setEnabled(True)
        self.stop_button.setEnabled(False)
        self.open_button.setEnabled(self.result_path is not None and self.result_path.exists())

    def stop(self):
        process = self.process
        if process is not None:
            process.terminate()
            if not process.waitForFinished(3000):
                process.kill()

    def open_result(self):
        if self.result_path:
            QProcess.startDetached("xdg-open", [str(self.result_path.parent)])

    def closeEvent(self, event):
        if self.process is not None:
            answer = QMessageBox.question(self, "求解仍在运行", "关闭会中止当前求解，确定吗？")
            if answer != QMessageBox.Yes:
                event.ignore()
                return
            self.stop()
        event.accept()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session", type=Path, required=True)
    parser.add_argument("--intrinsics", type=Path, help="匹配采集相机的内参文件；GUI不默认使用历史cam1内参")
    parser.add_argument("--serial", help="预期相机序列号；必须匹配会话及内参")
    args = parser.parse_args()
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps, True)
    app = QApplication(sys.argv[:1])
    apply_theme(app)
    app.setWindowIcon(lab_brand_icon())
    window = FastCalibWindow(args.session.expanduser().resolve(), args.intrinsics, args.serial)
    window.show()
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())
