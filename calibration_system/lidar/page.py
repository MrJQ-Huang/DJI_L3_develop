"""Independent AT128 page: no camera/radar lifecycle coupling."""
from PyQt5.QtWidgets import (QFileDialog, QFormLayout, QHBoxLayout, QLabel,
                            QLineEdit, QPlainTextEdit, QPushButton, QSpinBox,
                            QVBoxLayout, QWidget)
from .controller import DRIVER_ROOT, LidarController
from .view import PointCloudView


class LidarPage(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.controller = LidarController(self)
        layout = QVBoxLayout(self)
        title = QLabel("AT128 激光雷达调试")
        title.setObjectName("sectionTitle")
        layout.addWidget(title)
        settings = QFormLayout()
        self.device_ip = QLineEdit("192.168.1.202")
        self.host_ip = QLineEdit("192.168.1.88")
        self.port = QSpinBox()
        self.port.setRange(1, 65535)
        self.port.setValue(2369)
        self.source_port = QSpinBox()
        self.source_port.setRange(0, 65535)
        self.source_port.setValue(10000)
        self.source_port.setSpecialValueText("不限定")
        self.correction = QLineEdit(str(DRIVER_ROOT / "SDK/correction/angle_correction/AT128P_192.168.1.202_Angle_Correction.dat"))
        self.choose = QPushButton("选择校正文件")
        self.choose.clicked.connect(self.choose_correction)
        correction_row = QHBoxLayout()
        correction_row.addWidget(self.correction, 1)
        correction_row.addWidget(self.choose)
        network = QHBoxLayout()
        for label, control in (("设备 IP", self.device_ip), ("本机 IP", self.host_ip),
                               ("UDP 端口", self.port), ("点云源端口", self.source_port)):
            network.addWidget(QLabel(label))
            network.addWidget(control)
        layout.addLayout(network)
        settings.addRow("角度校正", correction_row)
        layout.addLayout(settings)
        actions = QHBoxLayout()
        self.start_button = QPushButton("启动激光雷达")
        self.start_button.setObjectName("primaryButton")
        self.stop_button = QPushButton("停止采集")
        self.stop_button.setEnabled(False)
        self.reset_button = QPushButton("重置视角")
        for button in (self.start_button, self.stop_button, self.reset_button):
            actions.addWidget(button)
        actions.addStretch(1)
        layout.addLayout(actions)
        self.state = QLabel("激光雷达未启动")
        self.stats = QLabel("点云：—")
        layout.addWidget(self.state)
        layout.addWidget(self.stats)
        self.view = PointCloudView()
        layout.addWidget(self.view, 1)
        note = QLabel("源端口默认过滤 10000；预览最多 12,000 点 / 5 Hz，按空间分布抽样并显示强度；完整有效点云发布到 /hesai/points。停止仅结束电脑端采集。")
        note.setWordWrap(True)
        layout.addWidget(note)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(150)
        self.log.setMaximumHeight(100)
        layout.addWidget(self.log)
        self.start_button.clicked.connect(self.start)
        self.stop_button.clicked.connect(self.controller.stop)
        self.reset_button.clicked.connect(self.view.reset_view)
        self.controller.status.connect(self.state.setText)
        self.controller.log.connect(self.log.appendPlainText)
        self.controller.frame.connect(self.show_frame)
        self.controller.active_changed.connect(self.set_active)

    def choose_correction(self):
        path, _ = QFileDialog.getOpenFileName(self, "选择此雷达的角度校正文件", self.correction.text(), "校正文件 (*.dat *.csv);;全部文件 (*)")
        if path:
            self.correction.setText(path)

    def start(self):
        self.controller.start(self.device_ip.text().strip(), self.host_ip.text().strip(),
                              self.port.value(), self.source_port.value(),
                              self.correction.text().strip())

    def set_active(self, active):
        self.start_button.setEnabled(not active)
        self.stop_button.setEnabled(active)
        for widget in (self.device_ip, self.host_ip, self.port, self.source_port,
                       self.correction, self.choose):
            widget.setEnabled(not active)

    def show_frame(self, frame):
        self.view.set_points(frame.get("points", []))
        if frame.get("stale"):
            self.stats.setText("点云：—（无实时数据）")
        else:
            self.stats.setText(f"频率 {frame.get('rate', 0):.1f} Hz  |  有效点 {frame.get('valid', 0):,} / 原始点 {frame.get('raw', 0):,}  |  坐标系 hesai_lidar")

    def shutdown(self):
        self.controller.shutdown()
