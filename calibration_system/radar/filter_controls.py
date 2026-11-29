"""Manual corner-detector settings; edits remain drafts until applied."""
from PyQt5.QtCore import pyqtSignal
from PyQt5.QtWidgets import (
    QComboBox, QDoubleSpinBox, QFormLayout, QHBoxLayout, QLabel, QPushButton,
    QSizePolicy, QStyle, QVBoxLayout, QWidget,
)

from .filter_parameters import DETECTION_MODES, FILTER_PARAMETERS, validate_filter_parameters


class CornerFilterControls(QWidget):
    apply_requested = pyqtSignal()
    read_requested = pyqtSignal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.ready = False
        self.busy = False
        self.applied = None
        layout = QVBoxLayout(self)
        layout.setContentsMargins(10, 10, 10, 10)
        self.form_widget = QWidget()
        form = QFormLayout(self.form_widget)
        form.setContentsMargins(0, 0, 0, 0)
        form.setRowWrapPolicy(QFormLayout.WrapLongRows)
        form.setFieldGrowthPolicy(QFormLayout.AllNonFixedFieldsGrow)
        self.mode = QComboBox()
        for value, label in DETECTION_MODES.items():
            self.mode.addItem(label, value)
        self.mode.setToolTip("室内抑制疑似墙面与同方向后景；室外按强反射排序。点击应用后生效并保存。")
        self.mode.currentIndexChanged.connect(self._edited)
        form.addRow("检测环境", self.mode)
        self.inputs = {}
        for name, (label, default, low, high) in FILTER_PARAMETERS.items():
            spin = QDoubleSpinBox()
            spin.setRange(low, high)
            spin.setDecimals(3)
            spin.setSingleStep(0.1 if name.endswith("_m") else 1.0)
            spin.setValue(default)
            spin.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
            spin.valueChanged.connect(self._edited)
            form.addRow(label, spin)
            self.inputs[name] = spin
        self.inputs["expected_range_m"].setSpecialValueText("无优先距离")
        self.inputs["expected_range_m"].setToolTip(
            "0 仅关闭距离优先提示，不取消最小/最大距离限制，也不代表自动识别角反；"
            "附近无候选时可回退到硬范围内其他候选。")
        self.inputs["elevation_min_deg"].setToolTip("角反高于雷达时通常为正俯仰角；上下限共同决定筛选范围。")
        layout.addWidget(self.form_widget)
        actions = QHBoxLayout()
        self.read_button = QPushButton()
        self.read_button.setIcon(self.style().standardIcon(QStyle.SP_BrowserReload))
        self.read_button.setToolTip("读取节点当前参数，替换未应用的编辑")
        self.read_button.setAccessibleName("读取角反参数")
        self.read_button.clicked.connect(self.read_requested)
        actions.addWidget(self.read_button)
        self.apply_button = QPushButton("应用并重新捕获")
        self.apply_button.setObjectName("primaryButton")
        self.apply_button.setToolTip("应用并回读确认后保存到本机配置；重启雷达自动加载。")
        self.apply_button.clicked.connect(self.apply_requested)
        actions.addWidget(self.apply_button, 1)
        layout.addLayout(actions)
        self.status = QLabel("尚未读取节点参数")
        self.status.setWordWrap(True)
        self.status.setObjectName("mutedText")
        layout.addWidget(self.status)
        layout.addStretch(1)
        self.set_busy(False)

    def values(self):
        return validate_filter_parameters({**{name: spin.value() for name, spin in self.inputs.items()},
                                           "detection_mode": self.mode.currentData()})

    def set_values(self, values):
        values = validate_filter_parameters(values)
        for name in self.inputs:
            value = values[name]
            spin = self.inputs[name]
            spin.blockSignals(True)
            spin.setValue(value)
            spin.blockSignals(False)
        self.mode.blockSignals(True)
        self.mode.setCurrentIndex(self.mode.findData(values["detection_mode"]))
        self.mode.blockSignals(False)
        self.applied = values
        self.ready = True
        self.status.setText("已读取节点参数")
        self.set_busy(self.busy)

    def _edited(self):
        if self.ready:
            self.status.setText("有未应用的修改")

    def set_busy(self, busy):
        self.busy = bool(busy)
        self.form_widget.setEnabled(self.ready and not self.busy)
        self.read_button.setEnabled(not self.busy)
        self.apply_button.setEnabled(self.ready and not self.busy)

    def invalidate(self):
        self.ready = False
        self.applied = None
        self.status.setText("尚未读取节点参数")
        self.set_busy(False)
