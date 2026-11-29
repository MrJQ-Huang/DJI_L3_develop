"""Independent left/right debug controls; calibration lives on its own page."""
from PyQt5.QtCore import Qt
from PyQt5.QtGui import QKeySequence
from PyQt5.QtWidgets import (QComboBox, QDoubleSpinBox, QGridLayout, QHBoxLayout,
    QLabel, QPushButton, QShortcut, QSizePolicy, QSlider, QTabWidget, QVBoxLayout, QWidget)

from .components import Panel


def build_debug_controls(window, root, layout):
    w = window
    controls = Panel(root)
    columns = QGridLayout(controls)
    columns.setContentsMargins(12, 8, 12, 8)
    columns.setHorizontalSpacing(12)
    w.refresh_button = QPushButton("刷新相机设备")
    w.refresh_button.setToolTip("仅发现设备，不打开相机、不启动激光或毫米波雷达")
    w.refresh_button.clicked.connect(w.request_camera_discovery)
    for index, name in enumerate(("左路", "右路")):
        pane = QWidget()
        rows = QVBoxLayout(pane)
        rows.setContentsMargins(0, 0, 0, 0)
        rows.setSpacing(6)
        selection = QHBoxLayout()
        selection.addWidget(QLabel(name + "设备"))
        combo = QComboBox()
        combo.setMinimumWidth(0)
        combo.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        combo.currentIndexChanged.connect(lambda i, c=combo: c.setToolTip(str(c.itemData(i, Qt.ToolTipRole) or "")))
        selection.addWidget(combo, 1)
        rows.addLayout(selection)
        actions = QHBoxLayout()
        connect = QPushButton("连接相机")
        connect.setObjectName("primaryButton")
        connect.setAccessibleName(name + "连接或断开相机")
        save = QPushButton("保存" + name + "图片")
        save.setToolTip("保存此路完整原图与JSON；普通调试采集，不作为标定组")
        actions.addWidget(connect)
        actions.addWidget(save)
        if index == 1:
            actions.addWidget(w.refresh_button)
        actions.addStretch(1)
        rows.addLayout(actions)
        columns.addWidget(pane, 0, index)
        columns.setColumnStretch(index, 1)
        if index == 0:
            w.camera_combo, w.connect_button, w.save_button = combo, connect, save
            connect.clicked.connect(w.toggle_camera)
        else:
            w.secondary_camera_combo, w.secondary_connect_button, w.secondary_save_button = combo, connect, save
            connect.clicked.connect(w.toggle_secondary_camera)
        save.clicked.connect(lambda checked=False, lane=index: w.save_frame(lane))
    layout.addWidget(controls)
    QShortcut(QKeySequence(Qt.Key_Space), w, activated=w.save_frame)

    w.camera_tasks = QTabWidget()
    w.camera_tasks.setObjectName("workbenchTabs")
    save_page = QWidget()
    save_layout = QVBoxLayout(save_page)
    save_layout.setContentsMargins(12, 8, 12, 8)
    tools = QHBoxLayout()
    w.folder_label = QLabel("图片目录：未选择")
    w.folder_label.setObjectName("mutedText")
    w.folder_label.setMinimumWidth(0)
    w.folder_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
    w.folder_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
    tools.addWidget(w.folder_label, 1)
    w.folder_button = QPushButton("选择图片文件夹")
    w.folder_button.clicked.connect(w.choose_folder)
    tools.addWidget(w.folder_button)
    save_layout.addLayout(tools)
    hint = QLabel("两路可分别选择、连接和保存；空格保存已连接画面。内外参采集、求解与验证统一进入左侧“联合标定”。")
    hint.setObjectName("panelHint")
    hint.setWordWrap(True)
    save_layout.addWidget(hint)
    w.camera_tasks.addTab(save_page, "图片保存")

    parameters = QWidget()
    grid = QGridLayout(parameters)
    grid.setContentsMargins(12, 8, 12, 8)
    grid.setHorizontalSpacing(12)
    for index, name in enumerate(("左路", "右路")):
        pane = QWidget()
        rows = QVBoxLayout(pane)
        rows.setContentsMargins(0, 0, 0, 0)
        line = QHBoxLayout()
        line.addWidget(QLabel(name + "增益"))
        slider = QSlider(Qt.Horizontal)
        slider.setMinimumWidth(0)
        line.addWidget(slider, 1)
        spin = QDoubleSpinBox()
        spin.setDecimals(2)
        spin.setSingleStep(.1)
        spin.setKeyboardTracking(False)
        line.addWidget(spin)
        apply = QPushButton("应用")
        line.addWidget(apply)
        rows.addLayout(line)
        actual = QLabel("未连接")
        actual.setObjectName("panelHint")
        actual.setWordWrap(True)
        rows.addWidget(actual)
        for control in (slider, spin, apply): control.setEnabled(False)
        grid.addWidget(pane, 0, index)
        grid.setColumnStretch(index, 1)
        if index == 0:
            w.gain_slider, w.gain_spin, w.apply_gain_button, w.gain_label = slider, spin, apply, actual
            slider.valueChanged.connect(w.set_gain)
            spin.valueChanged.connect(w.set_gain_value)
            apply.clicked.connect(w.apply_gain_input)
        else:
            w.secondary_gain_slider, w.secondary_gain_spin = slider, spin
            w.secondary_apply_gain_button, w.secondary_gain_actual = apply, actual
            slider.valueChanged.connect(w.set_secondary_gain_slider)
            spin.valueChanged.connect(w.set_secondary_gain)
            apply.clicked.connect(w.apply_secondary_gain_input)
    w.camera_tasks.addTab(parameters, "图像参数")
    w.camera_tasks.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Maximum)
