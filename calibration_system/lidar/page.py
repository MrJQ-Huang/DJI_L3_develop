"""LiDAR page boundary reserved for the next sensor integration."""

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QLabel, QVBoxLayout, QWidget


class LidarPage(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(24, 24, 24, 24)
        title = QLabel("激光雷达调试模块")
        title.setObjectName("sectionTitle")
        layout.addWidget(title)
        description = QLabel("设备接入、点云检查和外参标定功能将在此模块中独立实现。")
        description.setObjectName("mutedText")
        description.setAlignment(Qt.AlignCenter)
        layout.addWidget(description, 1)
