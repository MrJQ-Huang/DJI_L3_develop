"""Small, reusable Qt widgets for the perception workstation UI."""

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QFrame,
    QFileDialog,
    QHBoxLayout,
    QLabel,
    QPlainTextEdit,
    QPushButton,
    QSizePolicy,
    QToolButton,
    QVBoxLayout,
    QWidget,
)
from calibration_system.ui.shared_logging import LogLevel, LogSource, SharedLogBus


class Panel(QFrame):
    """A restrained surface used to group related live controls."""

    def __init__(self, parent=None, object_name="surfacePanel"):
        super().__init__(parent)
        self.setObjectName(object_name)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)


class SectionHeader(QWidget):
    """Compact title block for dense sensor pages."""

    def __init__(self, title, detail="", parent=None):
        super().__init__(parent)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(2)
        self.title = QLabel(title)
        self.title.setObjectName("panelTitle")
        layout.addWidget(self.title)
        self.detail = QLabel(detail)
        self.detail.setObjectName("mutedText")
        self.detail.setWordWrap(True)
        self.detail.setVisible(bool(detail))
        layout.addWidget(self.detail)


class StatusChip(QFrame):
    """Top-bar sensor state with a small semantic indicator."""

    def __init__(self, title, value="--", parent=None, sensor=""):
        super().__init__(parent)
        self.setObjectName("statusChip")
        self.setProperty("sensor", sensor)
        self.setProperty("state", "neutral")
        self.setMinimumWidth(156)
        self.setMinimumHeight(54)
        layout = QHBoxLayout(self)
        layout.setContentsMargins(10, 6, 10, 6)
        layout.setSpacing(8)
        self.dot = QLabel()
        self.dot.setObjectName("statusDot")
        self.dot.setFixedSize(7, 7)
        layout.addWidget(self.dot, 0, Qt.AlignVCenter)
        labels = QVBoxLayout()
        labels.setContentsMargins(0, 0, 0, 0)
        labels.setSpacing(0)
        self.title = QLabel(title.upper())
        self.title.setObjectName("chipTitle")
        labels.addWidget(self.title)
        self.value = QLabel(value)
        self.value.setObjectName("chipValue")
        labels.addWidget(self.value)
        layout.addLayout(labels, 1)

    def set_sensor(self, sensor):
        self.setProperty("sensor", sensor)
        self.style().unpolish(self)
        self.style().polish(self)
        self.update()

    def set_state(self, value, state="neutral"):
        self.value.setText(value)
        self.setProperty("state", state)
        self.style().unpolish(self)
        self.style().polish(self)
        self.update()


def configure_readout(label):
    """Apply the shared styling role used by live numeric readouts."""
    label.setObjectName("readout")
    label.setTextInteractionFlags(Qt.TextSelectableByMouse)
    return label


class SharedLogProxy:
    """Compatibility adapter for legacy ``appendPlainText`` call sites."""

    def __init__(self, bus, source=LogSource.SYSTEM, level=LogLevel.INFO):
        self.bus = bus
        self.source = LogSource.coerce(source)
        self.level = LogLevel.coerce(level)

    def appendPlainText(self, text):
        for line in str(text or "").splitlines() or [""]:
            if line.strip():
                self.bus.append(line, self.source, self.level)

    def clear(self):
        self.bus.clear(source=self.source)


class SharedLogPanel(QFrame):
    """Compact, filterable log surface shared by every sensor page."""

    def __init__(self, bus, parent=None):
        super().__init__(parent)
        if not isinstance(bus, SharedLogBus):
            raise TypeError("bus must be a SharedLogBus")
        self.bus = bus
        self.setObjectName("sharedLogPanel")
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self._collapsed = True

        layout = QVBoxLayout(self)
        layout.setContentsMargins(12, 9, 12, 10)
        layout.setSpacing(7)

        header = QHBoxLayout()
        header.setContentsMargins(0, 0, 0, 0)
        header.setSpacing(7)
        title = QLabel("运行日志")
        title.setObjectName("sharedLogTitle")
        header.addWidget(title)
        self.count_label = QLabel("0 条")
        self.count_label.setObjectName("sharedLogCount")
        header.addWidget(self.count_label)
        header.addStretch(1)

        self.source_filter = QComboBox()
        self.source_filter.setObjectName("logFilter")
        self.source_filter.addItem("全部来源", "")
        for source in (LogSource.SYSTEM, LogSource.CAMERA, LogSource.RADAR,
                       LogSource.LIDAR, LogSource.ROS, LogSource.SDK):
            self.source_filter.addItem(source.value, source.value)
        self.source_filter.setToolTip("按日志来源筛选")
        header.addWidget(self.source_filter)

        self.level_filter = QComboBox()
        self.level_filter.setObjectName("logFilter")
        self.level_filter.addItem("全部级别", "")
        for level in (LogLevel.DEBUG, LogLevel.INFO, LogLevel.WARNING,
                      LogLevel.ERROR, LogLevel.CRITICAL):
            self.level_filter.addItem(level.name, level.name)
        self.level_filter.setToolTip("按日志级别筛选")
        header.addWidget(self.level_filter)

        self.follow_check = QCheckBox("自动滚动")
        self.follow_check.setObjectName("logFollow")
        self.follow_check.setChecked(True)
        header.addWidget(self.follow_check)

        self.copy_button = QPushButton("复制")
        self.copy_button.setObjectName("logToolButton")
        self.copy_button.setToolTip("复制当前可见日志")
        self.copy_button.clicked.connect(self.copy_visible)
        header.addWidget(self.copy_button)

        self.export_button = QPushButton("导出")
        self.export_button.setObjectName("logToolButton")
        self.export_button.setToolTip("导出当前日志")
        self.export_button.clicked.connect(self.export_visible)
        header.addWidget(self.export_button)

        self.clear_button = QPushButton("清空")
        self.clear_button.setObjectName("logToolButton")
        self.clear_button.clicked.connect(self.bus.clear)
        header.addWidget(self.clear_button)

        self.toggle_button = QToolButton()
        self.toggle_button.setObjectName("logToggle")
        self.toggle_button.setAutoRaise(True)
        self.toggle_button.clicked.connect(
            lambda: self.set_collapsed(not self._collapsed))
        header.addWidget(self.toggle_button)
        layout.addLayout(header)

        self.view = QPlainTextEdit()
        self.view.setObjectName("sharedLogView")
        self.view.setReadOnly(True)
        self.view.setLineWrapMode(QPlainTextEdit.NoWrap)
        self.view.setMaximumBlockCount(bus.max_records)
        layout.addWidget(self.view)

        self.source_filter.currentIndexChanged.connect(self.refresh)
        self.level_filter.currentIndexChanged.connect(self.refresh)
        self.bus.record_added.connect(self._on_record)
        self.bus.cleared.connect(self.refresh)
        self.set_collapsed(True)
        self.refresh()

    def set_collapsed(self, collapsed):
        """Toggle the shared log body while keeping its history alive."""
        self._collapsed = bool(collapsed)
        for widget in (
            self.source_filter,
            self.level_filter,
            self.follow_check,
            self.copy_button,
            self.export_button,
            self.clear_button,
            self.view,
        ):
            widget.setVisible(not self._collapsed)
        self.toggle_button.setArrowType(
            Qt.RightArrow if self._collapsed else Qt.DownArrow)
        self.toggle_button.setToolTip(
            "展开运行日志" if self._collapsed else "收起运行日志")
        self.setFixedHeight(46 if self._collapsed else 156)

    def _filters(self):
        source = self.source_filter.currentData() or None
        level = self.level_filter.currentData() or None
        return source, level

    def _filtered_records(self):
        source, level = self._filters()
        return self.bus.snapshot(source=source, level=level)

    def _render(self, records):
        self.view.setUpdatesEnabled(False)
        self.view.setPlainText("\n".join(record.format_text() for record in records))
        self.view.setUpdatesEnabled(True)
        self.count_label.setText(f"{len(records)} 条")
        if self.follow_check.isChecked():
            cursor = self.view.textCursor()
            cursor.movePosition(cursor.End)
            self.view.setTextCursor(cursor)
            self.view.ensureCursorVisible()

    def refresh(self):
        self._render(self._filtered_records())

    def _on_record(self, _record):
        self.refresh()

    def appendPlainText(self, text):
        """Compatibility entry point; records legacy text as SYSTEM INFO."""
        SharedLogProxy(self.bus).appendPlainText(text)

    def copy_visible(self):
        QApplication.clipboard().setText(self.view.toPlainText())

    def export_visible(self):
        path, _ = QFileDialog.getSaveFileName(
            self, "导出运行日志", "perception.log",
            "文本日志 (*.log *.txt);;JSON Lines (*.jsonl)")
        if path:
            self.bus.export(path, records=self._filtered_records())

    def clear(self):
        self.bus.clear()
