"""Compact native Qt controls shared by the standalone window."""
import cv2

from PyQt5.QtCore import Qt, QSize, QEvent, pyqtSignal
from PyQt5.QtGui import QImage, QPixmap, QPainter
from PyQt5.QtWidgets import (QLabel, QSizePolicy, QToolButton, QStyle, QWidget,
    QHBoxLayout, QVBoxLayout, QFrame, QFormLayout, QComboBox, QLineEdit, QAbstractSpinBox, QPushButton,
    QCheckBox)

from ..core.theme import COLORS


CONTROL_HEIGHT = 34


class ElidedLabel(QLabel):
    """Keep the complete text/API while drawing identity on one bounded line."""
    def __init__(self, text="", preferred_width=200):
        super().__init__(text)
        self.preferred_width = preferred_width
        self.setMinimumWidth(0)
        self.setWordWrap(False)
        self.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)

    def sizeHint(self):
        return QSize(self.preferred_width, max(CONTROL_HEIGHT, self.fontMetrics().height()))

    def minimumSizeHint(self):
        return QSize(0, self.sizeHint().height())

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setPen(self.palette().windowText().color())
        rect = self.contentsRect()
        text = self.fontMetrics().elidedText(self.text(), Qt.ElideRight, rect.width())
        painter.drawText(rect, Qt.AlignLeft | Qt.AlignVCenter, text)


class PreviewPanel(QFrame):
    """Shared camera/cloud chrome: one fixed header above an expanding canvas."""
    HEADER_HEIGHT = 46

    def __init__(self, title, canvas, controls=()):
        super().__init__()
        self.setObjectName("calibrationPreviewPanel")
        self.setMinimumWidth(0)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setStyleSheet("""
            QFrame#calibrationPreviewPanel {
                background: %(surface)s; border: 1px solid %(border)s; border-radius: 6px;
            }
            QWidget#calibrationPreviewHeader { background: transparent; }
            QLabel#calibrationPreviewTitle { font-weight: 600; color: %(text)s; }
            QFrame#calibrationPreviewPanel QLabel#cameraViewport {
                border: none; border-radius: 0; background: %(canvas)s;
            }
        """ % COLORS)
        column = QVBoxLayout(self)
        column.setContentsMargins(1, 1, 1, 1)
        column.setSpacing(0)
        self.header = QWidget()
        self.header.setObjectName("calibrationPreviewHeader")
        self.header.setFixedHeight(self.HEADER_HEIGHT)
        row = QHBoxLayout(self.header)
        row.setContentsMargins(10, 6, 10, 6)
        row.setSpacing(8)
        self.title = title if isinstance(title, QLabel) else ElidedLabel(title)
        self.title.setObjectName("calibrationPreviewTitle")
        row.addWidget(self.title, 1)
        for control in controls:
            row.addWidget(control, 0, Qt.AlignVCenter)
        self.canvas = canvas
        self.canvas.setMinimumWidth(0)
        column.addWidget(self.header)
        column.addWidget(canvas, 1)


class CollapsiblePanel(QWidget):
    """Keep record counts and the disclosure visible when hiding data controls."""
    expandedChanged = pyqtSignal(bool)

    def __init__(self, title, summary):
        super().__init__()
        self.setMinimumWidth(0)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        column = QVBoxLayout(self)
        column.setContentsMargins(0, 0, 0, 0)
        column.setSpacing(6)
        self.header = QWidget()
        self.header.setFixedHeight(CONTROL_HEIGHT)
        row = QHBoxLayout(self.header)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(8)
        self.toggle_button = QToolButton()
        self.toggle_button.setText(title)
        self.toggle_button.setAccessibleName(title + "展开或收起")
        self.toggle_button.setCheckable(True)
        self.toggle_button.setChecked(True)
        self.toggle_button.setFixedHeight(CONTROL_HEIGHT)
        self.toggle_button.setToolButtonStyle(Qt.ToolButtonTextBesideIcon)
        self.toggle_button.setArrowType(Qt.DownArrow)
        self.toggle_button.setToolTip("收起采集记录，扩大预览；再次点击展开查看、删除或撤销")
        row.addWidget(self.toggle_button)
        row.addWidget(summary, 1)
        self.summary = summary
        summary.installEventFilter(self)
        self.body = QWidget()
        self.content = self.body
        self.body_layout = QVBoxLayout(self.body)
        self.body_layout.setContentsMargins(0, 0, 0, 0)
        self.body_layout.setSpacing(8)
        column.addWidget(self.header)
        column.addWidget(self.body, 1)
        self.toggle_button.toggled.connect(self._apply_expanded)

    def is_expanded(self):
        return self.toggle_button.isChecked()

    def eventFilter(self, watched, event):
        if watched is self.summary and event.type() == QEvent.ToolTip:
            self.summary.setToolTip(self.summary.text())
        return super().eventFilter(watched, event)

    def set_expanded(self, expanded):
        self.toggle_button.setChecked(bool(expanded))

    def _apply_expanded(self, expanded):
        self.body.setVisible(expanded)
        self.toggle_button.setArrowType(Qt.DownArrow if expanded else Qt.RightArrow)
        self.toggle_button.setToolTip("收起采集记录，扩大预览" if expanded else "展开采集记录：查看、删除或撤销")
        if expanded:
            self.setMaximumHeight(16777215)
            self._update_minimum_height()
        else:
            self.setMinimumHeight(CONTROL_HEIGHT)
            self.setMaximumHeight(CONTROL_HEIGHT)
        self.updateGeometry()
        self.expandedChanged.emit(expanded)

    def _update_minimum_height(self):
        if not self.is_expanded():
            return
        height = CONTROL_HEIGHT + self.layout().spacing() + self.body_layout.minimumSize().height()
        width = max(1, self.width())
        for index in range(self.body_layout.count()):
            item = self.body_layout.itemAt(index)
            if item.hasHeightForWidth():
                height += max(0, item.heightForWidth(width) - item.minimumSize().height())
        if self.minimumHeight() != height:
            self.setMinimumHeight(height)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._update_minimum_height()

    def showEvent(self, event):
        super().showEvent(event)
        self._update_minimum_height()


def field_group(title, control):
    """Keep a caption beside its field when an action row wraps."""
    group = QWidget()
    group.setObjectName('calibrationFieldGroup')
    group.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Preferred)
    row = QHBoxLayout(group)
    row.setContentsMargins(0, 0, 0, 0)
    row.setSpacing(6)
    label = QLabel(title)
    label.setAlignment(Qt.AlignLeft | Qt.AlignVCenter)
    label.setBuddy(control)
    row.addWidget(label, 0, Qt.AlignVCenter)
    row.addWidget(control, 1, Qt.AlignVCenter)
    return group


def polish_calibration_controls(page):
    """Apply consistent geometry inside the five calibration steps only."""
    for control in page.findChildren((QComboBox, QLineEdit, QAbstractSpinBox, QPushButton)):
        # A spinbox owns an internal line edit whose geometry belongs to Qt.
        if isinstance(control, QLineEdit) and isinstance(control.parentWidget(), QAbstractSpinBox):
            continue
        control.setFixedHeight(CONTROL_HEIGHT)
    for label in page.findChildren(QLabel):
        label.setAlignment((label.alignment() & ~Qt.AlignVertical_Mask) | Qt.AlignVCenter)
    for form in page.findChildren(QFormLayout):
        form.setLabelAlignment(Qt.AlignLeft | Qt.AlignVCenter)
        form.setHorizontalSpacing(10)
        form.setVerticalSpacing(8)
    for row in page.findChildren(QHBoxLayout):
        owner = row.parentWidget()
        row.setSpacing(6 if owner and owner.objectName() == 'calibrationFieldGroup' else 8)
        # Panel rows fill their parent vertically. Centering an entire structural
        # row would make its preview bottoms float above the neighbouring table.
        control_types = (QLabel, QComboBox, QLineEdit, QAbstractSpinBox, QPushButton, QToolButton, QCheckBox)
        controls_only = row.count() > 0 and all(
            row.itemAt(i).spacerItem() is not None or
            (isinstance(row.itemAt(i).widget(), control_types) and
             not isinstance(row.itemAt(i).widget(), ImageView))
            for i in range(row.count()))
        if controls_only and not row.property("stretchPanels"):
            row.setAlignment(Qt.AlignVCenter)


def tool(parent, label, icon, callback):
    button = QToolButton(parent)
    button.setIcon(parent.style().standardIcon(icon))
    button.setIconSize(QSize(18, 18))
    button.setFixedSize(CONTROL_HEIGHT, CONTROL_HEIGHT)
    button.setToolTip(label)
    button.setAccessibleName(label)
    button.clicked.connect(callback)
    return button


class ImageView(QLabel):
    def __init__(self):
        super().__init__()
        self.setAlignment(Qt.AlignCenter)
        self.setMinimumSize(80, 120)
        self.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Expanding)
        self.setObjectName("cameraViewport")
        self._image = None

    def show_image(self, bgr):
        if bgr is None:
            self._image = None
            self.clear()
            return
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        self._image = QImage(rgb.data, rgb.shape[1], rgb.shape[0], rgb.strides[0], QImage.Format_RGB888).copy()
        self._render()

    def _render(self):
        if self._image is not None:
            self.setPixmap(QPixmap.fromImage(self._image).scaled(self.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._render()
