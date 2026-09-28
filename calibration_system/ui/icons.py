"""Small vector-drawn navigation icons; no raster assets or extra dependency."""

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QIcon, QPainter, QPen, QPixmap
from calibration_system.core.theme import COLORS


def sidebar_toggle_icon(collapsed):
    """A sidebar outline with a chevron indicating the next toggle action."""
    pixmap = QPixmap(48, 48)
    pixmap.setDevicePixelRatio(2)
    pixmap.fill(Qt.transparent)
    painter = QPainter(pixmap)
    painter.setRenderHint(QPainter.Antialiasing)
    painter.setPen(QPen(QColor(COLORS["accent"]), 1.5, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
    painter.drawRoundedRect(QRectF(2, 3, 20, 18), 2, 2)
    painter.drawLine(8, 3, 8, 21)
    tip_x, tail_x = (18, 14) if collapsed else (12, 16)
    painter.drawLine(tail_x, 8, tip_x, 12)
    painter.drawLine(tip_x, 12, tail_x, 16)
    painter.end()
    return QIcon(pixmap)


def navigation_icon(index):
    """Return a crisp 2x line icon for a workstation page."""
    pixmap = QPixmap(48, 48)
    pixmap.setDevicePixelRatio(2)
    pixmap.fill(Qt.transparent)
    painter = QPainter(pixmap)
    painter.setRenderHint(QPainter.Antialiasing)
    painter.setPen(QPen(QColor(COLORS["muted"]), 1.5, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
    if index == 0:
        for x in (3, 13):
            for y in (3, 13):
                painter.drawRoundedRect(QRectF(x, y, 7, 7), 1.5, 1.5)
    elif index == 1:
        painter.drawRoundedRect(QRectF(2, 6, 20, 14), 2, 2)
        painter.drawEllipse(QPointF(12, 13), 4, 4)
        painter.drawLine(7, 6, 9, 3)
        painter.drawLine(9, 3, 15, 3)
        painter.drawLine(15, 3, 17, 6)
    elif index == 2:
        painter.drawEllipse(QPointF(12, 12), 9, 9)
        painter.drawEllipse(QPointF(12, 12), 5, 5)
        painter.drawLine(12, 12, 19, 5)
        painter.drawEllipse(QPointF(8, 15), 1, 1)
    elif index == 3:
        for x, y in ((4, 6), (12, 3), (20, 6), (4, 15), (12, 12), (20, 15), (12, 21)):
            painter.drawEllipse(QPointF(x, y), 1.4, 1.4)
        painter.drawLine(5, 7, 11, 11)
        painter.drawLine(13, 11, 19, 7)
        painter.drawLine(12, 14, 12, 19)
    else:
        painter.drawRoundedRect(QRectF(3, 3, 18, 18), 2, 2)
        painter.drawLine(8, 3, 8, 21)
        painter.drawLine(15, 3, 15, 21)
        painter.drawLine(3, 8, 21, 8)
        painter.drawLine(3, 15, 21, 15)
    painter.end()
    return QIcon(pixmap)
