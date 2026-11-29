"""Small vector-drawn navigation icons and the 311 Lab brand mark."""

from pathlib import Path
from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QIcon, QPainter, QPen, QPixmap
from calibration_system.integrated_calibration.core.theme import COLORS


_BRAND_ASSET = Path(__file__).resolve().parents[2] / "assets" / "icons" / "311-lab-badge.png"


def lab_brand_icon():
    """Return the official 311 Lab badge, with a vector fallback.

    The generated badge is kept as a transparent repository asset so the mark
    shown in the top bar is identical to the approved lab logo.  The fallback
    keeps standalone tests and source checkouts usable if the optional asset
    is not present.
    """
    if _BRAND_ASSET.is_file():
        return QIcon(str(_BRAND_ASSET))

    pixmap = QPixmap(128, 128)
    pixmap.setDevicePixelRatio(2)
    pixmap.fill(Qt.transparent)
    painter = QPainter(pixmap)
    painter.setRenderHint(QPainter.Antialiasing)

    navy = QColor("#123B72")
    cobalt = QColor(COLORS["primary"])
    cyan = QColor("#20C7E8")
    silver = QColor("#AFC5DD")

    # Sensor ring / coordinate-dial motif from the lab badge.
    painter.setPen(QPen(silver, 1.6, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
    painter.drawEllipse(QPointF(32, 32), 28, 28)
    painter.setPen(QPen(cobalt, 1.5, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
    painter.drawArc(QRectF(5, 5, 54, 54), 22 * 16, 136 * 16)
    painter.drawArc(QRectF(5, 5, 54, 54), 202 * 16, 136 * 16)

    # Three expanding sensing curves form the visual shorthand for the “3”.
    painter.setPen(QPen(cyan, 2.2, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
    for radius in (7, 12, 17):
        painter.drawArc(QRectF(7 - radius, 32 - radius,
                               radius * 2, radius * 2), -42 * 16, 84 * 16)
    painter.setBrush(cyan)
    painter.setPen(Qt.NoPen)
    painter.drawEllipse(QPointF(10, 32), 2.2, 2.2)

    # Two central rails suggest the paired “11”, camera/lidar axes and lanes.
    painter.setBrush(navy)
    painter.drawRoundedRect(QRectF(28, 18, 5, 28), 1.2, 1.2)
    painter.drawRoundedRect(QRectF(38, 18, 5, 28), 1.2, 1.2)
    painter.setPen(QPen(cyan, 1.2, Qt.SolidLine, Qt.RoundCap))
    painter.drawLine(QPointF(30.5, 22), QPointF(30.5, 42))
    painter.drawLine(QPointF(40.5, 22), QPointF(40.5, 42))

    # A thin orbit ties the sensing mark to the vehicle/coordinate-system idea.
    painter.setBrush(Qt.NoBrush)
    painter.setPen(QPen(cobalt, 1.7, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
    painter.drawArc(QRectF(18, 24, 34, 18), -18 * 16, 202 * 16)
    painter.end()
    return QIcon(pixmap)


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
    """Draw on a 24px canvas; semantic page IDs stay 2=radar, 3=LiDAR.

    A shared 1.5px round stroke and roughly 2..22px ink bounds keep sensor
    icons balanced with the camera/grid when displayed at 20px or high DPI.
    """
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
        # A full radar scope fills the same optical area as the other pages.
        # Keep only one range ring, sweep and return so 20px stays legible.
        painter.drawEllipse(QPointF(12, 12), 9.5, 9.5)
        painter.drawEllipse(QPointF(12, 12), 5, 5)
        painter.drawLine(QPointF(12, 12), QPointF(18.7, 5.3))
        painter.setPen(Qt.NoPen)
        painter.setBrush(QColor(COLORS["muted"]))
        painter.drawEllipse(QPointF(7, 9), 1.3, 1.3)
    elif index == 3:
        # A tall rotating cylinder and outward scan arcs, separated from the
        # housing so they do not merge into its outline at navigation size.
        painter.drawEllipse(QPointF(12, 6.5), 6, 3.25)
        painter.drawLine(QPointF(6, 6.5), QPointF(6, 17.5))
        painter.drawLine(QPointF(18, 6.5), QPointF(18, 17.5))
        painter.drawArc(QRectF(6, 14, 12, 7), 180 * 16, 180 * 16)
        painter.drawLine(QPointF(9, 13), QPointF(15, 13))
        painter.drawArc(QRectF(2.5, 7.5, 6, 10), 118 * 16, 124 * 16)
        painter.drawArc(QRectF(15.5, 7.5, 6, 10), -62 * 16, 124 * 16)
    elif index == 5:
        painter.drawLine(QPointF(5, 7), QPointF(19, 7))
        painter.drawLine(QPointF(5, 14), QPointF(19, 14))
        painter.drawLine(QPointF(5, 7), QPointF(5, 14))
        painter.drawLine(QPointF(19, 7), QPointF(19, 14))
        for x in (5, 19):
            for y in (7, 14):
                painter.drawEllipse(QPointF(x, y), 2, 2)
        painter.drawLine(QPointF(12, 12), QPointF(12, 21))
        painter.drawLine(QPointF(8, 21), QPointF(16, 21))
    else:
        painter.drawRoundedRect(QRectF(3, 3, 18, 18), 2, 2)
        painter.drawLine(8, 3, 8, 21)
        painter.drawLine(15, 3, 15, 21)
        painter.drawLine(3, 8, 21, 8)
        painter.drawLine(3, 15, 21, 15)
    painter.end()
    return QIcon(pixmap)
