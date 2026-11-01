"""Small vector-drawn navigation icons and the 311 Lab brand mark."""

from pathlib import Path
from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QIcon, QPainter, QPen, QPixmap
from calibration_system.core.theme import COLORS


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
        # Millimetre-wave radar: a transmitter dot with expanding wave fronts.
        # The previous compass-like icon suggested orientation rather than a
        # sensing device, so keep the visual language unambiguous at 20 px.
        painter.drawEllipse(QPointF(6, 12), 1.6, 1.6)
        painter.drawLine(QPointF(7.5, 12), QPointF(10, 12))
        for radius in (4.5, 7.5, 10.5):
            painter.drawArc(QRectF(6 - radius, 12 - radius, radius * 2, radius * 2),
                            -42 * 16, 84 * 16)
    elif index == 3:
        # LiDAR: a compact rotating scan head with side-facing scan arcs.
        # The cylindrical housing makes the sensor type clear without the
        # network/topology meaning of the previous node glyph.
        painter.drawRoundedRect(QRectF(7, 7, 10, 10), 2.2, 2.2)
        painter.drawEllipse(QPointF(12, 7), 5, 2.3)
        painter.drawLine(QPointF(7, 7), QPointF(17, 7))
        painter.drawEllipse(QPointF(12, 7.2), 1.1, 0.9)
        painter.drawArc(QRectF(1, 7, 9, 9), -62 * 16, 124 * 16)
        painter.drawArc(QRectF(14, 7, 9, 9), 118 * 16, 124 * 16)
        painter.drawLine(QPointF(8, 17), QPointF(16, 17))
    else:
        painter.drawRoundedRect(QRectF(3, 3, 18, 18), 2, 2)
        painter.drawLine(8, 3, 8, 21)
        painter.drawLine(15, 3, 15, 21)
        painter.drawLine(3, 8, 21, 8)
        painter.drawLine(3, 15, 21, 15)
    painter.end()
    return QIcon(pixmap)
