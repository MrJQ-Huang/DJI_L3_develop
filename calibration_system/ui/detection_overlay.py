"""Shared raw-image detection overlay for overview and camera debugging."""
from PyQt5.QtCore import Qt, QRect, QRectF
from PyQt5.QtGui import QColor, QPainter, QPen
from PyQt5.QtWidgets import QLabel


def range_status(detection):
    """Explain missing per-object distance without presenting it as zero."""
    reason = detection.get('distance_quality', {}).get('reason', '')
    return {
        'calibration_invalid': '标定待确认',
        'calibration_session_changed': '标定已更新',
        'no_cloud': '待点云',
        'no_points': '无对应点',
        'ground_only': '仅地面回波',
        'insufficient_object_support': '回波不足',
        'insufficient_spatial_extent': '回波不足',
        'foreground_occlusion': '遮挡待测',
        'ambiguous_depth_clusters': '距离有歧义',
        'overlapping_detection_ambiguity': '目标重叠',
        'background_or_wall': '背景混入',
        'lidar_disagreement': '双雷达不一致',
        'time_delta_exceeded': '等待匹配帧',
    }.get(reason, '—')


def paint_detections(painter, target, detections, source_size, show_distances=True, note=""):
    painter.save()
    painter.setClipRect(target)
    sx, sy = target.width() / source_size[0], target.height() / source_size[1]
    names = {"person": "人", "car": "汽车", "truck": "卡车", "bus": "客车",
             "motorcycle": "摩托车", "bicycle": "自行车"}
    font = painter.font(); font.setPixelSize(12); painter.setFont(font)
    # At the minimum viewport height, a label plus a status strip would
    # obscure the entire image. Keep boxes visible and the note in the
    # tooltip until there is room for text and an unobscured image region.
    show_text = target.height() >= 3 * painter.fontMetrics().height()
    for detection in detections:
        x1, y1, x2, y2 = detection['bbox_xyxy']
        rect = QRectF(target.x()+x1*sx, target.y()+y1*sy, (x2-x1)*sx, (y2-y1)*sy)
        painter.setPen(QPen(QColor('#17d88a'), 2))
        painter.setBrush(Qt.NoBrush); painter.drawRect(rect)
        if not show_text:
            continue
        label = names.get(detection['label'], detection['label'])
        label += f" {detection['confidence']:.2f}"
        if show_distances:
            distance = detection.get('distance_m')
            label += f" · {distance:.1f}m" if distance is not None else f" · {range_status(detection)}"
        track = detection.get('track_id')
        if track is not None and target.width() > 300:
            label += f" #{track}"
        text_width = min(target.width(), painter.fontMetrics().horizontalAdvance(label)+8)
        left = max(target.left(), min(rect.left(), target.right()-text_width))
        top = max(target.top(), rect.top()-20)
        painter.fillRect(QRectF(left, top, text_width, 20), QColor(12, 39, 40, 225))
        painter.setPen(QColor('white'))
        if painter.fontMetrics().horizontalAdvance(label) + 8 > target.width():
            label = painter.fontMetrics().elidedText(label, Qt.ElideRight, max(0, int(text_width-8)))
        painter.drawText(QRectF(left+4, top, text_width-4, 20), Qt.AlignVCenter, label)
    if note and show_text:
        painter.setPen(QColor('#e7f5ff'))
        painter.fillRect(QRectF(target.left(), target.bottom()-18, target.width(), 18), QColor(10,20,35,180))
        summary = painter.fontMetrics().elidedText(note, Qt.ElideRight, max(0, target.width()-8))
        painter.drawText(target.adjusted(4, 0, -4, -2), Qt.AlignBottom | Qt.AlignLeft, summary)
    painter.restore()


class DetectionLabel(QLabel):
    """Retain QLabel/pixmap compatibility with existing camera debug controls."""
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.detections = []
        self.source_size = (1, 1)
        self.detection_note = ""
        self.show_distances = True
        self.presentation_key = None

    def set_detections(self, detections=(), source_size=(1, 1), show_distances=True, note=""):
        self.detections = list(detections)
        self.source_size = source_size
        self.show_distances = show_distances
        self.detection_note = note
        self.setToolTip(note)
        self.update()

    def clear(self):
        self.set_detections()
        self.presentation_key = None
        super().clear()

    def setText(self, text):
        self.set_detections()
        self.presentation_key = None
        super().setText(text)

    def paintEvent(self, event):
        super().paintEvent(event)
        pixmap = self.pixmap()
        if not pixmap or pixmap.isNull():
            return
        area = self.contentsRect()
        width = int(pixmap.width() / pixmap.devicePixelRatio())
        height = int(pixmap.height() / pixmap.devicePixelRatio())
        target = QRect(area.x() + (area.width()-width)//2,
                       area.y() + (area.height()-height)//2, width, height)
        paint_detections(QPainter(self), target, self.detections, self.source_size,
                         self.show_distances, self.detection_note)
