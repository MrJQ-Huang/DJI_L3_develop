"""Read-only inspection of one exact detection/point association snapshot."""
import time

import numpy as np
from PyQt5.QtCore import QPointF, Qt
from PyQt5.QtGui import QColor, QImage, QPainter
from PyQt5.QtWidgets import (QDialog, QDialogButtonBox, QHeaderView, QHBoxLayout,
                            QLabel, QSplitter, QTableWidget, QTableWidgetItem, QVBoxLayout)
from calibration_system.integrated_calibration.lidar.view import PointCloudView


class TargetPoints(PointCloudView):
    def _draw_points(self, painter, visible_pixels, visible_intensity):
        # Small association clusters must use the overridden red palette too.
        if len(visible_pixels):
            self._draw_batch(painter, visible_pixels, visible_intensity)

    @staticmethod
    def _point_colors(intensity):
        return np.tile(np.array([240, 55, 55, 255], dtype=np.uint8), (len(intensity), 1))


def show_details(parent, frames):
    # Freeze exact result-image pairs, never retrieve newer clouds for old boxes.
    from calibration_system.ui.overview_page import _CameraPreview
    from calibration_system.ui import detection_overlay
    # A running original window may have imported the previous overlay before
    # this dialog is opened lazily. Keep that window usable until its reload.
    range_status = getattr(detection_overlay, 'range_status', lambda _: '无可靠距离')
    dialog = QDialog(parent)
    dialog.setWindowTitle('目标与激光关联 · 当前结果快照')
    dialog.resize(1100, 680)
    layout = QVBoxLayout(dialog)
    info = QLabel('选择目标查看原图与红色关联点。这里是结果快照；点簇仅为显示抽样，测距使用完整候选点。')
    info.setWordWrap(True);layout.addWidget(info)
    table = QTableWidget(0,5)
    table.setHorizontalHeaderLabels(['相机','目标 / ID','置信度','距离','关联状态'])
    table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
    table.setSelectionBehavior(QTableWidget.SelectRows)
    table.setEditTriggers(QTableWidget.NoEditTriggers)
    table.setMaximumHeight(190)
    layout.addWidget(table)
    preview = _CameraPreview()
    points = TargetPoints();points.setMinimumSize(200,160);points.set_point_size(4)
    split = QSplitter(Qt.Horizontal)
    split.addWidget(preview);split.addWidget(points);split.setSizes([600,500])
    layout.addWidget(split,1)
    detail = QLabel('尚无有效检测结果；请先启用目标检测并等待画面。');detail.setWordWrap(True)
    layout.addWidget(detail)
    entries=[]
    names={'person':'人','car':'汽车','bus':'客车','truck':'卡车','bicycle':'自行车','motorcycle':'摩托车'}
    for serial,(result,image) in sorted(frames.items(), key=lambda item:int(item[1][0]['camera'][3:])):
        for detection in result['detections']:
            entries.append((result,image,detection))
    table.setRowCount(len(entries))
    for row,(result,image,detection) in enumerate(entries):
        distance=detection.get('distance_m')
        quality=detection.get('distance_quality',{})
        values=[result['camera'], names.get(detection['label'],detection['label'])+f" / {detection.get('track_id','—')}",
                f"{detection['confidence']:.2f}",f'{distance:.2f} m' if distance is not None else '—',
                '已关联' if distance is not None else range_status(detection)]
        for col,value in enumerate(values):
            item=QTableWidgetItem(value);item.setToolTip(str(quality.get('reason','')));table.setItem(row,col,item)
    def selected(row,*_):
        if row<0 or row>=len(entries):return
        result,image,detection=entries[row]
        height,width=image.shape[:2]
        qimage=QImage(image.data,width,height,image.strides[0],QImage.Format_RGB888).rgbSwapped().copy()
        quality=detection.get('distance_quality',{})
        pixels=quality.get('preview_pixels',[])
        painter=QPainter(qimage);painter.setPen(Qt.NoPen);painter.setBrush(QColor('#f03737'))
        for x,y in pixels:painter.drawEllipse(QPointF(x,y),3,3)
        painter.end()
        preview.set_image(qimage)
        preview.set_detections([detection],(width,height),True)
        xyz=quality.get('preview_points_camera_m',[])
        points.set_source_label('PLAYBACK',result['camera']+'_optical_frame')
        points.set_points(np.asarray(xyz).reshape(-1,3))
        points.set_stream_state('online' if xyz else 'waiting')
        points.reset_view()
        age=max(0,time.monotonic()-result['received_monotonic'])
        delta=quality.get('time_delta_s',quality.get('dt_s'))
        scope = {'local_direct': '本相机直接标定', 'visual_network': '全景网络推导',
                 'local_stereo_chain': '已验证的相邻相机链路（整圈网络仍待验收）'}.get(
            quality.get('calibration_scope'), '待关联')
        detail.setText(f"{result['camera']} · {result['serial']} · 原图 {width}×{height} · "
                       f"快照年龄 {age:.2f}s · {detection.get('lidar_id') or '无有效雷达关联'}\n"
                       f"标定来源：{scope}。距离基准：相机光心 → 可见表面代表位置。有效点 {quality.get('support_points',0)}；"
                       f"关联状态：{quality.get('reason','no_pointcloud')}；接收时差：{delta if delta is not None else '—'} s")
    table.currentCellChanged.connect(selected)
    if entries:table.selectRow(0)
    close=QDialogButtonBox(QDialogButtonBox.Close);close.rejected.connect(dialog.reject);layout.addWidget(close)
    dialog.exec_()
