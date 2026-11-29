"""Fixed-transform, two-colour inspection of static AT/QT scenes."""
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree
from PyQt5.QtWidgets import QDialog, QVBoxLayout, QLabel

from calibration_system.integrated_calibration.lidar.view import PointCloudView
from .geometry import transform
from .lidar_jobs import profile_snapshot
from .session import read_json


def read_cloud(session, database, model):
    from calibration_system.integrated_calibration.tools.cam1_at128p.fast_calib_runner import bag_messages, point_dtype
    database = Path(database).resolve()
    if not database.is_relative_to(session.root):
        raise ValueError("请选择当前会话中的原始点云")
    source = read_json(database.parent.parent / "source.json")
    expected = profile_snapshot(session.data["lidar"][model])
    if source["model"] != model or source["profile"] != expected:
        raise ValueError("点云设备配置与当前结果不一致")
    message = next(bag_messages(database, expected["topic"], strict_topic=True))
    if message.header.frame_id != expected["frame"]:
        raise ValueError("点云坐标系不符")
    values = np.frombuffer(message.data, dtype=point_dtype(message), count=message.width)
    xyz = np.column_stack([values[n] for n in "xyz"])
    return xyz[np.isfinite(xyz).all(axis=1)]


def compare_clouds(session, at_bag, qt_bag, qt_from_at):
    value = transform(qt_from_at)
    at = read_cloud(session, at_bag, "AT128")
    qt = read_cloud(session, qt_bag, "QT128")
    if not len(at) or not len(qt):
        raise ValueError("点云为空")
    moved = at @ value[:3, :3].T + value[:3, 3]
    sample = moved[::max(1, len(moved) // 30000)]
    distances = cKDTree(qt).query(sample)[0]
    points = np.vstack((np.column_stack((moved, np.zeros(len(moved)))),
                        np.column_stack((qt, np.ones(len(qt))))))
    return dict(points=points, at_count=len(at), qt_count=len(qt),
                median_mm=float(np.median(distances) * 1000), p95_mm=float(np.percentile(distances, 95) * 1000))


class TwoColourCloud(PointCloudView):
    @staticmethod
    def _point_colors(intensity):
        values = np.asarray(intensity)
        return np.where((values < .5)[:, None], np.array([220, 48, 53, 255]), np.array([0, 132, 198, 255])).astype(np.uint8)


class CloudComparison(QDialog):
    def __init__(self, result, parent=None):
        super().__init__(parent)
        self.setWindowTitle("AT128 / QT128 · 固定外参点云对照")
        self.resize(1050, 750)
        layout = QVBoxLayout(self)
        label = QLabel(f"AT128 红色 {result['at_count']:,} 点    QT128 蓝色 {result['qt_count']:,} 点\n"
                       f"采样点最近邻距离：中位 {result['median_mm']:.1f} mm，P95 {result['p95_mm']:.1f} mm（非真值误差）")
        label.setWordWrap(True)
        layout.addWidget(label)
        self.view = TwoColourCloud()
        self.view.set_source_label("PLAYBACK", "qt128_lidar")
        self.view.set_points(result["points"])
        layout.addWidget(self.view, 1)
