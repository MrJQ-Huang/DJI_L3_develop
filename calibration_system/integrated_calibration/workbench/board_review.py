"""Visual confirmation of derived board proposals, with no coordinate entry."""
import cv2
import numpy as np
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QComboBox, QDialog, QDialogButtonBox, QHBoxLayout, QLabel, QMessageBox, QSplitter, QVBoxLayout

from calibration_system.integrated_calibration.lidar.board_detection import roi_mask
from .cloud_compare import TwoColourCloud
from .roi_jobs import confirm, load_proposals
from .widgets import ImageView
from .dataset import groups
from .names import display_name, group_index


def load_review(session, camera, model, scene):
    report, path, proposal = load_proposals(session, camera, model, scene)
    with np.load(path, allow_pickle=False) as archive:
        xyz = archive["xyz"].copy()
    image = cv2.imread(str(scene / "image.png"))
    if image is None:
        raise ValueError("所选场景原图无法读取")
    group = next((item for item in groups(session,"laser",f"{camera}_{model}")
                  if item["id"]==scene.name and item["role"]==scene.parent.name), None)
    return dict(report=report, xyz=xyz, image=image, proposal=proposal, group=group)


class BoardCloud(TwoColourCloud):
    def _draw_points(self, painter, pixels, intensity):
        if len(pixels):
            self._draw_batch(painter, pixels, intensity)


class BoardReview(QDialog):
    def __init__(self, session, camera, model, scene, data, parent=None):
        super().__init__(parent)
        self.session, self.camera, self.model, self.scene = session, camera, model, scene
        self.data = data
        group = data.get("group") or {}
        role = scene.parent.name if scene.parent.name in ("train","validation") else "train"
        label = group.get("label") or display_name("laser",f"{camera}_{model}",role,group_index(scene.name) or 1)
        self.setWindowTitle(label + " · 板面确认")
        self.setToolTip(str(scene))
        self.setWindowModality(Qt.WindowModal)
        self.resize(1100, 730)
        layout = QVBoxLayout(self)
        top = QHBoxLayout()
        self.candidates = QComboBox()
        for i, candidate in enumerate(data["report"]["candidates"]):
            distance = np.linalg.norm(candidate["center"])
            self.candidates.addItem(f"候选 {i + 1} · 中心距雷达约 {distance:.2f} m", i)
        top.addWidget(self.candidates)
        legend = QLabel("红色：候选板面    蓝色：其他点")
        top.addWidget(legend)
        top.addStretch()
        layout.addLayout(top)
        splitter = QSplitter(Qt.Horizontal)
        image = ImageView()
        image.show_image(data["image"])
        splitter.addWidget(image)
        self.cloud = BoardCloud()
        self.cloud.setMinimumSize(200, 180)
        self.cloud.set_source_label("PLAYBACK", session.data["lidar"][model]["frame"])
        splitter.addWidget(self.cloud)
        layout.addWidget(splitter, 1)
        self.metrics = QLabel()
        self.metrics.setWordWrap(True)
        layout.addWidget(self.metrics)
        self.buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        self.buttons.button(QDialogButtonBox.Ok).setText("确认板面")
        self.buttons.button(QDialogButtonBox.Cancel).setText("返回")
        self.buttons.accepted.connect(self.confirm_board)
        self.buttons.rejected.connect(self.reject)
        layout.addWidget(self.buttons)
        self.candidates.currentIndexChanged.connect(self.show_candidate)
        self.show_candidate()

    def show_candidate(self, *_):
        index = self.candidates.currentIndex()
        self.buttons.button(QDialogButtonBox.Ok).setEnabled(index >= 0)
        if index < 0:
            self.metrics.setText("本组原图和点云已保存，自动提取暂未检出完整四孔板。可返回后重新提取；仍失败时核对板位和孔后遮挡，无需立即重采。")
            background = self.data["xyz"][::max(1, len(self.data["xyz"]) // 30000)]
            self.cloud.set_points(np.column_stack((background, np.ones(len(background)))))
            return
        candidate = self.data["report"]["candidates"][index]
        xyz = self.data["xyz"]
        selected = xyz[roi_mask(xyz, candidate["roi"])]
        background = xyz[::max(1, len(xyz) // 30000)]
        selected = selected[::max(1, len(selected) // 15000)]
        self.cloud.set_points(np.vstack((np.column_stack((background, np.ones(len(background)))),
                                         np.column_stack((selected, np.zeros(len(selected)))))))
        # Face the board rather than fitting the entire surrounding scene.
        normal = np.asarray(candidate["roi"]["plane_normal"])
        self.cloud.center = np.asarray(candidate["center"])
        self.cloud.yaw = float(np.arctan2(normal[0], normal[1]))
        self.cloud.pitch = float(-np.arcsin(np.clip(normal[2], -1., 1.)))
        self.cloud.span = 2.2
        self.cloud.pan.setX(0)
        self.cloud.pan.setY(0)
        self.cloud.update()
        self.metrics.setText(f"四孔布局候选 · 点数 {candidate['points']:,} · 孔间距最大偏差 {candidate['geometry_error_m'] * 1000:.1f} mm · 尚未进行FAST外参求解")

    def confirm_board(self):
        try:
            confirm(self.session, self.camera, self.model, self.scene, self.candidates.currentIndex(),
                    expected_proposal=self.data["proposal"])
        except (ValueError, OSError, KeyError) as exc:
            QMessageBox.warning(self, "板面未确认", str(exc))
            return
        self.accept()
