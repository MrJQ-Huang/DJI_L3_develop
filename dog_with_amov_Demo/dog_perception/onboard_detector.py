"""Onboard 3D point cloud pedestrian detection, ground normalization, and tracking (Python 3.8+).

Designed to run directly on JueYing X30's x30-perception (.106, Intel i7-1185G7E AVX-512 VNNI)
with strict CPU thread capping (3 threads, low priority) and zero GPU dependency.
"""

from collections import deque
import math
from pathlib import Path
import time
from typing import Dict, List, Optional, Tuple

import numpy as np


def wrap_angle(rad: float) -> float:
    return float((rad + math.pi) % (2.0 * math.pi) - math.pi)


def wrap_angles_np(rad: np.ndarray) -> np.ndarray:
    return (rad + np.pi) % (2.0 * np.pi) - np.pi


def quat_to_rotmat(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n < 1e-8:
        return np.eye(3, dtype=np.float32)
    qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    xx, yy, zz = qx * qx, qy * qy, qz * qz
    xy, xz, yz = qx * qy, qx * qz, qy * qz
    wx, wy, wz = qw * qx, qw * qy, qw * qz
    return np.array(
        [
            [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
            [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
            [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
        ],
        dtype=np.float32,
    )


def yaw_rotmat(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float32)


def lowest_plane_peak(z_vals: np.ndarray, bin_size: float = 0.05) -> Optional[float]:
    if len(z_vals) < 40:
        return None
    bins = np.floor(z_vals / bin_size).astype(np.int32)
    origin = int(bins.min()) - 1
    hist = np.bincount(bins - origin, minlength=int(bins.max()) - origin + 3)
    peaks = (hist[1:-1] >= hist[:-2]) & (hist[1:-1] >= hist[2:])
    min_support = max(25, int(0.03 * len(z_vals)), int(0.20 * hist.max()))
    cands = np.flatnonzero(peaks & (hist[1:-1] >= min_support)) + 1
    if len(cands) == 0:
        return None
    chosen = int(cands[0])
    center = (origin + chosen + 0.5) * bin_size
    inliers = z_vals[np.abs(z_vals - center) <= 0.06]
    return float(np.median(inliers)) if len(inliers) > 0 else float(center)


class DogGroundNormalizer:
    """Removes dog self-reflections, levels roll/pitch, and normalizes floor height to Z=0."""

    def __init__(
        self,
        self_box: Tuple[float, float, float, float, float, float] = (-0.58, 0.58, -0.34, 0.34, -0.55, 0.35),
        init_floor_z: float = -0.15,
    ):
        self.self_box = self_box
        self.floor_z = float(init_floor_z)
        self.initialized = False
        self.floor_state = "HOLD"
        self._jump_streak = 0
        self._last_update_s = 0.0

    def process(
        self,
        xyzi: np.ndarray,
        quat_map_base: Optional[List[float]] = None,
        now_s: Optional[float] = None,
    ) -> Tuple[np.ndarray, np.ndarray, float, str]:
        """Returns (ground_xyzi, R_level_from_base, z_floor_level, floor_state)."""
        now_s = time.monotonic() if now_s is None else now_s
        if len(xyzi) == 0:
            return np.empty((0, 4), dtype=np.float32), np.eye(3, dtype=np.float32), self.floor_z, "INVALID"

        # 1. Fast 28m ROI pre-filter + self-mask in base_link (remove torso & swinging legs)
        x0, x1, y0, y1, z0, z1 = self.self_box
        roi_and_not_self = (
            (np.abs(xyzi[:, 0]) <= 28.0)
            & (np.abs(xyzi[:, 1]) <= 28.0)
            & (xyzi[:, 2] >= -1.60)
            & (xyzi[:, 2] <= 3.20)
            & ~(
                (xyzi[:, 0] >= x0)
                & (xyzi[:, 0] <= x1)
                & (xyzi[:, 1] >= y0)
                & (xyzi[:, 1] <= y1)
                & (xyzi[:, 2] >= z0)
                & (xyzi[:, 2] <= z1)
            )
        )
        pts = xyzi[roi_and_not_self].copy()
        if len(pts) == 0:
            return np.empty((0, 4), dtype=np.float32), np.eye(3, dtype=np.float32), self.floor_z, "INVALID"

        # 2. Extract gravity-leveled body frame (remove roll & pitch while keeping dog's heading +X)
        r_level_from_base = np.eye(3, dtype=np.float32)
        if quat_map_base is not None and len(quat_map_base) == 4:
            r_map_base = quat_to_rotmat(*quat_map_base)
            yaw = math.atan2(float(r_map_base[1, 0]), float(r_map_base[0, 0]))
            r_level_from_base = yaw_rotmat(-yaw) @ r_map_base
            # Guard against corrupt tilt > 40 deg
            if r_level_from_base[2, 2] < 0.75:
                r_level_from_base = np.eye(3, dtype=np.float32)

        pts[:, :3] = pts[:, :3] @ r_level_from_base.T

        # 3. Estimate near-field ground plane Z (handles lying ~ -0.11m vs standing ~ -0.48m)
        rad = np.hypot(pts[:, 0], pts[:, 1])
        near_z = pts[(rad >= 0.70) & (rad <= 5.0) & (pts[:, 2] >= -0.95) & (pts[:, 2] <= 0.12), 2]
        cand = lowest_plane_peak(near_z)
        if cand is not None and -0.85 <= cand <= 0.08:
            if not self.initialized:
                self.floor_z = cand
                self.initialized = True
                self._jump_streak = 0
            else:
                diff = cand - self.floor_z
                if abs(diff) > 0.14:
                    # Fast stand-up / lie-down transition confirmation (2 consecutive frames)
                    self._jump_streak += 1
                    if self._jump_streak >= 2:
                        self.floor_z = cand
                        self._jump_streak = 0
                else:
                    self._jump_streak = 0
                    self.floor_z = 0.75 * self.floor_z + 0.25 * cand
            self._last_update_s = now_s
            self.floor_state = "VALID"
        else:
            age = now_s - self._last_update_s if self.initialized else 999.0
            self.floor_state = "HOLD" if age < 1.5 else "INVALID"

        pts[:, 2] -= self.floor_z
        return pts, r_level_from_base, float(self.floor_z), self.floor_state

    @staticmethod
    def ground_box_to_base(box_ground: np.ndarray, r_level_from_base: np.ndarray, floor_z: float) -> np.ndarray:
        """Transform [cx, cy, cz, dx, dy, dz, yaw] from leveled dog_ground G back to base_link B."""
        center_level = np.array([box_ground[0], box_ground[1], box_ground[2] + floor_z], dtype=np.float32)
        center_base = r_level_from_base.T @ center_level
        dir_level = np.array([math.cos(box_ground[6]), math.sin(box_ground[6]), 0.0], dtype=np.float32)
        dir_base = r_level_from_base.T @ dir_level
        yaw_base = math.atan2(float(dir_base[1]), float(dir_base[0]))
        out = np.array(box_ground, dtype=np.float32, copy=True)
        out[0], out[1], out[2] = center_base[0], center_base[1], center_base[2]
        out[6] = yaw_base
        return out


def build_pillars_10feat(
    pts_4d: np.ndarray,
    min_x: float,
    max_x: float,
    min_y: float,
    max_y: float,
    min_z: float,
    max_z: float,
    vx: float,
    vy: float,
    vz: float,
    nx: int,
    ny: int,
    max_pillars: int,
    max_pts_per_pillar: int = 32,
) -> Tuple[np.ndarray, np.ndarray, int]:
    """Fast vectorized NumPy pillarization matching CUDA-PointPillars / CenterPoint 10-feature layout.

    Returns:
      voxels: (num_valid, 32, 10) float32
      cell_yx: (num_valid, 2) int32 -> (y_idx, x_idx)
      num_valid: int
    """
    if len(pts_4d) == 0:
        return (
            np.zeros((0, max_pts_per_pillar, 10), dtype=np.float32),
            np.zeros((0, 2), dtype=np.int32),
            0,
        )

    mask = (
        (pts_4d[:, 0] >= min_x)
        & (pts_4d[:, 0] < max_x)
        & (pts_4d[:, 1] >= min_y)
        & (pts_4d[:, 1] < max_y)
        & (pts_4d[:, 2] >= min_z)
        & (pts_4d[:, 2] < max_z)
    )
    p = pts_4d[mask]
    if len(p) == 0:
        return (
            np.zeros((0, max_pts_per_pillar, 10), dtype=np.float32),
            np.zeros((0, 2), dtype=np.int32),
            0,
        )

    ix = np.floor((p[:, 0] - min_x) / vx).astype(np.int32)
    iy = np.floor((p[:, 1] - min_y) / vy).astype(np.int32)
    valid_idx = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
    p = p[valid_idx]
    ix = ix[valid_idx]
    iy = iy[valid_idx]
    if len(p) == 0:
        return (
            np.zeros((0, max_pts_per_pillar, 10), dtype=np.float32),
            np.zeros((0, 2), dtype=np.int32),
            0,
        )

    cell = iy * nx + ix
    order = np.argsort(cell, kind="mergesort")
    cell_sorted = cell[order]
    p_sorted = p[order]

    is_first = np.empty(len(cell_sorted), dtype=bool)
    is_first[0] = True
    is_first[1:] = cell_sorted[1:] != cell_sorted[:-1]
    starts = np.flatnonzero(is_first)
    unique_cells = cell_sorted[starts]
    counts = np.diff(np.append(starts, len(cell_sorted)))

    n_pillars = len(unique_cells)
    if n_pillars > max_pillars:
        # Prioritize closer pillars so near-field pedestrians are never truncated by distant walls
        uy = unique_cells // nx
        ux = unique_cells % nx
        cx_approx = min_x + (ux + 0.5) * vx
        cy_approx = min_y + (uy + 0.5) * vy
        dist2 = cx_approx * cx_approx + cy_approx * cy_approx
        keep_p = np.argpartition(dist2, max_pillars)[:max_pillars]
        keep_p.sort()
        unique_cells = unique_cells[keep_p]
        starts = starts[keep_p]
        counts = counts[keep_p]
        n_pillars = max_pillars
        # Filter points to kept pillars via rank extraction below
        kept_counts = np.minimum(counts, max_pts_per_pillar)
        total_kept = int(kept_counts.sum())
        p_idx = np.repeat(starts, kept_counts) + (
            np.arange(total_kept, dtype=np.int32)
            - np.repeat(np.cumsum(kept_counts, dtype=np.int32) - kept_counts, kept_counts)
        )
        pillar_id = np.repeat(np.arange(n_pillars, dtype=np.int32), kept_counts)
        slot_id = np.arange(total_kept, dtype=np.int32) - np.repeat(
            np.cumsum(kept_counts, dtype=np.int32) - kept_counts, kept_counts
        )
        pts_used = p_sorted[p_idx]
    else:
        group_start_for_pt = np.maximum.accumulate(np.where(is_first, np.arange(len(cell_sorted)), 0))
        slot_all = np.arange(len(cell_sorted), dtype=np.int32) - group_start_for_pt
        pillar_all = np.cumsum(is_first, dtype=np.int32) - 1
        keep_mask = slot_all < max_pts_per_pillar
        pts_used = p_sorted[keep_mask]
        pillar_id = pillar_all[keep_mask]
        slot_id = slot_all[keep_mask]
        kept_counts = np.minimum(counts, max_pts_per_pillar)

    voxels = np.zeros((n_pillars, max_pts_per_pillar, 10), dtype=np.float32)
    voxels[pillar_id, slot_id, 0:4] = pts_used

    # Mean over valid points in each pillar
    sum_xyz = np.zeros((n_pillars, 3), dtype=np.float32)
    np.add.at(sum_xyz, pillar_id, pts_used[:, :3])
    mean_xyz = sum_xyz / kept_counts[:, None].astype(np.float32)

    uy = (unique_cells // nx).astype(np.int32)
    ux = (unique_cells % nx).astype(np.int32)
    center_x = min_x + (ux.astype(np.float32) + 0.5) * vx
    center_y = min_y + (uy.astype(np.float32) + 0.5) * vy
    center_z = min_z + 0.5 * vz

    voxels[pillar_id, slot_id, 4:7] = pts_used[:, :3] - mean_xyz[pillar_id]
    voxels[pillar_id, slot_id, 7] = pts_used[:, 0] - center_x[pillar_id]
    voxels[pillar_id, slot_id, 8] = pts_used[:, 1] - center_y[pillar_id]
    voxels[pillar_id, slot_id, 9] = pts_used[:, 2] - center_z

    cell_yx = np.column_stack((uy, ux)).astype(np.int32)
    return voxels, cell_yx, n_pillars


def circle_and_aa_nms(boxes: np.ndarray, min_center_dist: float = 0.42) -> np.ndarray:
    """Fast pedestrian NMS for ~0.68x0.65m upright boxes ([x, y, z, dx, dy, dz, yaw, score])."""
    if len(boxes) == 0:
        return np.empty((0, 8), dtype=np.float32)
    order = np.argsort(-boxes[:, 7])
    ordered = boxes[order]
    kept = []
    min_d2 = min_center_dist * min_center_dist
    while len(ordered) > 0 and len(kept) < 64:
        cur = ordered[0]
        kept.append(cur)
        if len(ordered) == 1:
            break
        rest = ordered[1:]
        d2 = (rest[:, 0] - cur[0]) ** 2 + (rest[:, 1] - cur[1]) ** 2
        dz = np.abs(rest[:, 2] - cur[2])
        ordered = rest[(d2 > min_d2) | (dz > 0.65)]
    return np.asarray(kept, dtype=np.float32).reshape(-1, 8)


def count_points_in_boxes(points_xyz: np.ndarray, boxes: np.ndarray) -> List[int]:
    """Count real LiDAR points inside each 3D box [cx, cy, cz, dx, dy, dz, yaw, ...]."""
    if len(boxes) == 0:
        return []
    if len(points_xyz) == 0:
        return [0] * len(boxes)
    counts = []
    for b in boxes:
        cx, cy, cz, dx, dy, dz, yaw = (float(v) for v in b[:7])
        # Fast bounding radius pre-filter
        rad = 0.5 * math.hypot(dx, dy) + 0.05
        sub = points_xyz[
            (np.abs(points_xyz[:, 0] - cx) <= rad)
            & (np.abs(points_xyz[:, 1] - cy) <= rad)
            & (np.abs(points_xyz[:, 2] - cz) <= 0.5 * dz + 0.05)
        ]
        if len(sub) == 0:
            counts.append(0)
            continue
        c, s = math.cos(yaw), math.sin(yaw)
        rel = sub[:, :2] - np.array([cx, cy], dtype=np.float32)
        lx = c * rel[:, 0] + s * rel[:, 1]
        ly = -s * rel[:, 0] + c * rel[:, 1]
        inside = (np.abs(lx) <= 0.5 * dx + 0.04) & (np.abs(ly) <= 0.5 * dy + 0.04)
        counts.append(int(np.count_nonzero(inside)))
    return counts


class OpenVinoPointPillarsDetector:
    """Dual-hemisphere batch=2 cropped PointPillars pedestrian detector on OpenVINO CPU."""

    FULL_H = 496
    FULL_W = 432
    FULL_MIN_Y = -39.68
    FULL_SPAN_X = 69.12
    FULL_SPAN_Y = 79.36
    VOXEL_X = 0.16
    VOXEL_Y = 0.16
    VOXEL_Z = 4.0
    MIN_Z = -3.0
    MAX_Z = 1.0
    KITTI_SENSOR_Z = 1.73

    # Pedestrian anchors 2 & 3 from lidar-postprocess.hpp
    PED_DXA = 0.80
    PED_DYA = 0.60
    PED_DZA = 1.73
    PED_ZA = 1.73 * 0.5 + (-0.60)  # 0.265
    PED_DIAG = math.hypot(0.80, 0.60)  # 1.0
    PED_RA = np.array([0.0, 1.57], dtype=np.float32)
    DIR_OFFSET = 0.78539
    DIR_PERIOD = math.pi

    def __init__(
        self,
        model_dir: Path,
        grid_hw: Tuple[int, int] = (256, 136),
        use_int8: bool = True,
        num_threads: int = 3,
        max_pillars_per_side: int = 2500,
    ):
        import openvino as ov

        self.model_dir = Path(model_dir)
        self.h_crop, self.w_crop = int(grid_hw[0]), int(grid_hw[1])
        self.max_pillars = int(max_pillars_per_side)
        self.r0 = (self.FULL_H - self.h_crop) // 2
        self.min_x = 0.0
        self.max_x = self.w_crop * self.VOXEL_X
        self.min_y = self.FULL_MIN_Y + self.r0 * self.VOXEL_Y
        self.max_y = self.min_y + self.h_crop * self.VOXEL_Y

        # Precompute original anchor phase grid (exact match to lidar-postprocess.cu)
        fh, fw = self.h_crop // 2, self.w_crop // 2
        cols = np.arange(fw, dtype=np.float32)
        rows = np.arange(fh, dtype=np.float32) + (self.r0 // 2)
        self.xa_grid = (cols * (self.FULL_SPAN_X / 215.0))[None, :, None]  # (1, fw, 1)
        self.ya_grid = (self.FULL_MIN_Y + rows * (self.FULL_SPAN_Y / 247.0))[:, None, None]  # (fh, 1, 1)

        pfe_path = self.model_dir / "pp_pfe.onnx"
        tag = f"{self.h_crop}x{self.w_crop}"
        int8_path = self.model_dir / f"pp_rpn_{tag}_int8.onnx"
        fp32_path = self.model_dir / f"pp_rpn_{tag}_fp32.onnx"
        rpn_path = int8_path if (use_int8 and int8_path.is_file()) else fp32_path
        self.precision = "int8" if rpn_path == int8_path else "fp32"

        core = ov.Core()
        ov_cfg = {
            "INFERENCE_NUM_THREADS": int(num_threads),
            "NUM_STREAMS": "1",
            "ENABLE_CPU_PINNING": "NO",
        }
        self.pfe_compiled = core.compile_model(str(pfe_path), "CPU", ov_cfg)
        self.rpn_compiled = core.compile_model(str(rpn_path), "CPU", ov_cfg)
        self.pfe_req = self.pfe_compiled.create_infer_request()
        self.rpn_req = self.rpn_compiled.create_infer_request()

    def prepare_bev_pair(self, ground_xyzi: np.ndarray) -> np.ndarray:
        """Build batch=2 BEV tensor [2, 64, H_crop, W_crop] for front (+1) and back (-1) hemispheres."""
        bev = np.zeros((2, 64, self.h_crop, self.w_crop), dtype=np.float32)
        if len(ground_xyzi) == 0:
            return bev

        scaled_i = np.sqrt(np.clip(ground_xyzi[:, 3], 0.0, 255.0) / 255.0) * 0.55
        for b_idx, direction in enumerate((1.0, -1.0)):
            sel_mask = ground_xyzi[:, 0] * direction >= -0.4
            if not np.any(sel_mask):
                continue
            sub = np.empty((int(np.count_nonzero(sel_mask)), 4), dtype=np.float32)
            sub[:, 0] = ground_xyzi[sel_mask, 0] * direction + 0.4
            sub[:, 1] = ground_xyzi[sel_mask, 1] * direction
            sub[:, 2] = ground_xyzi[sel_mask, 2] - self.KITTI_SENSOR_Z
            sub[:, 3] = scaled_i[sel_mask]

            voxels, cell_yx, n_valid = build_pillars_10feat(
                sub,
                self.min_x,
                self.max_x,
                self.min_y,
                self.max_y,
                self.MIN_Z,
                self.MAX_Z,
                self.VOXEL_X,
                self.VOXEL_Y,
                self.VOXEL_Z,
                self.w_crop,
                self.h_crop,
                self.max_pillars,
            )
            if n_valid == 0:
                continue
            pfe_out = self.pfe_req.infer({0: voxels})[self.pfe_compiled.output(0)]
            feats = np.asarray(pfe_out, dtype=np.float32).reshape(n_valid, 64)
            bev[b_idx, :, cell_yx[:, 0], cell_yx[:, 1]] = feats
        return bev

    def detect_ground(
        self,
        ground_xyzi: np.ndarray,
        confidence: float = 0.34,
        min_points_in_box: int = 6,
    ) -> np.ndarray:
        """Detect 3D pedestrians in leveled ground frame G (floor Z = 0).

        Returns (M, 8) float32 boxes: [cx, cy, cz, dx, dy, dz, yaw, score].
        """
        if len(ground_xyzi) < 20:
            return np.empty((0, 8), dtype=np.float32)

        bev = self.prepare_bev_pair(ground_xyzi)
        if not np.any(bev):
            return np.empty((0, 8), dtype=np.float32)

        outs = self.rpn_req.infer({0: bev})
        cls_preds = np.asarray(outs[self.rpn_compiled.output("cls_preds")], dtype=np.float32)
        box_preds = np.asarray(outs[self.rpn_compiled.output("box_preds")], dtype=np.float32)
        dir_preds = np.asarray(outs[self.rpn_compiled.output("dir_cls_preds")], dtype=np.float32)

        fh, fw = self.h_crop // 2, self.w_crop // 2
        cls_preds = cls_preds.reshape(2, fh, fw, 6, 3)
        box_preds = box_preds.reshape(2, fh, fw, 6, 7)
        dir_preds = dir_preds.reshape(2, fh, fw, 6, 2)

        # Pedestrian anchors are index 2 & 3, pedestrian class is index 1
        ped_logits = cls_preds[:, :, :, 2:4, 1]  # (2, fh, fw, 2)
        min_logit = math.log(confidence / max(1e-6, 1.0 - confidence))

        all_cands = []
        for b_idx, direction in enumerate((1.0, -1.0)):
            iy, ix, ia = np.nonzero(ped_logits[b_idx] >= min_logit)
            if len(ix) == 0:
                continue
            scores = 1.0 / (1.0 + np.exp(-ped_logits[b_idx, iy, ix, ia]))
            if len(scores) > 256:
                top_k = np.argpartition(scores, -256)[-256:]
                iy, ix, ia, scores = iy[top_k], ix[top_k], ia[top_k], scores[top_k]

            enc = box_preds[b_idx, iy, ix, 2 + ia]  # (K, 7)
            dcls = dir_preds[b_idx, iy, ix, 2 + ia]  # (K, 2)

            xa = self.xa_grid[0, ix, 0]
            ya = self.ya_grid[iy, 0, 0]
            ra = self.PED_RA[ia]

            x_p = enc[:, 0] * self.PED_DIAG + xa
            y_p = enc[:, 1] * self.PED_DIAG + ya
            z_p = enc[:, 2] * self.PED_DZA + self.PED_ZA
            dx = np.exp(np.clip(enc[:, 3], -3.0, 2.0)) * self.PED_DXA
            dy = np.exp(np.clip(enc[:, 4], -3.0, 2.0)) * self.PED_DYA
            dz = np.exp(np.clip(enc[:, 5], -3.0, 2.0)) * self.PED_DZA
            rot_raw = enc[:, 6] + ra

            dir_label = (dcls[:, 0] <= dcls[:, 1]).astype(np.float32)
            val = rot_raw - self.DIR_OFFSET
            dir_rot = val - np.floor(val / (self.DIR_PERIOD + 1e-8)) * self.DIR_PERIOD
            yaw = dir_rot + self.DIR_OFFSET + self.DIR_PERIOD * dir_label

            # Restore hemisphere transform back to dog_ground G (floor Z = 0)
            cx = direction * (x_p - 0.4)
            cy = direction * y_p
            cz = z_p + self.KITTI_SENSOR_Z
            if direction < 0:
                yaw = wrap_angles_np(yaw + np.pi)
            else:
                yaw = wrap_angles_np(yaw)

            hemi_boxes = np.column_stack((cx, cy, cz, dx, dy, dz, yaw, scores)).astype(np.float32)
            # Physical pedestrian sanity filter: foot near ground & plausible human size
            foot_z = hemi_boxes[:, 2] - 0.5 * hemi_boxes[:, 5]
            valid = (
                np.isfinite(hemi_boxes).all(axis=1)
                & (foot_z >= -0.42)
                & (foot_z <= 0.55)
                & (hemi_boxes[:, 5] >= 1.05)
                & (hemi_boxes[:, 5] <= 2.35)
                & (hemi_boxes[:, 3] <= 1.45)
                & (hemi_boxes[:, 4] <= 1.45)
            )
            hemi_boxes = circle_and_aa_nms(hemi_boxes[valid], min_center_dist=0.40)
            if len(hemi_boxes) > 0:
                all_cands.append(hemi_boxes)

        if not all_cands:
            return np.empty((0, 8), dtype=np.float32)

        merged = circle_and_aa_nms(np.concatenate(all_cands, axis=0), min_center_dist=0.45)
        if min_points_in_box > 0 and len(merged) > 0:
            pt_counts = count_points_in_boxes(ground_xyzi[:, :3], merged)
            keep = [i for i, c in enumerate(pt_counts) if c >= min_points_in_box]
            merged = merged[keep] if keep else np.empty((0, 8), dtype=np.float32)
        return merged


class OpenVinoCenterPointDetector:
    """Cropped 320x320 ([-25.6, +25.6]m) CenterPoint 360° pedestrian detector with cp_ros_v1 yaw fix."""

    def __init__(self, model_dir: Path, grid_hw: int = 320, num_threads: int = 3, max_pillars: int = 16000):
        import openvino as ov

        self.model_dir = Path(model_dir)
        self.hw = int(grid_hw)
        self.max_pillars = int(max_pillars)
        self.vx = 0.16
        self.vy = 0.16
        self.vz = 8.0
        self.half_span = 0.5 * self.hw * self.vx  # 25.6 m for 320
        self.min_z = -3.0
        self.max_z = 5.0
        self.downsample = 4
        self.precision = "fp32"

        core = ov.Core()
        ov_cfg = {
            "INFERENCE_NUM_THREADS": int(num_threads),
            "NUM_STREAMS": "1",
            "ENABLE_CPU_PINNING": "NO",
        }
        self.pfe_compiled = core.compile_model(str(self.model_dir / "cp_pfe.onnx"), "CPU", ov_cfg)
        self.rpn_compiled = core.compile_model(str(self.model_dir / f"cp_rpn_{self.hw}_fp32.onnx"), "CPU", ov_cfg)
        self.pfe_req = self.pfe_compiled.create_infer_request()
        self.rpn_req = self.rpn_compiled.create_infer_request()

    def detect_ground(
        self,
        ground_xyzi: np.ndarray,
        confidence: float = 0.34,
        min_points_in_box: int = 6,
    ) -> np.ndarray:
        if len(ground_xyzi) < 20:
            return np.empty((0, 8), dtype=np.float32)

        xyzt = np.empty((len(ground_xyzi), 4), dtype=np.float32)
        xyzt[:, :3] = ground_xyzi[:, :3]
        xyzt[:, 3] = 0.0  # single-sweep age_s = 0

        voxels, cell_yx, n_valid = build_pillars_10feat(
            xyzt,
            -self.half_span,
            self.half_span,
            -self.half_span,
            self.half_span,
            self.min_z,
            self.max_z,
            self.vx,
            self.vy,
            self.vz,
            self.hw,
            self.hw,
            self.max_pillars,
        )
        if n_valid == 0:
            return np.empty((0, 8), dtype=np.float32)

        pfe_out = self.pfe_req.infer({0: voxels})[self.pfe_compiled.output(0)]
        feats = np.asarray(pfe_out, dtype=np.float32).reshape(n_valid, 32)

        bev = np.zeros((1, 32, self.hw, self.hw), dtype=np.float32)
        bev[0, :, cell_yx[:, 0], cell_yx[:, 1]] = feats

        outs = self.rpn_req.infer({0: bev})
        heat = np.asarray(outs[self.rpn_compiled.output("heatmap")], dtype=np.float32)[0]
        reg = np.asarray(outs[self.rpn_compiled.output("reg")], dtype=np.float32)[0]
        height = np.asarray(outs[self.rpn_compiled.output("height")], dtype=np.float32)[0]
        dim = np.asarray(outs[self.rpn_compiled.output("dim")], dtype=np.float32)[0]
        rot = np.asarray(outs[self.rpn_compiled.output("rot")], dtype=np.float32)[0]

        # Class 4 is PEDESTRIAN in ["CAR", "TRUCK", "BUS", "BICYCLE", "PEDESTRIAN"]
        person_Idx = 4
        person = heat[person_Idx]
        min_logit = math.log(confidence / max(1e-6, 1.0 - confidence))
        iy, ix = np.nonzero(person >= min_logit)
        if len(ix) == 0:
            return np.empty((0, 8), dtype=np.float32)
        is_top_cls = np.argmax(heat[:, iy, ix], axis=0) == person_Idx
        iy, ix = iy[is_top_cls], ix[is_top_cls]
        if len(ix) == 0:
            return np.empty((0, 8), dtype=np.float32)

        if len(ix) > 256:
            top_k = np.argpartition(person[iy, ix], -256)[-256:]
            iy, ix = iy[top_k], ix[top_k]

        step = self.vx * self.downsample  # 0.64 m
        cx = step * (ix.astype(np.float32) + reg[0, iy, ix]) - self.half_span
        cy = step * (iy.astype(np.float32) + reg[1, iy, ix]) - self.half_span
        cz = height[0, iy, ix]
        dims = np.exp(np.clip(dim[:, iy, ix], -3.0, 3.0))
        dx, dy, dz = dims[1], dims[0], dims[2]

        # cp_ros_v1 yaw fix verified with +30 deg non-square rotation test
        raw_yaw = np.arctan2(rot[0, iy, ix], rot[1, iy, ix])
        yaw = wrap_angles_np(-raw_yaw - 0.5 * np.pi)
        scores = 1.0 / (1.0 + np.exp(-person[iy, ix]))

        boxes = np.column_stack((cx, cy, cz, dx, dy, dz, yaw, scores)).astype(np.float32)
        foot_z = boxes[:, 2] - 0.5 * boxes[:, 5]
        valid = np.isfinite(boxes).all(axis=1) & (foot_z >= -0.45) & (foot_z <= 0.55)
        merged = circle_and_aa_nms(boxes[valid], min_center_dist=0.50)
        if min_points_in_box > 0 and len(merged) > 0:
            pt_counts = count_points_in_boxes(ground_xyzi[:, :3], merged)
            keep = [i for i, c in enumerate(pt_counts) if c >= min_points_in_box]
            merged = merged[keep] if keep else np.empty((0, 8), dtype=np.float32)
        return merged


class _TrackState:
    def __init__(self, track_id: int, pos_w: np.ndarray, size: np.ndarray, yaw_w: float, score: float, stamp_s: float):
        self.track_id = track_id
        self.pos_w = pos_w.astype(np.float64)
        self.vel_xy = np.zeros(2, dtype=np.float64)
        self.size = size.astype(np.float64)
        self.yaw_w = float(yaw_w)
        self.score = float(score)
        self.hits = 1
        self.misses = 0
        self.first_seen_s = stamp_s
        self.last_measured_s = stamp_s
        self.last_predict_s = stamp_s
        self.num_points = 0

    def predict(self, now_s: float):
        dt = max(0.0, min(0.8, now_s - self.last_predict_s))
        if dt > 0:
            self.pos_w[0] += self.vel_xy[0] * dt
            self.pos_w[1] += self.vel_xy[1] * dt
            self.last_predict_s = now_s

    def update(self, meas_pos_w: np.ndarray, meas_size: np.ndarray, meas_yaw_w: float, score: float, stamp_s: float, n_pts: int):
        dt_meas = stamp_s - self.last_measured_s
        if 0.03 <= dt_meas <= 0.85:
            inst_v = (meas_pos_w[:2] - self.pos_w[:2]) / max(0.08, dt_meas)
            # Note: pos_w was already predicted; blend measurement residual smoothly
            inst_speed = float(np.hypot(inst_v[0], inst_v[1]))
            if inst_speed > 4.5:
                inst_v *= 4.5 / inst_speed
            alpha_v = 0.35 if self.hits >= 2 else 0.55
            self.vel_xy = (1.0 - alpha_v) * self.vel_xy + alpha_v * (self.vel_xy + 0.55 * inst_v)
            sp = float(np.hypot(self.vel_xy[0], self.vel_xy[1]))
            if sp > 3.8:
                self.vel_xy *= 3.8 / sp

        self.pos_w = 0.30 * self.pos_w + 0.70 * meas_pos_w
        self.size = 0.65 * self.size + 0.35 * meas_size
        # Smooth yaw modulo pi (orientation axis equivalence)
        diff = wrap_angle(meas_yaw_w - self.yaw_w)
        if diff > 0.5 * math.pi:
            diff -= math.pi
        elif diff < -0.5 * math.pi:
            diff += math.pi
        self.yaw_w = wrap_angle(self.yaw_w + 0.40 * diff)
        self.score = float(score)
        self.hits += 1
        self.misses = 0
        self.last_measured_s = stamp_s
        self.last_predict_s = stamp_s
        self.num_points = int(n_pts)


class PedestrianTracker3D:
    """World-frame (map_dog) 3D pedestrian tracker decoupling dog ego-motion from human walking speed."""

    def __init__(self, assoc_gate_m: float = 1.35, max_coast_s: float = 0.55, min_hits: int = 2):
        self.assoc_gate_m = float(assoc_gate_m)
        self.max_coast_s = float(max_coast_s)
        self.min_hits = int(min_hits)
        self.next_id = 1
        self.tracks: List[_TrackState] = []

    def update(
        self,
        boxes_ground: np.ndarray,
        point_counts: List[int],
        stamp_s: float,
        r_level_from_base: np.ndarray,
        floor_z: float,
        pose_valid: bool,
        t_map_base_xyz: List[float],
        t_map_base_quat: List[float],
    ) -> List[Dict]:
        if pose_valid:
            r_map_base = quat_to_rotmat(*t_map_base_quat)
            t_map_base = np.asarray(t_map_base_xyz, dtype=np.float64)
        else:
            r_map_base = np.eye(3, dtype=np.float64)
            t_map_base = np.zeros(3, dtype=np.float64)

        # Predict existing tracks to stamp_s
        for tr in self.tracks:
            tr.predict(stamp_s)

        # Convert current detections G -> B -> W
        meas_list = []
        for idx in range(len(boxes_ground)):
            bg = boxes_ground[idx]
            bb = DogGroundNormalizer.ground_box_to_base(bg, r_level_from_base, floor_z)
            pos_w = r_map_base.astype(np.float64) @ bb[:3].astype(np.float64) + t_map_base
            dir_b = np.array([math.cos(bb[6]), math.sin(bb[6]), 0.0], dtype=np.float64)
            dir_w = r_map_base.astype(np.float64) @ dir_b
            yaw_w = math.atan2(float(dir_w[1]), float(dir_w[0]))
            n_pts = point_counts[idx] if idx < len(point_counts) else 0
            meas_list.append((bg, bb, pos_w, bb[3:6].astype(np.float64), yaw_w, float(bg[7]), n_pts))

        # Greedy minimum-distance assignment (identical to Hungarian for well-separatedNMS boxes)
        unmatched_tracks = set(range(len(self.tracks)))
        unmatched_meas = set(range(len(meas_list)))
        pairs = []
        for ti, tr in enumerate(self.tracks):
            for mi, m in enumerate(meas_list):
                d_xy = float(np.hypot(tr.pos_w[0] - m[2][0], tr.pos_w[1] - m[2][1]))
                d_z = abs(float(tr.pos_w[2] - m[2][2]))
                if d_xy <= self.assoc_gate_m and d_z <= 1.10:
                    pairs.append((d_xy, ti, mi))
        pairs.sort(key=lambda x: x[0])

        matched_meas_for_track = {}
        for _, ti, mi in pairs:
            if ti in unmatched_tracks and mi in unmatched_meas:
                unmatched_tracks.remove(ti)
                unmatched_meas.remove(mi)
                matched_meas_for_track[ti] = meas_list[mi]
                _, _, pos_w, sz, yaw_w, sc, n_pts = meas_list[mi]
                self.tracks[ti].update(pos_w, sz, yaw_w, sc, stamp_s, n_pts)

        for ti in list(unmatched_tracks):
            self.tracks[ti].misses += 1

        for mi in sorted(unmatched_meas):
            _, _, pos_w, sz, yaw_w, sc, n_pts = meas_list[mi]
            nt = _TrackState(self.next_id, pos_w, sz, yaw_w, sc, stamp_s)
            nt.num_points = n_pts
            self.next_id += 1
            self.tracks.append(nt)

        # Prune expired tracks
        self.tracks = [
            tr for tr in self.tracks if (stamp_s - tr.last_measured_s) <= self.max_coast_s
        ]

        # Build output detections (expressed in both base_link B for RViz2 and map_dog W for fusion/dataset)
        r_base_map = r_map_base.T.astype(np.float64)
        results = []
        for tr in self.tracks:
            confirmed = (tr.hits >= self.min_hits) or (tr.score >= 0.48 and tr.num_points >= 12)
            if not confirmed:
                continue
            is_predicted = (stamp_s - tr.last_measured_s) > 1e-4

            pos_b = r_base_map @ (tr.pos_w - t_map_base)
            dir_w = np.array([math.cos(tr.yaw_w), math.sin(tr.yaw_w), 0.0], dtype=np.float64)
            dir_b = r_base_map @ dir_w
            yaw_b = math.atan2(float(dir_b[1]), float(dir_b[0]))

            # Ground-leveled coordinates
            pos_lvl = r_level_from_base.astype(np.float64) @ pos_b
            pos_g = [float(pos_lvl[0]), float(pos_lvl[1]), float(pos_lvl[2] - floor_z)]
            dir_g = r_level_from_base.astype(np.float64) @ dir_b
            yaw_g = math.atan2(float(dir_g[1]), float(dir_g[0]))

            dx, dy, dz = float(tr.size[0]), float(tr.size[1]), float(tr.size[2])
            dist_m = float(math.hypot(pos_b[0], pos_b[1]))
            bearing_deg = float(math.degrees(math.atan2(pos_b[1], pos_b[0])))
            speed_mps = float(math.hypot(tr.vel_xy[0], tr.vel_xy[1]))

            results.append(
                {
                    "track_id": int(tr.track_id),
                    "category": "person",
                    "source": "lidar",
                    "frame_id": "base_link",
                    "score": round(float(tr.score), 4),
                    "num_points_in_box": int(tr.num_points),
                    "predicted": bool(is_predicted),
                    "yaw_valid": True,
                    "box": [round(float(pos_b[0]), 4), round(float(pos_b[1]), 4), round(float(pos_b[2]), 4), round(dx, 3), round(dy, 3), round(dz, 3), round(yaw_b, 4)],
                    "box_ground": [round(pos_g[0], 4), round(pos_g[1], 4), round(pos_g[2], 4), round(dx, 3), round(dy, 3), round(dz, 3), round(yaw_g, 4)],
                    "box_map": [round(float(tr.pos_w[0]), 4), round(float(tr.pos_w[1]), 4), round(float(tr.pos_w[2]), 4), round(dx, 3), round(dy, 3), round(dz, 3), round(float(tr.yaw_w), 4)] if pose_valid else None,
                    "velocity_map_xy": [round(float(tr.vel_xy[0]), 3), round(float(tr.vel_xy[1]), 3)] if pose_valid else None,
                    "speed_mps": round(speed_mps, 3) if pose_valid else 0.0,
                    "dog_range_m": round(dist_m, 3),
                    "dog_bearing_deg": round(bearing_deg, 2),
                }
            )
        return results
