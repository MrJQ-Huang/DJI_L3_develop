"""Metre-based transforms, ring fitting and independent mechanical comparisons."""
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .session import CAMERAS, EDGES


def transform(value):
    value = np.asarray(value, dtype=float)
    if value.shape != (4, 4) or not np.isfinite(value).all():
        raise ValueError("外参必须是有限4×4矩阵")
    if not np.allclose(value[3], [0, 0, 0, 1], atol=1e-8):
        raise ValueError("外参齐次末行无效")
    r = value[:3, :3]
    if not np.allclose(r.T @ r, np.eye(3), atol=5e-4) or not np.isclose(np.linalg.det(r), 1, atol=5e-4):
        raise ValueError("旋转矩阵不正交")
    return value


def stereo_transform(data):
    value = np.eye(4)
    value[:3, :3] = data["R_camera1_to_camera2"]
    value[:3, 3] = np.asarray(data["T_camera1_to_camera2_mm"]) / 1000
    return transform(value)


def error(value):
    value = transform(value)
    return dict(rotation_deg=float(Rotation.from_matrix(value[:3, :3]).magnitude() * 180 / np.pi),
                translation_mm=float(np.linalg.norm(value[:3, 3]) * 1000))


def from_vector(vector):
    result = np.eye(4)
    result[:3, :3] = Rotation.from_rotvec(vector[:3]).as_matrix()
    result[:3, 3] = vector[3:]
    return result


def fit_ring(results, *, translation_scale_m=.02, rotation_scale_deg=.2):
    if translation_scale_m <= 0 or rotation_scale_deg <= 0:
        raise ValueError("拟合尺度须为正数")
    expected = [f"{a}_{b}" for a, b in EDGES]
    if set(results) - set(expected):
        raise ValueError("视觉网络含未知连接")
    if len(results) < len(CAMERAS) - 1:
        raise ValueError("视觉网络未连通：至少需要九条有效实测边连接十台相机")
    edges = {key: stereo_transform(value) for key, value in results.items()}
    measured = [key for key in expected if key in edges]
    missing = [key for key in expected if key not in edges]
    network = dict(topology="tree" if missing else "ring", measured_edges=measured,
                   missing_edges=missing, independent_cycles=0 if missing else 1)
    if missing:
        # A tree provides all ten poses, but supplies no independent closure
        # observation. Never add the composed missing edge to the measurements.
        links = {camera: [] for camera in CAMERAS}
        for key, value in edges.items():
            first, second = key.split("_")
            links[first].append((second, value))
            links[second].append((first, np.linalg.inv(value)))
        raw = {"cam1": np.eye(4)}
        pending = ["cam1"]
        for first in pending:
            for second, value in links[first]:
                if second not in raw:
                    raw[second] = raw[first] @ np.linalg.inv(value)
                    pending.append(second)
        if set(raw) != set(CAMERAS):
            raise ValueError("视觉网络未覆盖全部十台相机")
        poses = {name: raw[name].tolist() for name in CAMERAS}
        return dict(root="cam1", convention="p_target = T_target_source @ p_source", unit="m",
                    method="measured_tree_composition", **network, raw_closure=None,
                    qa_status="待验收；缺少独立闭环验证", poses=poses, raw_poses=poses,
                    limitations=["九条实测边连通十台相机；缺失连接仅可推算，不作为独立闭环观测。"],
                    adjustments={key: error(np.linalg.inv(value) @ np.linalg.inv(raw[b]) @ raw[a])
                                 for key, value in edges.items() for a, b in [key.split("_")]})
    raw = {"cam1": np.eye(4)}
    closure = np.eye(4)
    for first, second in EDGES:
        measured = edges[f"{first}_{second}"]
        closure = measured @ closure
        if second != "cam1":
            raw[second] = raw[first] @ np.linalg.inv(measured)
    names = list(CAMERAS)[1:]
    initial = np.concatenate([np.r_[Rotation.from_matrix(raw[n][:3, :3]).as_rotvec(), raw[n][:3, 3]]
                              for n in names])
    def unpack(vector):
        return {"cam1": np.eye(4), **{n: from_vector(v) for n, v in zip(names, vector.reshape(-1, 6))}}
    def residual(vector):
        poses = unpack(vector)
        values = []
        for first, second in EDGES:
            delta = np.linalg.inv(edges[f"{first}_{second}"]) @ np.linalg.inv(poses[second]) @ poses[first]
            values.extend(Rotation.from_matrix(delta[:3, :3]).as_rotvec() / np.deg2rad(rotation_scale_deg))
            values.extend(delta[:3, 3] / translation_scale_m)
        return np.asarray(values)
    fit = least_squares(residual, initial, loss="soft_l1", max_nfev=300)
    if not fit.success:
        raise ValueError("视觉图拟合未收敛")
    poses = unpack(fit.x)
    adjustments = {f"{a}_{b}": error(np.linalg.inv(edges[f"{a}_{b}"]) @ np.linalg.inv(poses[b]) @ poses[a])
                   for a, b in EDGES}
    return dict(root="cam1", convention="p_target = T_target_source @ p_source", unit="m",
                method="robust_ring_fit", **network, raw_closure=error(closure), adjustments=adjustments,
                translation_scale_m=translation_scale_m, rotation_scale_deg=rotation_scale_deg,
                cost=float(fit.cost), qa_status="待验收",
                poses={name: p.tolist() for name, p in poses.items()},
                raw_poses={name: p.tolist() for name, p in raw.items()})


def relative(poses, target, source):
    return np.linalg.inv(transform(poses[target])) @ transform(poses[source])


def mechanical_comparison(poses, target, source, *, distance_mm=None, rpy_deg=None,
                          target_mount=None, source_mount=None):
    value = relative(poses, target, source)
    if target_mount is not None and source_mount is not None:
        value = np.linalg.inv(transform(target_mount)) @ value @ transform(source_mount)
    elif target_mount is not None or source_mount is not None:
        raise ValueError("两端机械基准变换必须同时提供")
    result = dict(target=target, source=source, translation_mm=(value[:3, 3] * 1000).tolist(),
                  distance_mm=float(np.linalg.norm(value[:3, 3]) * 1000),
                  rpy_xyz_deg=Rotation.from_matrix(value[:3, :3]).as_euler("xyz", degrees=True).tolist(),
                  reference="机械基准" if target_mount is not None else "传感器原点；安装基准仅粗比较")
    if distance_mm is not None:
        if not np.isfinite(distance_mm) or distance_mm < 0:
            raise ValueError("人工距离必须为有限非负数")
        result["distance_difference_mm"] = result["distance_mm"] - distance_mm
    if rpy_deg is not None:
        measured = Rotation.from_euler("xyz", rpy_deg, degrees=True)
        result["rotation_difference_deg"] = float((measured.inv() * Rotation.from_matrix(value[:3, :3])).magnitude() * 180 / np.pi)
    return result
