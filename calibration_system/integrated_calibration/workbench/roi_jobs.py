"""Automatic board ROI proposals; confirmation never solves an extrinsic."""
from itertools import islice
from pathlib import Path
import shutil

import numpy as np

from calibration_system.integrated_calibration.lidar.board_detection import board_candidates
from ..paths import RESOURCE_ROOT
from .session import ROOT, atomic_json, read_json, stamp, digest
from .laser_registry import locked_operation


def verify_scene_manifest(scene, *, verify_raw=False):
    """One scene only. Display checks stat; workers additionally verify raw SHA256."""
    scene = Path(scene).resolve()
    manifest = read_json(scene / "raw_files.sha256.json")
    if not isinstance(manifest, dict):
        raise ValueError("原始数据清单无效")
    stats = {}
    for name, expected in manifest.items():
        path = (scene / name).resolve()
        if not path.is_relative_to(scene) or not path.is_file():
            raise ValueError(f"原始数据缺失或路径无效：{name}")
        info = path.stat()
        stats[name] = [info.st_size, info.st_mtime_ns]
        if verify_raw and digest(path) != expected:
            raise ValueError(f"原始数据哈希不符：{name}")
    return manifest, stats


def inputs(session, camera, model, scene, *, verify_raw=False):
    from .lidar_jobs import validate_scene_source
    scene = Path(scene).resolve()
    validate_scene_source(session, camera, model, scene)
    # Always verify the current small intrinsic JSON; no image or DB payload
    # is read for a scene-list refresh.
    session.intrinsic(camera)
    manifest, stats = verify_scene_manifest(scene, verify_raw=verify_raw)
    if "image.png" not in manifest:
        raise ValueError("原始清单缺少相机图像SHA256")
    return dict(source=session.record(scene / "source.json"),
                raw_manifest=session.record(scene / "raw_files.sha256.json"),
                image=dict(path=str((scene / "image.png").relative_to(session.root)), sha256=manifest["image.png"]),
                intrinsic=session.data["intrinsics"][camera], board=session.data["board"],
                raw_stats=stats, detector_sha256=digest(RESOURCE_ROOT / "lidar/board_detection.py"))


def matching_inputs(approved, current, *, confirmed=False):
    """Legacy graph metadata can be dropped only after all local bindings match."""
    approved, current = approved.copy(), current.copy()
    required = {"source", "raw_manifest", "image", "intrinsic", "board", "detector_sha256"}
    if not required.issubset(approved) or not required.issubset(current):
        return False
    # These records bind unchanged source bytes (including its historical visual
    # snapshot), raw manifest, image SHA, current intrinsic and physical board.
    # validate_scene_source separately proves current profile and camera identity.
    if any(approved[key] != current[key] for key in required - {"detector_sha256"}):
        return False
    approved.pop("visual", None)
    if "raw_stats" not in approved:
        # Original reports did not record stat metadata. The full raw SHA check
        # remains mandatory in the worker before extraction/confirmation/solving.
        current.pop("raw_stats", None)
    if confirmed:
        approved.pop("detector_sha256", None)
        current.pop("detector_sha256", None)
    return approved == current


def _cloud_reference(session, record, *, verify_raw):
    if verify_raw:
        return session.resolve(record)
    path = (session.root / record["path"]).resolve()
    if not path.is_relative_to(session.root.resolve()) or not path.is_file():
        raise ValueError("候选点云文件缺失或越出会话")
    path.stat()
    return path


def load_proposals(session, camera, model, scene, *, verify_raw=False):
    index = read_json(Path(scene) / "board_detection.json")
    report = read_json(session.resolve(index["result"]))
    if not matching_inputs(report["inputs"], inputs(session, camera, model, scene, verify_raw=verify_raw)):
        raise ValueError("板面提取输入已变化，请重新提取")
    if report.get("cloud") != index["cloud"]:
        raise ValueError("候选点云引用与提取报告不一致")
    return report, _cloud_reference(session, index["cloud"], verify_raw=verify_raw), index["result"]


@locked_operation
def generate(session, camera, model, scene):
    from calibration_system.integrated_calibration.tools.cam1_at128p.fast_calib_runner import bag_messages, point_dtype
    scene = Path(scene)
    provenance = inputs(session, camera, model, scene, verify_raw=True)
    profile = session.data["lidar"][model]
    chunks = []
    bag = next((scene / "pointcloud").glob("*.db3"))
    for message in islice(bag_messages(bag, profile["topic"], strict_topic=True), 0, 6, 2):
        if message.header.frame_id != profile["frame"] or message.height != 1 or message.is_bigendian:
            raise ValueError("提取板面时点云坐标系或布局不符")
        values = np.frombuffer(message.data, dtype=point_dtype(message), count=message.width)
        xyz = np.column_stack([values[n] for n in "xyz"])
        chunks.append(xyz[np.isfinite(xyz).all(axis=1) & (np.linalg.norm(xyz, axis=1) > .3)])
    if not chunks:
        raise ValueError("场景没有有效点云")
    xyz = np.concatenate(chunks)
    board = session.data["board"]
    strategy = "original_full_cloud_search"
    raster_cell = .02
    candidates = board_candidates(xyz, board_size=board.get("size_m", [1.4, 1.]),
        hole_spacing=board["hole_center_m"], radius=board["hole_diameter_m"] / 2)
    if not candidates and model == "QT128":
        strategy = "qt_spatial_sample_horizontal_clutter_rejection"
        candidates = board_candidates(xyz, board_size=board.get("size_m", [1.4, 1.]),
            hole_spacing=board["hole_center_m"], radius=board["hole_diameter_m"] / 2, spatial_search=True)
        if not candidates:
            # Wider angular gaps can leave the 20 mm occupancy raster open.
            # Retry only the proposal raster; original XYZ and final FAST
            # extraction/acceptance tolerances are unchanged.
            raster_cell = .025
            strategy = "qt_spatial_sample_25mm_raster"
            candidates = board_candidates(xyz, board_size=board.get("size_m", [1.4, 1.]),
                hole_spacing=board["hole_center_m"], radius=board["hole_diameter_m"] / 2,
                spatial_search=True, raster_cell=raster_cell)
    folder = scene / "board_detection" / stamp()
    folder.mkdir(parents=True)
    cloud = folder / "cloud.npz"
    np.savez_compressed(cloud, xyz=xyz)
    result = dict(status="REVIEW_REQUIRED" if candidates else "NO_BOARD", camera=camera,
        model=model, inputs=provenance, candidates=candidates, cloud=session.record(cloud),
        method="sampled_plane_search_local_refinement_full_density_four_holes",
        search_strategy=strategy, raster_cell_m=raster_cell,
        limits=["ROI proposals only; final hole extraction and extrinsics still use FAST-Calib.",
                "No prior extrinsic, front-facing crop or fixed plane index is used."])
    path = folder / "proposals.json"
    atomic_json(path, result)
    atomic_json(scene / "board_detection.json", dict(result=session.record(path), cloud=session.record(cloud)))
    return dict(scene=scene.name, status=result["status"], candidates=len(candidates))


def save_roi(scene, roi, *, session=None):
    """Also protect the advanced/manual ROI writer, which has no session argument."""
    from .session import Session
    from .dataset import operation_lock, touch_dataset
    scene = Path(scene).resolve()
    session = session or Session(scene.parents[3])
    if scene.parent.parent.parent != session.root / "laser":
        raise ValueError("板面场景不属于当前会话")
    camera, model = scene.parent.parent.name.split("_", 1)
    from .laser_registry import pair_key
    pair_key(camera, model)
    with operation_lock(session):
        path = scene / "fast_calib_roi.json"
        if path.exists():
            history = path.parent / "roi_history" / (stamp() + ".json")
            history.parent.mkdir(exist_ok=True)
            shutil.copy2(path, history)
        atomic_json(path, roi)
        touch_dataset(session, "laser", f"{camera}_{model}", scene.parent.name)
    return roi


@locked_operation
def confirm(session, camera, model, scene, index, *, expected_proposal=None):
    report, _, record = load_proposals(session, camera, model, scene, verify_raw=True)
    if expected_proposal is not None and expected_proposal != record:
        raise ValueError("候选板面已更新，请重新打开确认窗口")
    if not 0 <= index < len(report["candidates"]):
        raise ValueError("没有可确认的板面候选")
    return save_roi(scene, dict(report["candidates"][index]["roi"], reviewed=True,
        method="automatic_board_proposal", proposal=record, candidate_index=index), session=session)


def validate_confirmed(session, camera, model, scene, roi, *, verify_raw=False):
    current = inputs(session, camera, model, scene, verify_raw=verify_raw)
    if roi.get("method") != "automatic_board_proposal":
        return
    report = read_json(session.resolve(roi["proposal"]))
    if not matching_inputs(report["inputs"], current, confirmed=True):
        raise ValueError("已确认板面的输入发生变化，请重新提取并确认")
    index = roi["candidate_index"]
    if not isinstance(index, int) or not 0 <= index < len(report["candidates"]):
        raise ValueError("已确认板面候选无效，请重新确认")
    selected = report["candidates"][index]["roi"]
    if any(roi.get(key) != value for key, value in selected.items()):
        raise ValueError("自动板面范围被修改，请重新确认")
