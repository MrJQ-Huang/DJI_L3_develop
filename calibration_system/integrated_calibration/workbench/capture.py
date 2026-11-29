"""Transactional full-resolution camera capture, independent of the main GUI."""
import time
import uuid
import shutil

import cv2

from calibration_system.integrated_calibration.camera.chessboard import PATTERN, find_chessboard
from .session import CAMERAS, atomic_json, digest, read_json
from .dataset import locked, next_group_index, touch_dataset
from .names import visual_filename, group_id, display_name


def save_failed_board(session, cameras, snapshots, role, pair, failed):
    kind, device = ("edges" if pair else "intrinsics"), "_".join(cameras)
    reserved = {read_json(path).get("group", {}).get("id")
                for path in (session.root / ".recycle").glob("*/manifest.json")}
    index = 1
    while True:
        name = "rejected_" + group_id(visual_filename(kind,device,role,index,cameras[0]))
        folder = session.root / "diagnostics" / "chessboard" / name
        if not folder.exists() and name not in reserved:break
        index += 1
    folder.mkdir(parents=True)
    for camera in cameras:
        shot = snapshots[camera]
        image = folder / visual_filename(kind,device,role,index,camera)
        if not cv2.imwrite(str(image), shot.image):
            raise ValueError("失败原图写入失败")
        atomic_json(image.with_suffix(".json"), dict(status="REJECTED_NOT_CALIBRATION_DATA",
            camera_position=camera, camera_serial=shot.serial, frame=shot.info,
            settings=shot.settings, frame_host_unix_ns=shot.host_unix_ns,
            connection_generation=shot.generation, role=role, pair=pair,
            board_inner_corners=list(PATTERN), board_squares=[10, 7],
            square_mm=session.data["board"]["square_mm"], detected=camera not in failed,
            image_sha256=digest(image)))
    return folder


@locked
def save_snapshots(session, cameras, snapshots, role="train", pair=False):
    if set(cameras) != set(snapshots) or len(cameras) != (2 if pair else 1):
        raise ValueError("采集相机数量不符")
    now = time.time_ns()
    for camera in cameras:
        shot = snapshots[camera]
        if shot is None or shot.serial != CAMERAS[camera] or now - shot.host_unix_ns > 1_000_000_000:
            raise ValueError("缺少当前设备的新鲜完整帧")
        if shot.info.get("lost_packets"):
            raise ValueError("帧丢包，未保存")
    if pair and abs(snapshots[cameras[0]].host_unix_ns - snapshots[cameras[1]].host_unix_ns) > 300_000_000:
        raise ValueError("两帧主机接收时间差超过300 ms")
    failed = [c for c in cameras if not find_chessboard(cv2.cvtColor(snapshots[c].image, cv2.COLOR_BGR2GRAY))[0]]
    if failed:
        folder = save_failed_board(session, cameras, snapshots, role, pair, failed)
        raise ValueError(f"{'、'.join(failed)} 未检出完整9×6内角点（对应10×7方格）。"
                         f"请靠近棋盘、保留完整白边并避开反光；失败原图单独保存在 {folder}，不计入标定集。")
    folder = session.folder("edges" if pair else "intrinsics", "_".join(cameras), role)
    kind, device = ("edges" if pair else "intrinsics"), "_".join(cameras)
    index = next_group_index(session, kind, device, role)
    temporary = folder / (".pending_" + uuid.uuid4().hex)
    temporary.mkdir()
    created = []
    try:
        for camera in cameras:
            shot = snapshots[camera]
            dest = temporary / CAMERAS[camera] if pair else temporary
            dest.mkdir(exist_ok=True)
            image = dest / visual_filename(kind,device,role,index,camera)
            if not cv2.imwrite(str(image), shot.image):
                raise ValueError("图像写入失败")
            data = dict(capture_app="integrated_calibration", camera_model="MV-CS023-10GC",
                        camera_serial=shot.serial, camera_position=camera, settings=shot.settings,
                        frame=shot.info, capture_unix_ns=now, frame_host_unix_ns=shot.host_unix_ns,
                        connection_generation=shot.generation, role=role, static_board_required=True,
                        board_inner_corners=list(PATTERN), square_mm=session.data["board"]["square_mm"],
                        image_sha256=digest(image))
            if pair:
                data["pair_id"] = index
                data["paired_camera_serial"] = CAMERAS[next(c for c in cameras if c != camera)]
            atomic_json(image.with_suffix(".json"), data)
        for source in temporary.rglob("*"):
            if not source.is_file():continue
            target = folder / source.relative_to(temporary)
            target.parent.mkdir(exist_ok=True)
            if target.exists():
                raise ValueError("组号已存在")
            source.rename(target)
            created.append(target)
        touch_dataset(session, kind, device, role)
    except Exception:
        for path in created:
            path.unlink(missing_ok=True)
        raise
    finally:
        shutil.rmtree(temporary)
    label = display_name(kind,device,role,index)
    return dict(group=index, id=group_id(created[0]), role=role, kind=kind, device=device,
                label=label, display_name=label, files=[str(p) for p in created])
