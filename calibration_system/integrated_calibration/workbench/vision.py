"""Offline solve and fixed-transform validation using the existing OpenCV modules."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

import cv2
import numpy as np

from calibration_system.integrated_calibration.camera.intrinsic_calibration import PATTERN, object_grid
from calibration_system.integrated_calibration.camera.chessboard import find_chessboard
from calibration_system.integrated_calibration.camera.stereo_calibration import (
    load_intrinsics, paired_images, detect_pairs, check_capture_settings, transfer_reprojection_rms)
from .geometry import fit_ring, stereo_transform, relative, transform
from .names import check_visual_context
from .session import Session, CAMERAS, EDGES, ROOT, atomic_json, read_json, stamp, digest, source_fingerprints
from .dataset import locked, effective_files, dataset_revision, bind_result_dataset, result_dataset_current

MIN_INTRINSIC_VALIDATION_VIEWS = 4
MIN_STEREO_VALIDATION_PAIRS = 2


def output_folder(session, name):
    path = session.root / "runs" / name / stamp()
    path.parent.mkdir(parents=True, exist_ok=True)
    return path


def dataset_records(session, folder):
    return [session.record(path) for path in effective_files(session, folder)
            if path.suffix in (".png", ".json")]


def check_training_identity(session, camera, folder):
    reference = None
    for path in effective_files(session, folder):
        if path.suffix != ".png":
            continue
        metadata = read_json(path.with_suffix(".json"))
        check_visual_context(path,kind="intrinsics",device=camera,role=folder.name,camera=camera,metadata=metadata)
        if metadata.get("image_sha256") and metadata["image_sha256"] != digest(path):
            raise ValueError(f"原图内容已改变：{path.name}")
        image = cv2.imread(str(path))
        if image is None:
            raise ValueError(f"原图无法读取：{path.name}")
        if reference is None:
            reference = dict(camera_model="MV-CS023-10GC", camera_serial=CAMERAS[camera],
                image_width=image.shape[1], image_height=image.shape[0],
                camera_settings=metadata.get("settings"))
        check_capture_settings(metadata, reference, path)
        if [image.shape[1], image.shape[0]] != [reference["image_width"], reference["image_height"]]:
            raise ValueError("训练图像尺寸不一致")


@locked
def run_solver(session, operation, first, second=None):
    if operation == "intrinsic":
        output = output_folder(session, first)
        base = session.folder("intrinsics", first)
        check_training_identity(session, first, base)
        args = ["-m", "calibration_system.integrated_calibration.camera.intrinsic_calibration", "--images",
                str(base), "--output", str(output),
                "--square-mm", str(session.data["board"]["square_mm"]), "--fix-k3"]
    else:
        output = output_folder(session, f"{first}_{second}")
        base = session.folder("edges", f"{first}_{second}")
        args = ["-m", "calibration_system.integrated_calibration.camera.stereo_calibration", "--camera1-images",
                str(base / CAMERAS[first]), "--camera2-images", str(base / CAMERAS[second]),
                "--intrinsics1", str(session.intrinsic(first)), "--intrinsics2", str(session.intrinsic(second)),
                "--square-mm", str(session.data["board"]["square_mm"]), "--output", str(output)]
    inputs = dataset_records(session, base)
    pending_inputs = output.with_name(output.name + "_inputs.json")
    if output.exists() or pending_inputs.exists():
        raise FileExistsError(f"结果路径已存在：{output}")
    # Keep the input snapshot durable without pre-creating the solver's output
    # directory. Stereo deliberately refuses an existing directory.
    atomic_json(pending_inputs, dict(operation=operation, raw_files=inputs,
        software_files=source_fingerprints(), cameras={c: CAMERAS[c] for c in (first, second) if c}))
    try:
        subprocess.run([sys.executable, *args], cwd=ROOT, check=True)
    finally:
        output.mkdir(parents=True, exist_ok=True)
        pending_inputs.replace(output / "inputs.json")
    for record in inputs:
        session.resolve(record)
    if operation == "intrinsic":
        session.import_intrinsic(first, output / "intrinsics.json")
        bind_result_dataset(session, session.data["intrinsics"][first], "intrinsics", first)
    else:
        session.import_stereo(first, second, output / "extrinsics.json")
        bind_result_dataset(session, session.data["stereo"][f"{first}_{second}"]["result"], "edges", f"{first}_{second}")
    return str(output)


def summary(values):
    if not values:
        raise ValueError("没有可验证的有效数据")
    return dict(mean_rms_px=float(np.mean(values)), max_rms_px=float(max(values)), count=len(values))


@locked
def validate_intrinsic(session, camera):
    data, k, d = load_intrinsics(session.intrinsic(camera))
    grid = object_grid(session.data["board"]["square_mm"])
    records = []
    folder = session.folder("intrinsics", camera, "validation")
    for path in effective_files(session, folder):
        if path.suffix != ".png":
            continue
        metadata = read_json(path.with_suffix(".json"))
        check_visual_context(path,kind="intrinsics",device=camera,role="validation",camera=camera,metadata=metadata)
        check_capture_settings(metadata, data, path)
        image = cv2.imread(str(path))
        if image is None or [image.shape[1], image.shape[0]] != [data["image_width"], data["image_height"]]:
            raise ValueError("验证图像尺寸不符或文件损坏")
        found, corners = find_chessboard(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY))
        if not found:
            raise ValueError(f"验证图像未检出完整棋盘：{path.name}")
        ok, rv, tv = cv2.solvePnP(grid, corners, k, d)
        if not ok:
            raise ValueError("验证PnP失败")
        predicted = cv2.projectPoints(grid, rv, tv, k, d)[0]
        records.append(dict(image=path.name, rms_px=float(np.sqrt(np.mean(np.sum((predicted - corners) ** 2, axis=2))))))
    result = dict(kind="intrinsic_validation", camera=camera, records=records,
                  raw_files=dataset_records(session, folder),
                  validation_revision=dataset_revision(session,"intrinsics",camera,"validation"),
                  inputs={camera: session.data["intrinsics"][camera]}, **summary([r["rms_px"] for r in records]))
    result["accepted"] = result["count"] >= MIN_INTRINSIC_VALIDATION_VIEWS and result["mean_rms_px"] <= .5
    return save_report(session, result)


@locked
def validate_stereo(session, first, second, override=None):
    key = f"{first}_{second}"
    entry = session.data["stereo"][key]
    for c in (first, second):
        if entry["intrinsics"][c] != session.data["intrinsics"][c]:
            raise ValueError("双目内参版本已变化")
    a, k1, d1 = load_intrinsics(session.intrinsic(first))
    b, k2, d2 = load_intrinsics(session.intrinsic(second))
    folder = session.folder("edges", key, "validation")
    images1, images2 = paired_images(folder / CAMERAS[first], a), paired_images(folder / CAMERAS[second], b)
    records, skipped = detect_pairs(images1, images2, (a["image_width"], a["image_height"]),
                                    (b["image_width"], b["image_height"]))
    t = stereo_transform(read_json(session.resolve(entry["result"]))) if override is None else transform(override)
    grid = object_grid(session.data["board"]["square_mm"])
    errors = []
    for record in records:
        corners1, corners2 = record["camera1"][2], record["camera2"][2]
        error_px = transfer_reprojection_rms(grid, corners1, corners2, k1, d1, k2, d2,
                                           t[:3, :3], t[:3, 3:4] * 1000)
        errors.append(dict(pair_id=record["pair_id"], rms_px=error_px))
    result = dict(kind="graph_validation" if override is not None else "stereo_validation", edge=key,
                  records=errors, skipped=skipped, inputs=entry, raw_files=dataset_records(session, folder),
                  validation_revision=dataset_revision(session,"edges",key,"validation"),
                  **summary([r["rms_px"] for r in errors]))
    result["accepted"] = result["count"] >= MIN_STEREO_VALIDATION_PAIRS and not skipped and result["mean_rms_px"] <= 1.
    return save_report(session, result)


def save_report(session, result):
    path = session.root / "reports" / f"{result['kind']}_{stamp()}.json"
    atomic_json(path, result)
    session.data["reports"].append(session.record(path))
    session.save()
    return result


def current_report(session, kind, name, inputs):
    for ref in reversed(session.data["reports"]):
        data = read_json(session.resolve(ref))
        if data.get("kind") == kind and data.get("camera", data.get("edge")) == name and data["inputs"] == inputs:
            folder = session.folder("intrinsics" if kind == "intrinsic_validation" else "edges", name, "validation")
            if data.get("raw_files") != dataset_records(session, folder):
                raise ValueError(f"{name} 留出数据发生变化，请重新验证")
            kind = "intrinsics" if kind == "intrinsic_validation" else "edges"
            if data.get("validation_revision", 0) != dataset_revision(session, kind, name, "validation"):
                raise ValueError(f"{name} 留出数据发生变化，请重新验证")
            return data
    raise ValueError(f"{name} 缺少当前版本的独立验证")


@locked
def solve_graph(session):
    results = session.current_stereo(allow_missing=True)
    result = fit_ring(results)
    path = session.root / "results" / "visual" / stamp() / "visual.json"
    atomic_json(path, result)
    session.data["visual"] = dict(result=session.record(path), stereo=session.data["stereo"].copy(),
                                  intrinsics=session.data["intrinsics"].copy(), frozen=False,
                                  topology=result["topology"], measured_edges=result["measured_edges"],
                                  missing_edges=result["missing_edges"], independent_cycles=result["independent_cycles"])
    session.save()
    return result


def visual_result(session, require_frozen=True):
    entry = session.data.get("visual")
    if not entry or (require_frozen and not entry["frozen"]):
        raise ValueError("视觉网络尚未冻结：请到“视觉标定”依次点击“检查并拟合视觉环”和“验收并冻结视觉结果”；九条实测边连通十台相机时可按无独立闭环模式继续")
    if entry["stereo"] != session.data["stereo"] or entry["intrinsics"] != session.data["intrinsics"]:
        raise ValueError("视觉网络的输入版本已经变化")
    for camera, record in session.data["intrinsics"].items():
        if not result_dataset_current(session, record):
            raise ValueError(f"{camera} 训练数据集已变化，请重新求解并验证")
    for edge, record in session.data["stereo"].items():
        if not result_dataset_current(session, record["result"]):
            raise ValueError(f"{edge} 训练数据集已变化，请重新求解并验证")
    return read_json(session.resolve(entry["result"]))


@locked
def freeze_graph(session):
    result = visual_result(session, False)
    measured = session.current_stereo(allow_missing=True)
    keys = [f"{a}_{b}" for a, b in EDGES]
    if set(result.get("measured_edges", keys)) != set(measured):
        raise ValueError("视觉网络实测连接与当前会话不一致，请重新检查并拟合")
    tree = result.get("topology") == "tree"
    if tree:
        if len(measured) != len(CAMERAS) - 1 or set(result["poses"]) != set(CAMERAS) or result["raw_closure"] is not None:
            raise ValueError("无闭环模式必须由九条实测边连通十台相机")
    elif result["raw_closure"]["rotation_deg"] > .5 or result["raw_closure"]["translation_mm"] > 50:
        raise ValueError("原始视觉闭环超过初始门槛0.5度/50 mm，请检查单边")
    for camera in CAMERAS:
        report = current_report(session, "intrinsic_validation", camera, {camera: session.data["intrinsics"][camera]})
        if not report["accepted"]:
            raise ValueError(f"{camera} 内参留出验证未通过")
    for first, second in EDGES:
        if f"{first}_{second}" not in measured:
            continue
        report = validate_stereo(session, first, second, relative(result["poses"], second, first))
        if not report["accepted"]:
            raise ValueError(f"{first}_{second} 图拟合后的独立验证未通过")
    session.data["visual"]["frozen"] = True
    session.data["visual"]["frozen_at"] = stamp()
    session.data["visual"]["validation_scope"] = (
        "measured_tree_holdouts_without_independent_closure" if tree else "measured_ring_closure_and_holdouts")
    session.save()
    return dict(status="视觉网络已冻结；九边模式，独立闭环未验证" if tree else "视觉网络已冻结",
                topology=result.get("topology", "ring"), missing_edges=result.get("missing_edges", []),
                raw_closure=result["raw_closure"])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("operation", choices=["intrinsic", "stereo", "validate_intrinsic", "validate_stereo", "graph", "freeze", "prepare"])
    parser.add_argument("--session", required=True)
    parser.add_argument("--first", default="cam1", choices=list(CAMERAS))
    parser.add_argument("--second", default="cam2", choices=list(CAMERAS))
    args = parser.parse_args()
    session = Session(args.session)
    if args.operation in ("intrinsic", "stereo"):
        result = run_solver(session, args.operation, args.first, args.second)
    elif args.operation == "validate_intrinsic":
        result = validate_intrinsic(session, args.first)
    elif args.operation == "validate_stereo":
        result = validate_stereo(session, args.first, args.second)
    elif args.operation == "prepare":
        # Keep a current frozen network intact. Otherwise construct then check it.
        try:
            visual_result(session, False)
        except ValueError:
            solve_graph(session)
        result = freeze_graph(session)
    else:
        result = solve_graph(session) if args.operation == "graph" else freeze_graph(session)
    print(json.dumps(result, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    try:
        main()
    except subprocess.CalledProcessError as exc:
        print(f"求解任务未通过（退出码 {exc.returncode}），请查看上方检查信息及本次结果目录；原始数据已保留。",
              file=sys.stderr, flush=True)
        sys.exit(exc.returncode)
