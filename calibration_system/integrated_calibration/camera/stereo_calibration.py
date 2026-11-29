#!/usr/bin/env python3
"""Estimate camera 1 -> camera 2 extrinsics from paired 9x6 chessboard images."""

import argparse
import json
from pathlib import Path
import sys

import cv2
import numpy as np

from .intrinsic_calibration import PATTERN, object_grid
from .chessboard import find_chessboard
from ..workbench.names import visual_files, selection_path, check_visual_context

MIN_STEREO_TRAINING_PAIRS = 6


def load_intrinsics(path):
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if data.get("board_inner_corners") != list(PATTERN) or data.get("D_order") != ["k1", "k2", "p1", "p2", "k3"]:
        raise RuntimeError(f"内参规格不支持：{path}")
    K = np.asarray(data["K"], dtype=np.float64)
    D = np.asarray(data["D"], dtype=np.float64).reshape(-1)
    if K.shape != (3, 3) or D.size != 5 or not np.isfinite(K).all() or not np.isfinite(D).all():
        raise RuntimeError(f"内参 K/D 无效：{path}")
    if not data.get("camera_serial") or not data.get("camera_model"):
        raise RuntimeError(f"内参缺少相机身份：{path}")
    return data, K, D


def check_capture_settings(metadata, intrinsics, path):
    if (metadata.get("camera_model"), metadata.get("camera_serial")) != (
            intrinsics["camera_model"], intrinsics["camera_serial"]):
        raise RuntimeError(f"{path.name} 与所选内参的相机身份不符")
    frame = metadata.get("frame", {})
    if frame.get("width") and frame.get("height"):
        size = (int(frame["width"]), int(frame["height"]))
        if size != (int(intrinsics["image_width"]), int(intrinsics["image_height"])):
            raise RuntimeError(f"{path.name} 与所选内参的分辨率不符")
    current = metadata.get("settings") or {}
    original = intrinsics.get("camera_settings") or {}
    for key in ("OffsetX", "OffsetY", "BinningHorizontal", "BinningVertical",
                "DecimationHorizontal", "DecimationVertical"):
        if key in current and key in original and int(current[key]) != int(original[key]):
            raise RuntimeError(f"{path.name} 的 {key} 与内参标定时不一致")


def paired_images(folder, intrinsics):
    folder = Path(folder).expanduser().resolve()
    if not folder.is_dir():
        raise RuntimeError(f"图片目录不存在：{folder}")
    pairs = {}
    for metadata_path in visual_files(folder,recursive=False,suffixes=(".json",)):
        selection = selection_path(folder,metadata_path,pair=True)
        if selection.exists() and json.loads(selection.read_text()).get("excluded"):
            continue
        metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
        pair_id = metadata.get("pair_id")
        if pair_id is None:
            continue
        if isinstance(pair_id, bool) or not isinstance(pair_id, int) or pair_id < 1:
            raise RuntimeError(f"{metadata_path.name} 的 pair_id 必须为正整数")
        check_visual_context(metadata_path,kind="edges",role=folder.parent.name if folder.parent.name in ("train","validation") else None,metadata=metadata)
        check_capture_settings(metadata, intrinsics, metadata_path)
        if pair_id in pairs:
            raise RuntimeError(f"{folder} 中外参组号 {pair_id} 重复")
        image_path = metadata_path.with_suffix(".png")
        if not image_path.is_file():
            raise RuntimeError(f"缺少与 {metadata_path.name} 同名的 PNG")
        pairs[pair_id] = image_path
    return pairs


def detect_pairs(images1, images2, size1, size2):
    records, skipped = [], []
    for pair_id in sorted(set(images1) | set(images2)):
        if pair_id not in images1 or pair_id not in images2:
            skipped.append({"pair_id": pair_id, "reason": "另一台相机缺少此组照片"})
            continue
        captures = []
        reason = None
        for image_path, size in ((images1[pair_id], size1), (images2[pair_id], size2)):
            image = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
            if image is None:
                reason = f"无法读取 {image_path.name}"
                break
            if (image.shape[1], image.shape[0]) != size:
                reason = f"{image_path.name} 分辨率与内参不一致"
                break
            gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            found, corners = find_chessboard(gray)
            if not found:
                reason = f"{image_path.name} 未检出完整 9×6 棋盘"
                break
            captures.append((image_path, image, corners.astype(np.float32)))
        if reason:
            skipped.append({"pair_id": pair_id, "reason": reason})
        else:
            records.append({"pair_id": pair_id, "camera1": captures[0], "camera2": captures[1]})
    return records, skipped


def reprojection_rms(grid, corners, rvec, tvec, K, D):
    projected, _ = cv2.projectPoints(grid, rvec, tvec, K, D)
    residual = projected.reshape(-1, 2) - corners.reshape(-1, 2)
    return float(np.sqrt(np.mean(np.sum(residual ** 2, axis=1))))


def orient_pair_corners(records, K1, D1, K2, D2, grid):
    """Resolve the 180-degree corner-order ambiguity of a plain chessboard."""
    candidates = []
    for record in records:
        ok1, rvec1, tvec1 = cv2.solvePnP(grid, record["camera1"][2], K1, D1)
        if not ok1:
            raise RuntimeError(f"外参组号 {record['pair_id']} 的相机 1 位姿计算失败")
        R1, _ = cv2.Rodrigues(rvec1)
        options = []
        for flip in (False, True):
            corners = record["camera2"][2][::-1].copy() if flip else record["camera2"][2]
            ok2, rvec2, tvec2 = cv2.solvePnP(grid, corners, K2, D2)
            if not ok2:
                raise RuntimeError(f"外参组号 {record['pair_id']} 的相机 2 位姿计算失败")
            R2, _ = cv2.Rodrigues(rvec2)
            R = R2 @ R1.T
            T = tvec2 - R @ tvec1
            options.append((R, T, flip))
        candidates.append(options)

    def distance(a, b):
        delta = a[0] @ b[0].T
        angle = np.degrees(np.arccos(np.clip((np.trace(delta) - 1) / 2, -1, 1)))
        translation = np.linalg.norm(a[1] - b[1])
        return float((angle / 3) ** 2 + (translation / 100) ** 2)

    seeds = [item for options in candidates for item in options]
    best = min(seeds, key=lambda seed: sum(min(min(distance(option, seed) for option in options), 100)
                                            for options in candidates))
    flipped = []
    for record, options in zip(records, candidates):
        chosen = min(options, key=lambda option: distance(option, best))
        if chosen[2]:
            path, image, corners = record["camera2"]
            record["camera2"] = (path, image, corners[::-1].copy())
            flipped.append(record["pair_id"])
    return flipped


def transfer_reprojection_rms(grid, source, target, K1, D1, K2, D2, rotation, translation):
    """Predict the other image with a fixed rig transform; translations are mm."""
    ok, rvec, tvec = cv2.solvePnP(grid, source, K1, D1)
    if not ok:
        raise RuntimeError("固定外参检查的棋盘位姿估计失败")
    moved_rotation = rotation @ cv2.Rodrigues(rvec)[0]
    moved_translation = rotation @ tvec + np.asarray(translation).reshape(3, 1)
    if np.any((grid @ moved_rotation.T + moved_translation.ravel())[:, 2] <= 0):
        raise RuntimeError("固定外参检查将棋盘投影至相机后方")
    predicted = cv2.projectPoints(grid, cv2.Rodrigues(moved_rotation)[0], moved_translation, K2, D2)[0]
    return min(float(np.sqrt(np.mean(np.sum((predicted - candidate) ** 2, axis=2))))
               for candidate in (target, target[::-1]))


def _fit_rig(records, grid, K1, D1, K2, D2, size):
    return cv2.stereoCalibrate(
        [grid.copy() for _ in records], [record["camera1"][2] for record in records],
        [record["camera2"][2] for record in records], K1.copy(), D1.copy(), K2.copy(), D2.copy(), size,
        flags=cv2.CALIB_FIX_INTRINSIC,
        criteria=(cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-9))


def fit_stereo(records, K1, D1, K2, D2, square_mm, size1, size2):
    grid = object_grid(square_mm)
    flipped = orient_pair_corners(records, K1, D1, K2, D2, grid)
    rms, _, _, _, _, R, T, E, F = _fit_rig(records, grid, K1, D1, K2, D2, size1)
    if not np.isfinite(R).all() or not np.isfinite(T).all():
        raise RuntimeError("外参求解得到了非有限数值")
    baseline = float(np.linalg.norm(T))
    if baseline < 1e-6:
        raise RuntimeError("相机基线接近零；检查是否误将同一相机照片配成两台相机")
    per_pair = []
    for index, record in enumerate(records):
        corners1, corners2 = record["camera1"][2], record["camera2"][2]
        ok1, rvec1, tvec1 = cv2.solvePnP(grid, corners1, K1, D1)
        ok2, rvec2, tvec2 = cv2.solvePnP(grid, corners2, K2, D2)
        if not ok1 or not ok2:
            raise RuntimeError(f"外参组号 {record['pair_id']} 的单相机位姿计算失败")
        rotation1, _ = cv2.Rodrigues(rvec1)
        rotation2, _ = cv2.Rodrigues(rvec2)
        pair_rotation = rotation2 @ rotation1.T
        pair_translation = tvec2 - pair_rotation @ tvec1
        delta_rotation = pair_rotation @ R.T
        angle = float(np.degrees(np.arccos(np.clip((np.trace(delta_rotation) - 1) / 2, -1, 1))))
        per_pair.append({
            "pair_id": record["pair_id"],
            "camera1_image": record["camera1"][0].name,
            "camera2_image": record["camera2"][0].name,
            "R_camera1_to_camera2": pair_rotation.tolist(),
            "T_camera1_to_camera2_mm": pair_translation.reshape(3).tolist(),
            "camera1_reprojection_rms_px": reprojection_rms(grid, corners1, rvec1, tvec1, K1, D1),
            "camera2_reprojection_rms_px": reprojection_rms(grid, corners2, rvec2, tvec2, K2, D2),
            "relative_rotation_difference_deg": angle,
            "relative_translation_difference_mm": float(np.linalg.norm(pair_translation - T)),
        })
        if len(records) >= MIN_STEREO_TRAINING_PAIRS:
            remaining = [other for j, other in enumerate(records) if j != index]
            _, _, _, _, _, held_R, held_T, _, _ = _fit_rig(remaining, grid, K1, D1, K2, D2, size1)
            if not np.isfinite(held_R).all() or not np.isfinite(held_T).all():
                raise RuntimeError("留一组检查得到非有限外参")
            delta = held_R @ R.T
            per_pair[-1]["leave_one_out"] = dict(
                fitted_pair_ids=[other["pair_id"] for other in remaining],
                R_camera1_to_camera2=held_R.tolist(), T_camera1_to_camera2_mm=held_T.ravel().tolist(),
                forward_rms_px=transfer_reprojection_rms(grid, corners1, corners2, K1, D1, K2, D2, held_R, held_T),
                reverse_rms_px=transfer_reprojection_rms(grid, corners2, corners1, K2, D2, K1, D1, held_R.T, -held_R.T @ held_T),
                rotation_change_deg=float(np.degrees(np.arccos(np.clip((np.trace(delta) - 1) / 2, -1, 1)))),
                translation_change_mm=float(np.linalg.norm(held_T - T)))
    yaw = float(np.degrees(np.arctan2(R[0, 2], R[2, 2])))
    rotation_angle = float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))
    return {
        "method": "OpenCV stereoCalibrate, CALIB_FIX_INTRINSIC, 9x6 chessboard",
        "camera1_image_size": list(size1), "camera2_image_size": list(size2), "square_mm": square_mm,
        "stereo_rms_px": float(rms), "used_pairs": len(records),
        "pair_ids": [record["pair_id"] for record in records],
        "camera2_corner_order_reversed_pairs": flipped,
        "R_camera1_to_camera2": R.tolist(),
        "T_camera1_to_camera2_mm": T.reshape(3).tolist(),
        "camera2_center_in_camera1_mm": (-R.T @ T).reshape(3).tolist(),
        "baseline_mm": baseline,
        "rotation_angle_deg": rotation_angle,
        "yaw_about_camera_y_deg": yaw,
        "E": E.tolist(), "F": F.tolist(), "per_pair": per_pair,
    }


def review_pair_consistency(result):
    """Flag implausible pairings; image geometry cannot prove a board stayed still."""
    rotation_limit_deg = 3.0
    translation_limit_mm = max(50.0, 0.1 * result["baseline_mm"])
    pairs = result["per_pair"]
    rotations = [np.asarray(pair["R_camera1_to_camera2"]) for pair in pairs]
    translations = [np.asarray(pair["T_camera1_to_camera2_mm"]) for pair in pairs]

    def distance(i, j):
        delta = rotations[i] @ rotations[j].T
        angle = float(np.degrees(np.arccos(np.clip((np.trace(delta) - 1) / 2, -1, 1))))
        shift = float(np.linalg.norm(translations[i] - translations[j]))
        return angle, shift

    # Use a pair medoid, rather than the global fit, so one bad group does not
    # make all the good groups look like outliers.
    medoid = min(range(len(pairs)), key=lambda i: sum(
        min((distance(i, j)[0] / rotation_limit_deg) ** 2 +
            (distance(i, j)[1] / translation_limit_mm) ** 2, 100)
        for j in range(len(pairs))))
    pose_warnings = []
    for index, pair in enumerate(pairs):
        angle, shift = distance(index, medoid)
        pair["consensus_rotation_difference_deg"] = angle
        pair["consensus_translation_difference_mm"] = shift
        reasons = []
        if angle > rotation_limit_deg:
            reasons.append(f"相对旋转偏差 {angle:.2f}°")
        if shift > translation_limit_mm:
            reasons.append(f"相对平移偏差 {shift:.1f} mm")
        if reasons:
            pose_warnings.append({"pair_id": pair["pair_id"], "reasons": reasons})
    leave_one_out = len(pairs) >= MIN_STEREO_TRAINING_PAIRS and all("leave_one_out" in pair for pair in pairs)
    suspect = []
    if leave_one_out:
        for pair in pairs:
            check = pair["leave_one_out"]
            reasons = []
            expected_ids = {other["pair_id"] for other in pairs if other["pair_id"] != pair["pair_id"]}
            if set(check["fitted_pair_ids"]) != expected_ids or len(check["fitted_pair_ids"]) != len(expected_ids):
                reasons.append("留一组输入不符")
            values = [check[key] for key in ("forward_rms_px", "reverse_rms_px", "rotation_change_deg", "translation_change_mm")]
            if not np.isfinite(values).all():
                reasons.append("留一组检查存在无效数值")
            if max(values[:2]) > 1.0:
                reasons.append(f"留一组预测 RMS {max(values[:2]):.3f} px 超过 1 px")
            if check["rotation_change_deg"] > rotation_limit_deg:
                reasons.append(f"移除该组后外参旋转变化 {check['rotation_change_deg']:.2f}°")
            if check["translation_change_mm"] > translation_limit_mm:
                reasons.append(f"移除该组后外参平移变化 {check['translation_change_mm']:.1f} mm")
            if reasons:
                suspect.append(dict(pair_id=pair["pair_id"], reasons=reasons))
    else:
        # Keep the previous rule for legacy result dictionaries without image checks.
        suspect = pose_warnings
    reasons = []
    if not np.isfinite(result["stereo_rms_px"]) or result["stereo_rms_px"] > 1.0:
        reasons.append(f"双目重投影 RMS {result['stereo_rms_px']:.3f} px 超过 1 px")
    if suspect:
        ids = ", ".join(str(item["pair_id"]) for item in suspect)
        reasons.append(f"配对组 {ids} 未通过留一组预测或外参稳定性检查" if leave_one_out else
                       f"配对组 {ids} 的相对位姿与整体结果不一致")
    return {
        "accepted": not reasons,
        "method": "leave_one_pair_out_prediction_and_rig_stability" if leave_one_out else "legacy_single_pair_pose",
        "reasons": reasons,
        "suspect_pairs": suspect,
        "single_pair_pose_warnings": pose_warnings,
        "consensus_reference_pair_id": pairs[medoid]["pair_id"],
        "rotation_limit_deg": rotation_limit_deg,
        "translation_limit_mm": translation_limit_mm,
        "stereo_rms_limit_px": 1.0,
        "leave_one_out_rms_limit_px": 1.0,
        "independent_validation_required": True,
        "note": "训练一致性通过仅允许登记候选外参，仍须独立留出与视觉环验证；单组PnP位姿波动作为诊断，不直接证明棋盘移动。",
    }


def save_annotated(records, output):
    annotations = output / "detected_corners"
    annotations.mkdir()
    for record in records:
        for camera_name in ("camera1", "camera2"):
            _, image, corners = record[camera_name]
            shown = image.copy()
            cv2.drawChessboardCorners(shown, PATTERN, corners, True)
            scale = min(1.0, 1200 / max(shown.shape[1], shown.shape[0]))
            if scale < 1:
                shown = cv2.resize(shown, None, fx=scale, fy=scale)
            cv2.imwrite(str(annotations / f"pair_{record['pair_id']:04d}_{camera_name}.jpg"), shown,
                        [cv2.IMWRITE_JPEG_QUALITY, 85])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera1-images", required=True, type=Path)
    parser.add_argument("--camera2-images", required=True, type=Path)
    parser.add_argument("--intrinsics1", required=True, type=Path)
    parser.add_argument("--intrinsics2", required=True, type=Path)
    parser.add_argument("--square-mm", required=True, type=float)
    parser.add_argument("--output", required=True, type=Path, help="new result directory")
    parser.add_argument("--expected-angle-deg", type=float, default=60.0)
    args = parser.parse_args()
    if args.square_mm <= 0:
        parser.error("--square-mm must be positive")
    folder1 = args.camera1_images.expanduser().resolve()
    folder2 = args.camera2_images.expanduser().resolve()
    if folder1 == folder2:
        raise RuntimeError("两台相机必须使用不同的图片文件夹")
    intrinsics1, K1, D1 = load_intrinsics(args.intrinsics1)
    intrinsics2, K2, D2 = load_intrinsics(args.intrinsics2)
    if intrinsics1["camera_serial"] == intrinsics2["camera_serial"]:
        raise RuntimeError("两份内参属于同一台相机")
    size1 = (int(intrinsics1["image_width"]), int(intrinsics1["image_height"]))
    size2 = (int(intrinsics2["image_width"]), int(intrinsics2["image_height"]))
    images1 = paired_images(folder1, intrinsics1)
    images2 = paired_images(folder2, intrinsics2)
    if not images1 or not images2:
        raise RuntimeError("两台相机的文件夹都需要通过上位机的外参配对模式保存照片")
    records, skipped = detect_pairs(images1, images2, size1, size2)
    print(f"找到 {len(set(images1) & set(images2))} 组配对照片；完整检出棋盘 {len(records)} 组", flush=True)
    if len(records) < MIN_STEREO_TRAINING_PAIRS:
        raise RuntimeError(f"只有 {len(records)} 组有效照片；至少需要 {MIN_STEREO_TRAINING_PAIRS} 组不同棋盘姿态")
    result = fit_stereo(records, K1, D1, K2, D2, args.square_mm, size1, size2)
    result["camera1"] = {"model": intrinsics1["camera_model"], "serial": intrinsics1["camera_serial"],
                         "images": str(folder1), "intrinsics": str(args.intrinsics1.expanduser().resolve())}
    result["camera2"] = {"model": intrinsics2["camera_model"], "serial": intrinsics2["camera_serial"],
                         "images": str(folder2), "intrinsics": str(args.intrinsics2.expanduser().resolve())}
    result["skipped_pairs"] = skipped
    result["expected_angle_deg"] = args.expected_angle_deg
    review = review_pair_consistency(result)
    result["pair_review"] = review
    warnings = []
    if review["accepted"] and review["single_pair_pose_warnings"]:
        ids = ", ".join(str(pair["pair_id"]) for pair in review["single_pair_pose_warnings"])
        warnings.append(f"组 {ids} 单组PnP位姿存在诊断偏差，留一组预测和多组拟合稳定性检查已通过；候选外参仍需独立验证")
    if abs(abs(result["yaw_about_camera_y_deg"]) - args.expected_angle_deg) > 5:
        warnings.append("估计的水平偏航角与预期夹角相差超过 5°；检查安装方向及拍摄配对")
    result["warnings"] = warnings
    output = args.output.expanduser().resolve()
    if output.exists():
        raise RuntimeError(f"结果目录已存在：{output}")
    output.mkdir(parents=True)
    save_annotated(records, output)
    if not review["accepted"]:
        (output / "pair_review.json").write_text(
            json.dumps({"pair_review": review, "stereo_rms_px": result["stereo_rms_px"],
                        "per_pair": result["per_pair"], "skipped_pairs": skipped},
                       indent=2, ensure_ascii=False), encoding="utf-8")
        print("外参未通过配对一致性检查，不生成 extrinsics.json。", flush=True)
        for reason in review["reasons"]:
            print(f"CHECK: {reason}", flush=True)
        print(f"请检查 {output / 'pair_review.json'} 和 detected_corners/，核对图像、板位及留一组预测误差后再决定补采。",
              flush=True)
        return 2
    (output / "extrinsics.json").write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"双目 RMS {result['stereo_rms_px']:.4f} px；基线 {result['baseline_mm']:.1f} mm；"
          f"偏航角 {result['yaw_about_camera_y_deg']:.2f}°", flush=True)
    for warning in warnings:
        print(f"WARNING: {warning}", flush=True)
    for rejected in skipped:
        print(f"跳过组 {rejected['pair_id']}: {rejected['reason']}", flush=True)
    print(f"已保存 {output / 'extrinsics.json'}", flush=True)
    print("训练一致性通过；请采集独立验证组并点击“留出验证”，再检查视觉闭环。", flush=True)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (RuntimeError, OSError, ValueError, KeyError, cv2.error) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        sys.exit(1)
