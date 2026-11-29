"""Load only artifacts registered in an explicitly selected integrated session.

Transforms use column vectors: p_target = T_target_source @ p_source.
An available transform is not an authorization to produce a measurement.
"""
from dataclasses import dataclass, field
import hashlib
import json
from pathlib import Path

import numpy as np

from .evidence import (dataset_fingerprint, lidar_holdout_valid, read_optional,
                       result_current, signature, verify_legacy_training,
                       verify_profile, visual_holdout_valid, watch)


class CalibrationError(ValueError):
    pass


def rigid(value):
    t = np.asarray(value, dtype=float)
    if (t.shape != (4, 4) or not np.isfinite(t).all()
            or not np.allclose(t[3], [0, 0, 0, 1], atol=1e-8)
            or not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=5e-4)
            or not np.isclose(np.linalg.det(t[:3, :3]), 1, atol=5e-4)):
        raise CalibrationError("invalid_rigid_transform")
    return t


def _verify_legacy_local(root, camera, lid, entry, result, validation, intrinsic,
                         board, read_ref, provenance):
    """Prove the original pair after verify_legacy_training has succeeded.

    Historical visual snapshots supply intrinsic fingerprints only. Their poses,
    stereo edges and frozen flags never participate in this local proof.
    Raw payloads retain the existing read-only presence/stat checks; immutable
    source, raw-manifest and board-approval JSON are digest verified.
    """
    historical = (entry.get("visual") or {}).get("intrinsics", {}).get(camera)
    inputs = validation.get("validation_inputs") or {}
    held_intrinsic = inputs.get("intrinsic") or (inputs.get("visual") or {}).get("intrinsics", {}).get(camera)
    for ref in (historical, held_intrinsic):
        if not isinstance(ref, dict) or ref.get("sha256") != intrinsic["sha256"]:
            raise CalibrationError("legacy_local_intrinsic_unproven")
        read_ref(ref)
    held_profile, profile = inputs.get("profile") or {}, entry["profile"]
    # Historic driver locations may have moved. The current entry/profile has
    # already been verified against the on-disk decoder bytes; a historic path
    # spelling is compatible only with the same nonempty content fingerprint.
    paths = {"correction", "firetimes"}
    profile_matches = ({k: v for k, v in held_profile.items() if k not in paths}
                       == {k: v for k, v in profile.items() if k not in paths})
    aliases = {}
    for key in paths:
        if held_profile.get(key) != profile.get(key):
            if not profile.get(key + "_sha256") or held_profile.get(key + "_sha256") != profile[key + "_sha256"]:
                profile_matches = False
            aliases[key] = dict(historical=held_profile.get(key), current=profile.get(key),
                                sha256=profile.get(key + "_sha256"))
    if (inputs.get("camera") != camera
            or inputs.get("primary", {}).get("sha256") != entry["result"]["sha256"]
            or not profile_matches
            or inputs.get("scope", "local") != "local" or inputs.get("composition_inputs")):
        raise CalibrationError("legacy_local_holdout_dependencies_unproven")
    if (any(validation.get(key) != result[key] for key in
            ("camera_serial", "target_frame", "source_frame", "lidar_id",
             "identity_verified", "translation_unit", "equation"))
            or not np.allclose(rigid(validation["T_camera_from_lidar"]),
                               rigid(result["T_camera_from_lidar"]), atol=1e-7, rtol=0)):
        raise CalibrationError("legacy_local_holdout_identity_or_transform_mismatch")
    used = result["actually_used_by_official_multi"]
    training = [item["scene"] for item in result["scenes"] if item["index"] in used]
    if (len(set(training)) != len(used) or set(used) & set(result.get("held_out", []))
            or result.get("training_records", used) != used):
        raise CalibrationError("legacy_local_training_selection_unproven")
    listed, held = validation.get("scenes", []), validation.get("held_out", [])
    names, indices = [item["scene"] for item in listed], [item["index"] for item in listed]
    if (len(held) < 2 or len(set(indices)) != len(indices) or set(indices) != set(held)
            or len(set(names)) != len(names) or set(names) & set(training)
            or validation.get("training_records") or validation.get("actually_used_by_official_multi")):
        raise CalibrationError("legacy_local_holdout_selection_unproven")
    pair_root = (root / "laser" / f"{camera}_{lid}").resolve(strict=True)
    role_roots = {role: (pair_root / role).resolve(strict=True) for role in ("train", "validation")}
    train_root, validation_root = role_roots["train"], role_roots["validation"]
    if (not pair_root.is_relative_to(root)
            or any(not p.is_relative_to(pair_root) or p == pair_root for p in role_roots.values())
            or train_root.is_relative_to(validation_root) or validation_root.is_relative_to(train_root)):
        raise CalibrationError("legacy_local_role_roots_invalid")
    # Compare physical payload identity, not content hashes: different captures
    # may legitimately have identical bytes. Metadata and registered decoder
    # files are shared inputs, not independent sensor observations.
    decoder_ids = set()
    for key in ("correction", "firetimes"):
        if not profile.get(key):
            continue
        path = Path(profile[key])
        if not path.is_file() and path.is_relative_to("/workspace"):
            path = Path(__file__).resolve().parents[3] / path.relative_to("/workspace")
        info = path.stat()
        decoder_ids.add((info.st_dev, info.st_ino))
    watch(pair_root, provenance)
    payloads = {}
    for role, scene_names in (("train", training), ("validation", names)):
        role_root = role_roots[role]
        watch(role_root, provenance)
        scenes, physical_payloads = set(), set()
        for name in scene_names:
            if not name or name in (".", "..") or "/" in name or "\\" in name:
                raise CalibrationError("legacy_scene_name_invalid")
            scene = (role_root / name).resolve(strict=True)
            if not scene.is_dir() or scene == role_root or not scene.is_relative_to(role_root):
                raise CalibrationError("legacy_local_scene_outside_role")
            if scene in scenes:
                raise CalibrationError("legacy_local_scene_alias")
            scenes.add(scene)
            watch(scene, provenance)
            raw = read_optional(scene / "raw_files.sha256.json", provenance)
            for relative in raw:
                path = (scene / relative).resolve()
                if not path.is_relative_to(scene) or not path.is_file():
                    raise CalibrationError("legacy_local_holdout_raw_missing" if role == "validation"
                                           else "legacy_training_raw_missing")
                info = path.stat()
                identity = (info.st_dev, info.st_ino)
                watch(path, provenance)
                if path.suffix.lower() not in (".json", ".yaml", ".yml") and identity not in decoder_ids:
                    physical_payloads.add(identity)
        payloads[role] = physical_payloads
    if payloads["train"] & payloads["validation"]:
        raise CalibrationError("legacy_local_raw_payload_reused")
    folder = root / "laser" / f"{camera}_{lid}" / "validation"
    watch(folder, provenance)
    selected = {p.name for p in folder.glob("scene_*") if p.is_dir()
                and not read_optional(p / "selection.json", provenance).get("excluded")}
    if selected != set(names):
        raise CalibrationError("legacy_local_holdout_dataset_stale")
    for item in listed:
        name = item["scene"]
        if not name or name in (".", "..") or "/" in name or "\\" in name:
            raise CalibrationError("legacy_scene_name_invalid")
        scene = folder / name
        roi = read_optional(scene / "fast_calib_roi.json", provenance)
        if (not roi.get("reviewed") or roi.get("method") != "automatic_board_proposal"
                or any(roi.get(k) != v for k, v in item.get("roi", {}).items())):
            raise CalibrationError("legacy_local_holdout_roi_changed")
        approved = read_ref(roi["proposal"])["inputs"]
        if (approved.get("board") != board
                or approved.get("intrinsic", {}).get("sha256") != intrinsic["sha256"]):
            raise CalibrationError("legacy_local_holdout_geometry_changed")
        if any((root / approved[key]["path"]).resolve() != (scene / name).resolve()
               for key, name in (("source", "source.json"), ("raw_manifest", "raw_files.sha256.json"))):
            raise CalibrationError("legacy_local_holdout_approval_scene_mismatch")
        source, raw = read_ref(approved["source"]), read_ref(approved["raw_manifest"])
        if (source.get("intrinsic", {}).get("sha256") != intrinsic["sha256"]
                or any(source.get("profile", {}).get(k) != entry["profile"].get(k) for k in
                       ("serial", "frame", "device_ip", "topic", "correction_sha256", "firetimes_sha256"))):
            raise CalibrationError("legacy_local_holdout_source_changed")
        if not {"source.json", "capture_result.json", "image.json"}.issubset(raw):
            raise CalibrationError("legacy_local_holdout_raw_unproven")
        for relative, expected in raw.items():
            path = (scene / relative).resolve()
            if not path.is_relative_to(scene.resolve()) or not path.is_file():
                raise CalibrationError("legacy_local_holdout_raw_missing")
            watch(path, provenance)
            if path.suffix == ".json":
                value = read_ref({"path": str(path.relative_to(root)), "sha256": expected})
                if ((path.name == "capture_result.json" and value.get("status") != "CAPTURE_OK_NOT_CALIBRATED")
                        or (path.name == "image.json" and value.get("camera_serial") != result["camera_serial"])):
                    raise CalibrationError("legacy_local_holdout_capture_or_camera_changed")
    return dict(camera=camera, intrinsic=intrinsic, training_scenes_verified=len(used),
                validation_scenes_verified=len(listed), raw_payload_rehashed=False,
                profile_path_aliases=aliases)


def _verify_visual(v, poses, edges):
    """Verify geometry, independently of the artifact's claimed method/QA.

    Mirror workbench.geometry.fit_ring without importing the workbench (which
    owns mutable sessions and device configuration). Replaying the small fit at
    load time also rejects forged poses with self-consistent residual summaries.
    """
    anchor = v["root"]
    links = {name: [] for name in poses}
    for key, t in edges.items():
        a, b = key.split("_")
        links[a].append((b, t))
        links[b].append((a, np.linalg.inv(t)))
    raw = {anchor: np.eye(4)}
    pending = [anchor]
    for a in pending:
        for b, t in links[a]:
            if b not in raw:
                raw[b] = rigid(raw[a] @ np.linalg.inv(t))
                pending.append(b)
    if set(raw) != set(poses):
        raise CalibrationError("visual_graph_disconnected")
    cycles = len(edges) - len(poses) + 1
    if (type(v.get("independent_cycles", 0)) is not int
            or v.get("independent_cycles", 0) != cycles):
        raise CalibrationError("visual_cycle_count_invalid")
    method = v.get("method")
    if method is None:
        # Legacy exact compositions remain strict; adding a method string alone
        # cannot authorize a departure from the measured transforms.
        for key, t in edges.items():
            a, b = key.split("_")
            if not np.allclose(np.linalg.inv(poses[b]) @ poses[a], t, atol=5e-4):
                raise CalibrationError("visual_direction_or_composition_mismatch:" + key)
        return dict(method="exact_composition", independent_cycles=cycles)

    names = [f"cam{i}" for i in range(1, 11)]
    ring = [f"{a}_{b}" for a, b in zip(names, names[1:] + names[:1])]
    missing = [key for key in ring if key not in edges]
    topology = "tree" if missing else "ring"
    if (set(poses) != set(names) or anchor != "cam1" or set(edges) - set(ring)
            or len(edges) not in (9, 10) or v.get("topology") != topology
            or v.get("missing_edges") != missing
            or method != ("measured_tree_composition" if missing else "robust_ring_fit")):
        raise CalibrationError("visual_method_or_topology_invalid")

    # Full-ring raw_poses are the forward chain, not an arbitrary spanning tree.
    # Tree mode uses the measured-edge BFS above, including reverse links.
    closure = np.eye(4)
    if not missing:
        raw = {anchor: np.eye(4)}
        for key in ring:
            a, b = key.split("_")
            closure = edges[key] @ closure
            if b != anchor:
                raw[b] = rigid(raw[a] @ np.linalg.inv(edges[key]))
    if not isinstance(v["raw_poses"], dict) or not isinstance(v["adjustments"], dict):
        raise CalibrationError("visual_raw_poses_or_adjustments_invalid")
    stored_raw = {name: rigid(t) for name, t in v["raw_poses"].items()}
    if set(stored_raw) != set(raw) or any(
            not np.allclose(stored_raw[n], raw[n], atol=1e-8, rtol=0) for n in raw):
        raise CalibrationError("visual_raw_tree_composition_mismatch")

    from scipy.spatial.transform import Rotation

    def metrics(t):
        t = rigid(t)
        return dict(rotation_deg=float(np.rad2deg(Rotation.from_matrix(t[:3, :3]).magnitude())),
                    translation_mm=float(np.linalg.norm(t[:3, 3]) * 1000))

    def check_metrics(stored, actual, reason):
        if not isinstance(stored, dict) or set(stored) != set(actual):
            raise CalibrationError(reason)
        for key, value in actual.items():
            x = stored[key]
            if (type(x) not in (int, float) or not np.isfinite(x) or x < 0
                    or not np.isclose(x, value, atol=1e-6, rtol=1e-6)):
                raise CalibrationError(reason)

    if set(v["adjustments"]) != set(edges):
        raise CalibrationError("visual_adjustments_invalid")
    for key, t in edges.items():
        a, b = key.split("_")
        check_metrics(v["adjustments"][key],
                      metrics(np.linalg.inv(t) @ np.linalg.inv(poses[b]) @ poses[a]),
                      "visual_adjustment_mismatch:" + key)
    if missing:
        if v["raw_closure"] is not None or any(
                not np.allclose(poses[n], raw[n], atol=1e-8, rtol=0) for n in raw):
            raise CalibrationError("visual_tree_composition_mismatch")
        return dict(method=method, independent_cycles=cycles)

    raw_closure = metrics(closure)
    check_metrics(v["raw_closure"], raw_closure, "visual_raw_closure_mismatch")
    scales = [v["rotation_scale_deg"], v["translation_scale_m"]]
    if any(type(x) not in (int, float) or not np.isfinite(x) or x <= 0 for x in scales):
        raise CalibrationError("visual_fit_scales_invalid")
    rotation_scale, translation_scale = np.deg2rad(scales[0]), scales[1]
    if not np.isfinite(rotation_scale) or rotation_scale <= 0:
        raise CalibrationError("visual_fit_scales_invalid")

    from scipy.optimize import least_squares

    def unpack(vector):
        result = {anchor: np.eye(4)}
        for name, value in zip(names[1:], vector.reshape(-1, 6)):
            t = np.eye(4)
            t[:3, :3] = Rotation.from_rotvec(value[:3]).as_matrix()
            t[:3, 3] = value[3:]
            result[name] = t
        return result

    def residual(vector):
        fitted = unpack(vector)
        values = []
        for key in ring:
            a, b = key.split("_")
            delta = np.linalg.inv(edges[key]) @ np.linalg.inv(fitted[b]) @ fitted[a]
            values.extend(Rotation.from_matrix(delta[:3, :3]).as_rotvec() / rotation_scale)
            values.extend(delta[:3, 3] / translation_scale)
        return np.asarray(values)

    initial = np.concatenate([np.r_[Rotation.from_matrix(raw[n][:3, :3]).as_rotvec(), raw[n][:3, 3]]
                              for n in names[1:]])
    fit = least_squares(residual, initial, loss="soft_l1", max_nfev=300)
    replay = unpack(fit.x)
    if not fit.success or any(not np.allclose(poses[n], replay[n], atol=1e-6, rtol=0) for n in names):
        raise CalibrationError("visual_optimized_pose_replay_mismatch")
    check_metrics({"cost": v["cost"]}, {"cost": float(fit.cost)}, "visual_fit_cost_mismatch")
    return dict(method=method, independent_cycles=cycles, raw_closure=raw_closure,
                optimizer_replayed=True)


@dataclass
class CameraCalibration:
    serial: str
    width: int
    height: int
    K: np.ndarray
    D: np.ndarray
    frame_id: str
    orientation: str = "raw"


def _capture_geometry(metadata, camera, intrinsic, role, partner=None):
    """Check raw image geometry, not photometric settings such as exposure."""
    frame, settings = metadata.get("frame"), metadata.get("settings", {})
    if (not isinstance(frame, dict) or not isinstance(settings, dict)
            or metadata.get("camera_serial") != intrinsic["camera_serial"]
            or metadata.get("role") != role
            or metadata.get("camera_position", camera) != camera
            or metadata.get("camera_model") != intrinsic.get("camera_model")
            or (partner is not None and metadata.get("paired_camera_serial") != partner)
            or [frame.get("width"), frame.get("height")] != [intrinsic["image_width"], intrinsic["image_height"]]
            or metadata.get("orientation", "raw") != "raw" or metadata.get("rotation_deg", 0) != 0
            or metadata.get("rectified", False) or metadata.get("flip_x", False) or metadata.get("flip_y", False)
            or frame.get("lost_packets", 0) != 0):
        raise CalibrationError("capture_identity_or_geometry_invalid")
    original = intrinsic.get("camera_settings") or {}
    defaults = dict(Width=intrinsic["image_width"], Height=intrinsic["image_height"],
                    OffsetX=0, OffsetY=0, BinningHorizontal=1, BinningVertical=1,
                    DecimationHorizontal=1, DecimationVertical=1, ReverseX=False, ReverseY=False)
    for key, default in defaults.items():
        if settings.get(key, default) != original.get(key, default):
            raise CalibrationError("capture_geometry_changed:" + key)
    pixel_format = original.get("PixelFormat")
    if pixel_format is not None and (settings.get("PixelFormat", pixel_format) != pixel_format
                                   or frame.get("pixel_type", pixel_format) != pixel_format):
        raise CalibrationError("capture_geometry_changed:PixelFormat")


def _visual_role_files(root, kind, device, role, intrinsics, provenance, refs=None):
    """Verify and watch selected images/metadata, preserving role-local pair IDs."""
    base = root / kind / device / role
    names = device.split("_") if kind == "edges" else [device]
    folders = {n: base / intrinsics[n]["camera_serial"] if kind == "edges" else base for n in names}
    watch(base.parent, provenance)
    watch(base, provenance)
    watch(base / ".selections", provenance)
    selected = set()
    for name, folder in folders.items():
        if folder.resolve() != folder or not folder.is_relative_to(root):
            raise CalibrationError("visual_capture_role_alias")
        watch(folder, provenance)
        for path in folder.iterdir():
            if path.name.startswith(".") or path.suffix not in (".png", ".json"):
                continue
            selection = read_optional(base / ".selections" / (path.stem.removesuffix("_" + name) + ".json"), provenance)
            if not selection.get("excluded"):
                if path.is_symlink() or not path.is_file():
                    raise CalibrationError("visual_capture_payload_alias")
                selected.add(path)
    declared = {}
    if refs is not None:
        if not isinstance(refs, list) or not refs:
            raise CalibrationError("visual_holdout_raw_unproven")
        for ref in refs:
            if not isinstance(ref, dict):
                raise CalibrationError("visual_holdout_raw_invalid")
            path = (root / ref["path"]).resolve()
            if path in declared or path not in selected:
                raise CalibrationError("visual_holdout_raw_invalid")
            declared[path] = ref.get("sha256")
        if set(declared) != selected:
            raise CalibrationError("visual_holdout_dataset_stale")
    if not selected:
        raise CalibrationError("visual_training_raw_unproven")
    payloads, digests, verified = {}, {}, []
    for path in sorted(selected):
        raw = path.read_bytes()
        digest = hashlib.sha256(raw).hexdigest()
        if refs is not None and declared[path] != digest:
            raise CalibrationError("visual_holdout_raw_digest_mismatch")
        watch(path, provenance)
        payloads[path], digests[path] = raw, digest
        verified.append(dict(path=str(path.relative_to(root)), sha256=digest))
    physical, captures, ids, images = set(), set(), {}, {}
    for name, folder in folders.items():
        ids[name], images[name] = set(), set()
        for path in sorted(p for p in selected if p.parent == folder and p.suffix == ".json"):
            metadata = json.loads(payloads[path])
            if not isinstance(metadata, dict):
                raise CalibrationError("visual_capture_metadata_invalid")
            partner = intrinsics[names[1] if name == names[0] else names[0]]["camera_serial"] if kind == "edges" else None
            _capture_geometry(metadata, name, intrinsics[name], role, partner)
            image = path.with_suffix(".png")
            identity = metadata.get("pair_id") if kind == "edges" else image.name
            if (identity in ids[name] or (kind == "edges" and (type(identity) is not int or identity < 1))
                    or image not in selected or metadata.get("image_sha256") != digests[image]):
                raise CalibrationError("visual_capture_identity_or_pairs_invalid")
            ids[name].add(identity)
            images[name].add(image.name)
            info = image.stat()
            physical.add((info.st_dev, info.st_ino))
            frame = metadata["frame"]
            serial = intrinsics[name]["camera_serial"]
            # A copied capture can have a different inode. Pair IDs, unlike
            # frame/timestamp identities, are deliberately local to each role.
            identities = set()
            for data, keys in ((metadata, ("capture_unix_ns", "frame_host_unix_ns")),
                               (frame, ("host_receive_unix_ns", "device_timestamp_raw", "frame_number"))):
                for key in keys:
                    value = data.get(key)
                    if value is None:
                        continue
                    if type(value) is not int or value < (0 if key == "frame_number" else 1):
                        raise CalibrationError("visual_capture_identity_invalid")
                    if key in ("device_timestamp_raw", "frame_number"):
                        generation = metadata.get("connection_generation")
                        if type(generation) is not int or generation < 0:
                            continue
                        identities.add((serial, key, generation, value))
                    else:
                        identities.add((serial, key, value))
            if not identities:
                raise CalibrationError("visual_capture_identity_unproven")
            captures.update(identities)
        if len([p for p in selected if p.parent == folder]) != 2 * len(ids[name]):
            raise CalibrationError("visual_capture_identity_or_pairs_invalid")
    return dict(raw_files=refs if refs is not None else verified,
                physical=physical, captures=captures, ids=ids, images=images)


def _independent_visual_roles(training, heldout):
    if training["physical"] & heldout["physical"] or training["captures"] & heldout["captures"]:
        raise CalibrationError("visual_training_holdout_payload_reused")


def _intrinsic_holdout_files(root, camera, report, intrinsic, provenance):
    refs = report.get("raw_files")
    if not isinstance(refs, list) or not refs:
        raise CalibrationError("intrinsic_holdout_raw_unproven")
    held = _visual_role_files(root, "intrinsics", camera, "validation", {camera: intrinsic}, provenance, refs)
    if held["images"][camera] != {r["image"] for r in report["records"]}:
        raise CalibrationError("intrinsic_holdout_selection_invalid")
    train = _visual_role_files(root, "intrinsics", camera, "train", {camera: intrinsic}, provenance)
    if intrinsic.get("images") is not None and train["images"][camera] != {r["file"] for r in intrinsic["images"]}:
        raise CalibrationError("intrinsic_training_selection_invalid")
    _independent_visual_roles(train, held)
    return dict(holdout_files=held["raw_files"], training_files=train["raw_files"])


def _stereo_holdout_files(root, edge, report, intrinsics, result, provenance):
    refs = report.get("raw_files")
    if not isinstance(refs, list) or not refs:
        raise CalibrationError("stereo_holdout_raw_unproven")
    held = _visual_role_files(root, "edges", edge, "validation", intrinsics, provenance, refs)
    expected = {r["pair_id"] for r in report["records"]}
    if any(ids != expected for ids in held["ids"].values()):
        raise CalibrationError("stereo_holdout_selection_invalid")
    train = _visual_role_files(root, "edges", edge, "train", intrinsics, provenance)
    used = result.get("pair_ids")
    if (not isinstance(used, list) or not used or any(type(i) is not int or i < 1 for i in used)
            or len(set(used)) != len(used) or result.get("used_pairs") != len(used)
            or any(ids != set(used) for ids in train["ids"].values())):
        raise CalibrationError("stereo_training_selection_invalid")
    if result.get("per_pair") is not None:
        records = result["per_pair"]
        if ({r["pair_id"] for r in records} != set(used) or len(records) != len(used)
                or any(train["images"][name] != {r[f"camera{i}_image"] for r in records}
                       for i, name in enumerate(edge.split("_"), 1))):
            raise CalibrationError("stereo_training_selection_invalid")
    _independent_visual_roles(train, held)
    return dict(holdout_files=held["raw_files"], training_files=train["raw_files"])


@dataclass
class CalibrationSession:
    session_id: str
    cameras: dict
    lidars: dict
    transforms: dict  # (camera, lidar) -> T_camera_from_lidar, metres
    camera_errors: dict = field(default_factory=dict)
    lidar_errors: dict = field(default_factory=dict)
    warnings: list = field(default_factory=list)
    provenance: dict = field(default_factory=dict)
    # Only the active result's original camera gets a direct route. A legacy
    # laser fallback requires a complete independent provenance proof first.
    # Keep these after the legacy fields for positional fixture compatibility.
    direct_transforms: dict = field(default_factory=dict)
    local_errors: dict = field(default_factory=dict)  # (camera, lidar) -> local QA
    intrinsic_errors: dict = field(default_factory=dict)
    stereo_chain_transforms: dict = field(default_factory=dict)
    stereo_chain_sources: dict = field(default_factory=dict)  # pair -> original direct camera

    def image_errors(self, camera):
        """Camera-only gate for engines, before choosing a LiDAR/pair.

        Loaded sessions separate intrinsic QA from visual-network QA. Older
        in-memory fixtures retain their original camera_errors semantics.
        Pair authorization still requires measurement_errors(camera, lidar).
        """
        errors = list(self.intrinsic_errors.get(camera, self.camera_errors.get(camera, [])))
        if camera not in self.cameras:
            errors.append("unknown_camera")
        return errors

    def measurement_scope(self, camera, lidar):
        """Describe the selected route, not its QA acceptance or availability."""
        pair = (camera, lidar)
        if pair in self.local_errors or pair in self.direct_transforms:
            return "local_direct"
        return "local_stereo_chain" if pair in self.stereo_chain_sources else "visual_network"

    def transform(self, camera, lidar):
        """Prefer direct, then measured one-edge routes; check errors before use.

        As with derived transforms, availability alone does not authorize use.
        A failed local route must never fall back to a derived transform.
        """
        try:
            if (camera, lidar) in self.local_errors or (camera, lidar) in self.direct_transforms:
                return self.direct_transforms[camera, lidar].copy()
            if (camera, lidar) in self.stereo_chain_sources:
                return self.stereo_chain_transforms[camera, lidar].copy()
            return self.transforms[camera, lidar].copy()
        except KeyError as exc:
            raise CalibrationError("transform_unavailable") from exc

    def measurement_errors(self, camera, lidar):
        pair = (camera, lidar)
        scope = self.measurement_scope(camera, lidar)
        if scope == "local_direct":
            errors = self.image_errors(camera) + list(self.local_errors.get(pair, []))
            available = self.direct_transforms
        elif scope == "local_stereo_chain":
            source = self.stereo_chain_sources[pair]
            errors = self.image_errors(camera)
            if self.measurement_scope(source, lidar) != "local_direct":
                errors.append("local_stereo_anchor_unavailable")
            else:
                errors.extend(self.measurement_errors(source, lidar))
            available = self.stereo_chain_transforms
        else:
            errors = list(self.camera_errors.get(camera, [])) + list(self.lidar_errors.get(lidar, []))
            if camera not in self.cameras:
                errors.append("unknown_camera")
            available = self.transforms
        if lidar not in self.lidars:
            errors.append("unknown_lidar")
        if pair not in available:
            errors.append("transform_unavailable")
        return errors

    def audit(self):
        return {"session_id": self.session_id, "cameras": list(self.cameras),
                "lidars": list(self.lidars), "derived_transforms": len(self.transforms),
                "camera_errors": self.camera_errors, "lidar_errors": self.lidar_errors,
                "direct_transforms": len(self.direct_transforms),
                "local_stereo_transforms": len(self.stereo_chain_transforms),
                "local_errors": {f"{c}_{l}": e for (c, l), e in self.local_errors.items()},
                "intrinsic_errors": self.intrinsic_errors,
                "warnings": self.warnings, "provenance": self.provenance}

    def is_current(self):
        """A session switch/edit invalidates a worker's old loaded snapshot."""
        path = self.provenance.get("session_path")
        if not path:
            return True  # Explicit in-memory calibrations, e.g. unit fixtures.
        try:
            return (hashlib.sha256(Path(path).read_bytes()).hexdigest() == self.provenance["session_sha256"]
                    and all(signature(p) == expected for p, expected in
                            self.provenance.get("dependency_signatures", {}).items()))
        except OSError:
            return False


def load_session(path):
    """Load session directory/session.json; never choose a session by mtime.

    Structural failures, including a malformed current visual graph, raise
    CalibrationError. QA failures remain in the audit. Explicit active pairs and
    legacy active fallbacks with complete local provenance can authorize direct
    measurements independently of visual-network QA. An authorized direct pair
    may also support one adjacent, current measured stereo edge with independently
    proven holdout files. Other pairs retain global QA; no route is recursive.
    """
    path = Path(path).expanduser().resolve()
    manifest = path if path.name == "session.json" else path / "session.json"
    root = manifest.parent
    try:
        manifest_bytes = manifest.read_bytes()
        s = json.loads(manifest_bytes)
        if s.get("schema") != 1 or not s.get("id"):
            raise CalibrationError("unsupported_session_schema")
        provenance = {"session_path": str(manifest),
                      "session_sha256": hashlib.sha256(manifest_bytes).hexdigest(), "artifacts": {}}
        revisions = read_optional(root / ".dataset_revisions.json", provenance)
        bindings = read_optional(root / ".dataset_result_versions.json", provenance)
        if any(type(value) is not int or value < 0 for value in revisions.values()):
            raise CalibrationError("invalid_dataset_revision")

        def read(ref):
            if not isinstance(ref, dict) or not ref.get("sha256"):
                raise CalibrationError("missing_artifact_digest")
            f = (root / ref["path"]).resolve()
            if not f.is_relative_to(root):
                raise CalibrationError("artifact_outside_session")
            raw = f.read_bytes()
            digest = hashlib.sha256(raw).hexdigest()
            if digest != ref["sha256"]:
                raise CalibrationError("artifact_digest_mismatch:" + ref["path"])
            provenance["artifacts"][ref["path"]] = digest
            watch(f, provenance)
            return json.loads(raw)

        def same_ref(a, b):
            return isinstance(a, dict) and isinstance(b, dict) and a.get("sha256") == b.get("sha256")

        reports, report_refs = [], []
        for ref in s.get("reports", []):
            if Path(ref.get("path", "")).name.startswith(("intrinsic_validation_", "stereo_validation_", "graph_validation_")):
                reports.append(read(ref))
                report_refs.append(ref)

        def latest_report(kind, name, inputs):
            return next(((ref, r) for ref, r in reversed(list(zip(report_refs, reports)))
                         if r.get("kind") == kind and r.get("camera", r.get("edge")) == name
                         and r.get("inputs") == inputs), None)

        def validated(kind, name, inputs):
            relevant = [r for r in reports if r.get("kind") == kind
                        and r.get("camera", r.get("edge")) == name and r.get("inputs") == inputs]
            # Registered ordering is authoritative: a later failed report revokes acceptance.
            dataset_kind = "intrinsics" if kind == "intrinsic_validation" else "edges"
            if kind == "graph_validation" and relevant:
                # freeze_graph -> validate_stereo(override) checks the mean,
                # not the legacy loader's separate maximum-RMS QA threshold.
                report = relevant[-1]
                records = report.get("records", [])
                values = np.asarray([r.get("rms_px", np.nan) for r in records], float)
                ids = [r.get("pair_id") for r in records]
                return bool(report.get("accepted") is True and not report.get("skipped")
                            and len(records) >= 2 and report.get("count") == len(records)
                            and None not in ids and len(set(ids)) == len(ids)
                            and report.get("validation_revision", 0) == revisions.get(f"edges/{name}/validation", 0)
                            and np.isfinite(values).all() and np.all(values >= 0)
                            and np.isclose(report.get("mean_rms_px", np.nan), values.mean())
                            and np.isclose(report.get("max_rms_px", np.nan), values.max())
                            and values.mean() <= 1.)
            return bool(relevant and visual_holdout_valid(relevant[-1], kind,
                        revisions.get(f"{dataset_kind}/{name}/validation", 0)))

        cameras, camera_errors, intrinsic_errors, lidar_errors = {}, {}, {}, {}
        intrinsic_data, intrinsic_capture_proofs = {}, {}
        serials = s["cameras"]
        if len(set(serials.values())) != len(serials) or not all(serials.values()):
            raise CalibrationError("ambiguous_camera_identity")
        for name, serial in serials.items():
            errors = intrinsic_errors[name] = []
            try:
                d = read(s["intrinsics"][name])
                k, dist = np.asarray(d["K"], float), np.asarray(d["D"], float).reshape(-1)
                width, height = int(d["image_width"]), int(d["image_height"])
                if d.get("camera_serial") != serial:
                    raise CalibrationError("intrinsic_serial_mismatch")
                if (k.shape != (3, 3) or not np.isfinite(k).all() or not np.isfinite(dist).all()
                        or dist.size not in (4, 5, 8, 12, 14) or min(width, height) <= 0
                        or min(k[0, 0], k[1, 1]) <= 0 or not np.allclose(k[2], [0, 0, 1])
                        or abs(k[0, 1]) > 1e-9 or abs(k[1, 0]) > 1e-9
                        or not 0 <= k[0, 2] < width or not 0 <= k[1, 2] < height):
                    raise CalibrationError("invalid_intrinsics")
                if "pinhole" not in d.get("model", "").lower() and d.get("model") != "plumb_bob":
                    raise CalibrationError("unsupported_distortion_model")
                if d.get("D_order", ["k1", "k2", "p1", "p2"])[:4] != ["k1", "k2", "p1", "p2"]:
                    raise CalibrationError("distortion_order_mismatch")
                settings = d.get("camera_settings", {})
                if (settings.get("OffsetX", 0) or settings.get("OffsetY", 0)
                        or settings.get("ReverseX", False) or settings.get("ReverseY", False)
                        or d.get("orientation", "raw") != "raw"):
                    raise CalibrationError("unsupported_calibration_image_orientation")
                cameras[name] = CameraCalibration(serial, width, height, k, dist, name + "_optical_frame")
                intrinsic_data[name] = d
                if not result_current(s["intrinsics"][name], "intrinsics", name, revisions, bindings):
                    errors.append("intrinsic_training_revision_stale")
                if not validated("intrinsic_validation", name, {name: s["intrinsics"][name]}):
                    errors.append("intrinsic_holdout_unvalidated")
            except (KeyError, ValueError, OSError, TypeError) as exc:
                errors.append(str(exc))
            camera_errors[name] = list(errors)

        visual = s.get("visual", {})
        v = read(visual["result"])
        if (v.get("unit") != "m" or v.get("convention") != "p_target = T_target_source @ p_source"
                or visual.get("intrinsics") != s["intrinsics"] or visual.get("stereo") != s["stereo"]):
            raise CalibrationError("visual_units_direction_or_dependencies_invalid")
        for key in ("topology", "measured_edges", "missing_edges", "independent_cycles"):
            if key in visual and visual[key] != v.get(key):
                raise CalibrationError("visual_network_metadata_mismatch:" + key)
        anchor = v["root"]
        if not isinstance(v["poses"], dict):
            raise CalibrationError("visual_poses_invalid")
        poses = {name: rigid(t) for name, t in v["poses"].items()}
        if (set(poses) != set(serials) or anchor not in poses
                or not np.allclose(poses[anchor], np.eye(4), atol=1e-6, rtol=0)):
            raise CalibrationError("visual_root_invalid")
        measured = v["measured_edges"]
        if (not isinstance(measured, list) or not all(isinstance(e, str) for e in measured)
                or len(set(measured)) != len(measured) or set(measured) != set(s["stereo"])):
            raise CalibrationError("visual_measured_edges_invalid")
        adjacency, edges, graph_qa = {name: [] for name in serials}, {}, []
        stereo_accepted, stereo_results = {}, {}
        for edge in measured:
            a, b = edge.split("_")
            if a not in serials or b not in serials or a == b:
                raise CalibrationError("visual_edge_invalid:" + edge)
            entry = s["stereo"][edge]
            d = read(entry["result"])
            stereo_results[edge] = d
            for idx, name in enumerate((a, b), 1):
                if (d[f"camera{idx}"]["serial"] != serials[name]
                        or (name in cameras and d[f"camera{idx}_image_size"] != [cameras[name].width, cameras[name].height])
                        or not same_ref(entry["intrinsics"][name], s["intrinsics"][name])):
                    raise CalibrationError("stereo_identity_size_or_dependencies_invalid:" + edge)
            t = np.eye(4)
            t[:3, :3] = d["R_camera1_to_camera2"]
            t[:3, 3] = np.asarray(d["T_camera1_to_camera2_mm"], float).reshape(3) / 1000
            edges[edge] = rigid(t)
            accepted = (d.get("pair_review", {}).get("accepted") is True
                        and validated("stereo_validation", edge, entry)
                        and result_current(entry["result"], "edges", edge, revisions, bindings)
                        and not camera_errors[a] and not camera_errors[b])
            adjacency[a].append((b, accepted))
            adjacency[b].append((a, accepted))
            stereo_accepted[edge] = accepted
            graph_qa.append(validated("graph_validation", edge, entry))
        verified = provenance["visual_verification"] = _verify_visual(v, poses, edges)
        graph_mode = v.get("method") is not None
        closure = verified.get("raw_closure", {})
        closure_rejected = (closure.get("rotation_deg", 0) > .5
                            or closure.get("translation_mm", 0) > 50)
        # Reachability through independently held-out measured edges, never inferred missing edges.
        reached, pending = set(), [anchor]
        while pending:
            name = pending.pop()
            if name in reached:
                continue
            reached.add(name)
            pending.extend(n for n, ok in adjacency.get(name, []) if ok and n not in reached)
        for name in cameras:
            if name not in reached or name not in poses:
                camera_errors[name].append("visual_path_unvalidated")
            if visual.get("frozen") is not True:
                camera_errors[name].append("visual_not_frozen")
            if graph_mode and not all(graph_qa):
                camera_errors[name].append("visual_graph_holdout_unvalidated")
            if closure_rejected:
                camera_errors[name].append("visual_raw_closure_rejected")

        transforms, direct_transforms, local_errors = {}, {}, {}
        lidars = s.get("lidar", {})
        for lid, profile in lidars.items():
            errors = lidar_errors[lid] = []
            # Accumulate common QA independently; global failures are never
            # removed from a cached list to manufacture local acceptance.
            pair_errors = []
            legacy_check = None

            def reject(reason):
                errors.append(reason)
                pair_errors.append(reason)

            try:
                # Current activation is authoritative, including diagnostic or
                # failed QA selections. Never silently fall back to old laser.
                active = s.get("laser_active", {})
                if lid not in active:
                    legacy_check = provenance.setdefault("legacy_local_checks", {})[lid] = {
                        "accepted": False, "reason": "legacy_training_revision_unproven"}
                entry = active[lid] if lid in active else s["laser"][lid]
                if not isinstance(entry, dict) or not entry:
                    raise CalibrationError("laser_active_invalid")
                if entry.get("diagnostic"):
                    reject("laser_active_diagnostic")
                if entry.get("validation_stale"):
                    reject("lidar_validation_stale")
                d = read(entry["result"])
                if (not profile.get("serial") or profile.get("confirmed") is not True
                        or any(entry["profile"].get(k) != profile.get(k) for k in ("serial", "frame", "device_ip", "topic"))
                        or s.get("lidar_identity", {}).get(lid, {}).get("serial") != profile["serial"]):
                    raise CalibrationError("lidar_identity_unverified")
                verify_profile(profile, entry["profile"], provenance)
                if lid == "QT128" and not profile.get("firetimes"):
                    raise CalibrationError("qt128_firetimes_missing")
                target = d["target_frame"]
                target_camera = next((n for n, c in cameras.items() if c.frame_id == target), None)
                if (not target_camera or d.get("camera_serial") != serials[target_camera]
                        or d.get("identity_verified") is not True or d.get("lidar_id") != lid
                        or d.get("source_frame") != profile["frame"]):
                    raise CalibrationError("extrinsic_identity_or_frame_mismatch")
                if entry.get("camera", target_camera) != target_camera or entry.get("model", lid) != lid:
                    raise CalibrationError("laser_active_identity_mismatch")
                if lid in active:
                    local_errors[target_camera, lid] = pair_errors
                if camera_errors[target_camera]:
                    errors.append("lidar_anchor_camera_unvalidated")
                if d.get("translation_unit") != "m" or d.get("equation") != "p_camera = R @ p_lidar + t":
                    raise CalibrationError("extrinsic_units_or_direction_invalid")
                registered_visual = entry.get("visual") or {}
                global_current = (same_ref(registered_visual.get("result"), visual["result"])
                                  and registered_visual.get("intrinsics") == s["intrinsics"]
                                  and registered_visual.get("stereo") == s["stereo"])
                if not global_current:
                    errors.append("extrinsic_dependencies_stale")
                t = rigid(d["T_camera_from_lidar"])
                if not np.allclose(rigid(d["T_lidar_from_camera"]) @ t, np.eye(4), atol=5e-4):
                    raise CalibrationError("extrinsic_inverse_mismatch")
                if lid in active:
                    direct_transforms[target_camera, lid] = t
                if global_current:
                    for name in cameras:
                        if name in poses and target_camera in poses:
                            transforms[name, lid] = rigid(np.linalg.inv(poses[name]) @ poses[target_camera] @ t)
                pair = f"{target_camera}_{lid}"
                if lid in active:
                    edge = s.get("laser_edges", {}).get(pair, {})
                    if (entry.get("dataset_revision", 0) != edge.get("dataset_revision", 0)
                            or entry.get("board") != s.get("board")
                            or not same_ref(entry.get("intrinsic"), s["intrinsics"][target_camera])):
                        reject("laser_active_dependencies_stale")
                    if entry.get("training_dataset") != dataset_fingerprint(root, pair, revisions, ("train",), provenance):
                        reject("laser_training_dataset_stale")
                    if entry.get("validation_dataset", entry.get("dataset")) != dataset_fingerprint(root, pair, revisions, ("train", "validation"), provenance):
                        reject("laser_validation_dataset_stale")
                elif revisions.get(f"laser/{pair}/train", 0):
                    verify_legacy_training(root, target_camera, lid, d, s["intrinsics"][target_camera],
                                           entry["profile"], s.get("board"), read, provenance)
                    provenance.setdefault("legacy_training_checks", {})[lid] = {
                        "selected_scenes_verified": len(d["actually_used_by_official_multi"]),
                        "raw_payload_rehashed": False}
                if entry.get("validation_accepted") is not True:
                    reject("lidar_holdout_rejected")
                validation = read(entry["validation_report"])
                if (not lidar_holdout_valid(validation)
                        or not np.allclose(rigid(validation["T_camera_from_lidar"]), t, atol=1e-7)
                        or (lid not in active and validation.get("validation_revision", 0) != revisions.get(f"laser/{pair}/validation", 0))):
                    reject("lidar_holdout_invalid")
                inputs = validation.get("validation_inputs")
                if inputs is not None and (not same_ref(inputs.get("primary"), entry["result"])
                        or inputs.get("camera") != target_camera
                        or any(inputs.get("profile", {}).get(k) != entry["profile"].get(k) for k in
                               ("serial", "frame", "device_ip", "topic", "correction_sha256", "firetimes_sha256"))):
                    reject("lidar_holdout_dependencies_stale")
                if lid in active and inputs is not None:
                    # A composed/other-camera check is not a check of this
                    # original direct pair, even when matrices happen to match.
                    if (inputs.get("scope", "local") != "local"
                            or inputs.get("composition_inputs")
                            or inputs.get("profile") != entry["profile"]
                            or (inputs.get("intrinsic") is not None
                                and not same_ref(inputs["intrinsic"], s["intrinsics"][target_camera]))
                            or (inputs.get("dataset") is not None
                                and inputs["dataset"] != entry.get("validation_dataset", entry.get("dataset")))):
                        reject("lidar_local_holdout_dependencies_stale")
                if lid in active and any(
                        key in validation and validation[key] != expected
                        for key, expected in (("camera_serial", serials[target_camera]),
                                              ("target_frame", target), ("lidar_id", lid),
                                              ("source_frame", profile["frame"]),
                                              ("translation_unit", "m"),
                                              ("equation", "p_camera = R @ p_lidar + t"))):
                    reject("lidar_local_holdout_identity_mismatch")
                legacy_training_proven = (legacy_check is not None
                                          and lid in provenance.get("legacy_training_checks", {}))
                if legacy_training_proven and not any(key in validation for key in
                        ("validation_inputs", "camera_serial", "target_frame", "source_frame",
                         "lidar_id", "identity_verified", "scenes")):
                    # Bare historical reports keep their original global-only
                    # contract. A report that supplies local source evidence
                    # must pass the proof; failure cannot fall back to global.
                    legacy_check["reason"] = "legacy_local_holdout_provenance_missing"
                elif legacy_training_proven:
                    try:
                        proof = _verify_legacy_local(root, target_camera, lid, entry, d, validation,
                                                     s["intrinsics"][target_camera], s.get("board"),
                                                     read, provenance)
                    except (KeyError, ValueError, OSError, TypeError) as exc:
                        legacy_check["reason"] = str(exc)
                        reject(str(exc))
                    else:
                        # The shared QA errors stay attached even if source
                        # provenance is sound (notably failed QT holdouts).
                        direct_transforms[target_camera, lid] = t
                        local_errors[target_camera, lid] = pair_errors
                        failures = intrinsic_errors[target_camera] + pair_errors
                        legacy_check.update(proof, accepted=not failures,
                                            reason=failures if failures else None)
            except (KeyError, ValueError, OSError, TypeError, StopIteration) as exc:
                reject(str(exc))
                if legacy_check is not None:
                    legacy_check["reason"] = str(exc)
        stereo_chain_transforms, stereo_chain_sources = {}, {}
        adjacent = {frozenset((f"cam{i}", f"cam{i % 10 + 1}")) for i in range(1, 11)}
        for (source, lid), direct in direct_transforms.items():
            if local_errors.get((source, lid)) != [] or intrinsic_errors[source]:
                continue
            source_entry = s.get("laser_active", {}).get(lid, s.get("laser", {}).get(lid))
            for edge, measured_transform in edges.items():
                ends = edge.split("_")
                if source not in ends or frozenset(ends) not in adjacent:
                    continue
                target = ends[1] if source == ends[0] else ends[0]
                pair = (target, lid)
                # Explicit direct selections win even when failed. Preserve an
                # already-authorized global route and its optimized geometry.
                if (pair in local_errors or pair in direct_transforms
                        or (pair in transforms and not camera_errors[target] and not lidar_errors[lid])):
                    continue
                entry = s["stereo"][edge]
                if (not stereo_accepted[edge]
                        or entry["intrinsics"] != {n: s["intrinsics"][n] for n in ends}):
                    continue
                ref, report = latest_report("stereo_validation", edge, entry)
                check = provenance.setdefault("local_stereo_checks", {})[f"{target}_{lid}"] = {
                    "accepted": False, "source_camera": source, "source_scope": "local_direct",
                    "source_result": source_entry["result"], "source_holdout": source_entry["validation_report"],
                    "edge": edge, "edge_result": entry["result"], "stereo_holdout": ref}
                try:
                    # Stronger raw proof belongs only to this new scope. It
                    # must neither poison legacy image/global QA nor displace
                    # an already-authorized global route (skipped above).
                    for name in ends:
                        if name not in intrinsic_capture_proofs:
                            intrinsic_ref, intrinsic_report = latest_report(
                                "intrinsic_validation", name, {name: s["intrinsics"][name]})
                            proof = _intrinsic_holdout_files(root, name, intrinsic_report,
                                                            intrinsic_data[name], provenance)
                            intrinsic_capture_proofs[name] = dict(report=intrinsic_ref, **proof)
                    raw_proof = _stereo_holdout_files(root, edge, report, intrinsic_data, stereo_results[edge], provenance)
                except (KeyError, ValueError, OSError, TypeError) as exc:
                    check["reason"] = str(exc)
                    continue
                forward = source == ends[0]
                measured = measured_transform if forward else np.linalg.inv(measured_transform)
                stereo_chain_transforms[pair] = rigid(measured @ direct)
                stereo_chain_sources[pair] = source
                check.update(accepted=True, raw_files=raw_proof["holdout_files"],
                             training_files=raw_proof["training_files"],
                             intrinsic_holdouts={n: intrinsic_capture_proofs[n] for n in ends},
                             direction="forward" if forward else "inverse",
                             equation="T_target_lidar = T_target_anchor_measured @ T_anchor_lidar_direct",
                             warning="one measured stereo edge; not fully network certified")
        warnings = list(v.get("limitations", []))
        if stereo_chain_transforms:
            warnings.append("local_stereo_chain: one measured stereo edge; not fully network certified")
        if not verified["independent_cycles"]:
            warnings.append("visual_tree_without_independent_cycle; derived accuracy is not independently certified")
        return CalibrationSession(s["id"], cameras, lidars, transforms, camera_errors,
                                  lidar_errors, warnings, provenance,
                                  direct_transforms=direct_transforms, local_errors=local_errors,
                                  intrinsic_errors=intrinsic_errors,
                                  stereo_chain_transforms=stereo_chain_transforms,
                                  stereo_chain_sources=stereo_chain_sources)
    except (KeyError, ValueError, TypeError, OSError) as exc:
        if isinstance(exc, CalibrationError):
            raise
        raise CalibrationError(str(exc)) from exc
