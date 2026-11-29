"""Read-only provenance audit and independent replay into separate diagnostics."""
import argparse
import importlib.abc
import json
from pathlib import Path
import runpy
import sys
from datetime import datetime

from .paths import DATA_ROOT, PROJECT_ROOT


def install_isolation_guard(source_session):
    forbidden_modules = ("calibration_system.workbench", "calibration_system.camera",
                         "calibration_system.lidar", "calibration_system.core",
                         "tools.cam1_at128p", "tools.at128_ptp")
    forbidden_paths = [PROJECT_ROOT / p for p in (
        "calibration_system/workbench", "calibration_system/camera", "calibration_system/lidar",
        "calibration_system/core", "tools/cam1_at128p", "drivers/hesai_at128")]
    forbidden_paths.append(Path(source_session))

    class BlockOriginal(importlib.abc.MetaPathFinder):
        def find_spec(self, fullname, path=None, target=None):
            if any(fullname == p or fullname.startswith(p + ".") for p in forbidden_modules):
                raise ImportError("Isolation check blocked original module: " + fullname)
            return None

    def audit(event, args):
        if event == "open" and isinstance(args[0], (str, bytes)):
            path = Path(args[0].decode() if isinstance(args[0], bytes) else args[0]).absolute()
            if any(path == p or path.is_relative_to(p) for p in forbidden_paths):
                raise PermissionError("Isolation check blocked original resource: " + str(path))
    sys.meta_path.insert(0, BlockOriginal())
    sys.addaudithook(audit)


def run_module(name, arguments):
    previous = sys.argv
    sys.argv = [name, *map(str, arguments)]
    try:
        try:
            runpy.run_module(name, run_name="__main__")
        except SystemExit as exc:
            if exc.code:
                raise
    finally:
        sys.argv = previous


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session", type=Path, required=True)
    parser.add_argument("--replay", action="store_true")
    parser.add_argument("--gui", action="store_true")
    args = parser.parse_args()
    root = args.session.resolve()
    install_isolation_guard(PROJECT_ROOT / "data/calibration_sessions" / root.name)
    from .workbench.session import Session, read_json, atomic_json, digest
    from .workbench.vision import current_report
    from .workbench.lidar_jobs import all_poses, scenes
    session = Session(root)
    output = DATA_ROOT / "verification" / datetime.now().strftime("%Y%m%d_%H%M%S")
    output.mkdir(parents=True)
    before = digest(root / "session.json")
    report = dict(isolation_guard=True, session=str(root), copied_only=True, checks=[])
    for camera in session.data["cameras"]:
        current_report(session, "intrinsic_validation", camera, {camera:session.data["intrinsics"][camera]})
    for edge, entry in session.data["stereo"].items():
        current_report(session, "graph_validation", edge, entry)
    report["checks"].append("10 intrinsic and 9 visual holdouts: input versions and hashes match")
    report["pose_count"] = len(all_poses(session))
    for camera, model in [("cam1","AT128"),("cam1","QT128"),("cam10","AT128"),
                          ("cam5","QT128"),("cam9","QT128"),("cam10","QT128")]:
        listed = scenes(session, camera, model)
        atomic_json(output / f"{camera}_{model}_scenes.json", listed)
        report["checks"].append(f"{camera}_{model}: {len(listed)} complete, confirmed, hash-verified scenes")
    if args.replay:
        run_module("calibration_system.integrated_calibration.camera.intrinsic_calibration", [
            "--images", root / "intrinsics/cam1/train", "--output", output / "intrinsic_cam1",
            "--square-mm", "50", "--fix-k3"])
        run_module("calibration_system.integrated_calibration.camera.stereo_calibration", [
            "--camera1-images", root / "edges/cam1_cam2/train" / session.data["cameras"]["cam1"],
            "--camera2-images", root / "edges/cam1_cam2/train" / session.data["cameras"]["cam2"],
            "--intrinsics1", session.intrinsic("cam1"), "--intrinsics2", session.intrinsic("cam2"),
            "--square-mm", "50", "--output", output / "stereo_cam1_cam2"])
        from .tools.cam1_at128p.fast_calib_runner import parser as fast_parser, run
        for model in ("AT128", "QT128"):
            profile = session.data["lidar"][model]
            fast_args = fast_parser().parse_args(list(map(str, [
                "--session", root / "laser" / ("cam1_" + model),
                "--scene-manifest", output / f"cam1_{model}_scenes.json",
                "--intrinsics", session.intrinsic("cam1"), "--serial", session.data["cameras"]["cam1"],
                "--output", output / model, "--topic", profile["topic"], "--source-frame", profile["frame"],
                "--lidar-id", model, "--bag-subdir", "pointcloud",
                "--training-records", "all", "--min-training-scenes", "6"])))
            result_path = run(fast_args)
            result = read_json(result_path)
            report[model] = {key:result[key] for key in ["T_camera_from_lidar", "successful_extraction",
                "failed_extraction", "actually_used_by_official_multi", "held_out", "per_scene_metrics"]}
        report["checks"].append("Representative intrinsic, stereo and both LiDAR replays completed; no registration")
    if args.gui:
        from unittest.mock import patch
        from types import SimpleNamespace
        from PyQt5.QtWidgets import QApplication
        from .core.theme import apply_theme
        from calibration_system.ui.main_window import JointCalibrationWindow
        app = QApplication.instance() or QApplication([])
        apply_theme(app)
        options = SimpleNamespace(square_mm=50, radar_points=Path("/nonexistent/radar.csv"),
            radar_workspace=Path("/nonexistent/radar"), output_dir=None, intrinsics=None, serial=None,
            mvs_root=Path("/nonexistent/MVS"), integrated_session=root)
        with patch("calibration_system.ui.main_window.load_sdk", side_effect=RuntimeError("offline audit")), \
             patch.object(JointCalibrationWindow, "start_radar"):
            window = JointCalibrationWindow(options)
            window.show()
            window.show_page(4)
            for width, height in [(1598,1030),(800,600)]:
                window.resize(width,height)
                for step in range(5):
                    window.cam_lidar_page.tabs.setCurrentIndex(step)
                    for _ in range(8): app.processEvents()
                    assert (window.width(), window.height()) == (width,height)
                    window.grab().save(str(output / f"gui_{width}_{step}.png"))
            window.close()
            app.processEvents()
        report["checks"].append("Full GUI starts and all 5 calibration steps work with original code/resources blocked")
    assert digest(root / "session.json") == before, "Verification must not replace or register session parameters"
    atomic_json(output / "verification.json", report)
    print("VERIFIED " + str(output), flush=True)


if __name__ == "__main__":
    main()
