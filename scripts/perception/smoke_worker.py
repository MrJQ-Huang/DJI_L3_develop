#!/usr/bin/env python3
"""Real image -> file exchange -> managed worker -> detections -> graceful stop."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default="cpu")
    args = parser.parse_args()
    import cv2
    from calibration_system.perception.runtime.exchange import LatestFrameExchange

    runtime = ROOT / "data/perception/worker-smoke" / f"{args.device}-{uuid.uuid4().hex[:8]}"
    exchange = LatestFrameExchange(runtime, max_age_s=5)
    frame = cv2.imread(str(ROOT / "data/perception/examples/bus.jpg"))
    if frame is None:
        raise RuntimeError("Missing bus.jpg")
    launcher = ROOT / "scripts/perception/start.sh"
    env = os.environ.copy()
    # Deliberately contaminate the caller, then verify launcher cleans the child.
    env.update(PYTHONPATH="/opt/ros/humble/lib/python3.10/site-packages", PYTHONHOME="/invalid-ros-home",
               ROS_DISTRO="humble", AMENT_PREFIX_PATH="/opt/ros/humble")

    def control(action, expected=0):
        result = subprocess.run(["bash", str(launcher), action, "--runtime-dir", str(runtime),
                                 "--device", args.device], cwd=ROOT, env=env,
                                capture_output=True, text=True, timeout=60)
        if result.returncode != expected:
            raise RuntimeError(f"{action}: exit {result.returncode}; {result.stdout}; {result.stderr}")
        return json.loads(result.stdout.strip().splitlines()[-1])

    report = {"runtime": str(runtime), "device": args.device}
    try:
        started = control("start")
        report["start"] = started
        duplicate = control("start")
        assert duplicate["already_running"] and duplicate["pid"] == started["pid"]
        child_env = Path(f"/proc/{started['pid']}/environ").read_bytes().split(b"\0")
        keys = {entry.split(b"=", 1)[0].decode() for entry in child_env if entry}
        assert not {"PYTHONPATH", "PYTHONHOME", "ROS_DISTRO", "AMENT_PREFIX_PATH"} & keys
        report["ros_environment_removed"] = True
        for attempt in range(5):
            request = exchange.publish(frame, camera="cam1", serial="official-bus-smoke",
                                       generation="real-model", frame_id=str(attempt))
            assert not Path(request["image_path"]).is_absolute()
            deadline = time.monotonic() + 5.5
            result = None
            while time.monotonic() < deadline:
                result = exchange.read_result(request)
                if result is not None:
                    break
                time.sleep(0.05)
            if result is not None:
                break
        if result is None:
            raise RuntimeError(f"No fresh matching result: {control('status')}")
        assert result["error"] is None, result["error"]
        assert result["request_id"] == request["request_id"]
        labels = {d["label"] for d in result["detections"]}
        assert {"person", "bus"} <= labels, labels
        assert all(d["distance_m"] is None and d["position_m"] is None and d["lidar_id"] is None
                   for d in result["detections"])
        report.update(request=request, result=result, status=control("status"), passed=True)
    finally:
        report["stop"] = control("stop")
        report["after_stop"] = control("status", expected=3)
        (runtime / "smoke-report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n")
    print(json.dumps({"passed": True, "report": str(runtime / "smoke-report.json"),
                      "inference_ms": report["result"]["inference_ms"],
                      "labels": sorted(labels)}, ensure_ascii=False))


if __name__ == "__main__":
    main()
