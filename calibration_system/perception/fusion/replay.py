"""Offline pairing entry: python -m ...fusion.replay --session DIR --pairs JSONL."""
import argparse
import json
from pathlib import Path
import sys
import time

from ..calibration import load_session
from .engine import FusionEngine
from .inputs import load_cloud, read_rosbag


def replay_pairs(session, pairs_path, *, max_time_delta_s=.10):
    """Yield contract result dictionaries, preserving request identity.

    Each JSONL row contains request, detections, clouds:[NPZ paths] and/or
    bags:[{path,topic,lidar_id,serial,clock_domain,timestamp_source,up_vector}].
    Relative paths are resolved against the pairing manifest, never cwd.
    """
    engine = FusionEngine(session, max_time_delta_s)
    pairs_path = Path(pairs_path).resolve()
    with pairs_path.open(encoding="utf-8") as stream:
        for line in stream:
            if not line.strip():
                continue
            row = json.loads(line)
            started = time.monotonic()
            request = row["request"]
            clouds = [load_cloud(pairs_path.parent / p) for p in row.get("clouds", [])]
            for spec in row.get("bags", []):
                options = dict(spec)
                path = pairs_path.parent / options.pop("path")
                best, best_delta = None, float("inf")
                domain = request.get("clock_domain")
                timestamp = request.get("received_monotonic") if domain == "host_monotonic" else request.get("timestamp")
                for cloud in read_rosbag(path, **options):
                    if domain != cloud.clock_domain or timestamp is None:
                        continue
                    delta = abs(float(timestamp) - cloud.timestamp)
                    if delta < best_delta:
                        best, best_delta = cloud, delta
                if best is not None:
                    clouds.append(best)
            detections = engine.fuse(request, row["detections"], clouds)
            completed = time.monotonic()
            yield {**request, "detections": detections, "error": None,
                   "completed_monotonic": completed,
                   "inference_ms": 0.0,  # Replay consumes already supplied detections.
                   "fusion_ms": (completed - started) * 1000}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session", required=True)
    parser.add_argument("--pairs", required=True)
    parser.add_argument("--max-time-delta", type=float, default=.10)
    args = parser.parse_args(argv)
    for result in replay_pairs(load_session(args.session), args.pairs, max_time_delta_s=args.max_time_delta):
        sys.stdout.write(json.dumps(result, ensure_ascii=False, allow_nan=False) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
