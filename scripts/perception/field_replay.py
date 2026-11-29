#!/usr/bin/env python3
"""Verify/replay recorded samples offline. No exchange publication or inference."""
import argparse
from collections import Counter
from fractions import Fraction
import json
import math
from pathlib import Path
import sys
import time

if str(Path(__file__).resolve().parent) not in sys.path:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
from field_record import (SAMPLING_NOTICE, bounded_read, cloud_metadata, local_path,
                          positive, read_json, result_matches, sha256, validate_image,
                          validate_request, NPY_MAGIC, npy_frame_layout, atomic_json)

VIDEO_TIME_BASE = Fraction(1, 1_000_000)


def video_canvas(frame, row, *, overlay, duration, sample_hz):
    """Original pixels retain their size; disclosure is in an added header band."""
    import cv2
    import numpy as np
    height, width = frame.shape[:2]
    canvas = np.zeros((height + 96 + height % 2, max(960, width + width % 2), 3), np.uint8)
    canvas[96:96 + height, :width] = frame
    request, result = row["request"], row["result"]
    state = "RESULT UNAVAILABLE" if result is None else (
        "RESULT ERROR" if result["error"] else f"MATCHED RESULT: {len(result['detections'])} detections")
    if overlay and result is not None and result["error"] is None:
        for detection in result["detections"]:
            x1, y1, x2, y2 = [int(x) for x in detection["bbox_xyxy"]]
            cv2.rectangle(canvas, (x1, y1 + 96), (x2, y2 + 96), (60, 230, 130), 2)
            distance = detection.get("distance_m")
            label = f"{detection['label']} {detection['confidence']:.2f}"
            if detection.get("track_id") is not None:
                label += f" id={detection['track_id']}"
            label += " range=unknown" if distance is None else f" range={distance:.2f}m"
            cv2.putText(canvas, label.encode("ascii", "replace").decode(),
                        (x1, max(108, y1 + 90)), cv2.FONT_HERSHEY_SIMPLEX, .5, (60, 230, 130), 1)
    lines = [f"{'OVERLAY' if overlay else 'ORIGINAL'} | SAMPLED RECORDING - NOT ORIGINAL 30 FPS VIDEO",
             f"{request['camera']} frame={request['frame_id'][:24]} source_monotonic={request['received_monotonic']:.6f}",
             f"{state} | display hold={duration:.6f}s | requested poll Hz={sample_hz or 'unknown'} (not camera FPS)"]
    for index, line in enumerate(lines):
        cv2.putText(canvas, line, (10, 23 + index * 29), cv2.FONT_HERSHEY_SIMPLEX,
                    .50, (0, 230, 255), 1, cv2.LINE_AA)
    return canvas


class TimestampVideo:
    """CPU H.264 with explicit PTS/duration; no repeated frames or CFR conversion."""
    def __init__(self, path, width, height, *, rate_hint=5):
        import av
        self.av, self.path = av, Path(path)
        self.container = av.open(str(path), "w", format="mp4", options={"movflags": "+faststart"})
        try:
            self.container.metadata["comment"] = SAMPLING_NOTICE
            self.stream = self.container.add_stream("libx264", rate=Fraction(str(rate_hint)).limit_denominator(10000))
            self.stream.width, self.stream.height = width, height
            self.stream.pix_fmt = "yuv420p"
            self.stream.time_base = VIDEO_TIME_BASE
            self.stream.codec_context.time_base = VIDEO_TIME_BASE
            self.stream.codec_context.max_b_frames = 0
            self.stream.codec_context.thread_count = 1
            self.stream.options = {"preset": "veryfast", "tune": "zerolatency", "crf": "18"}
        except BaseException:
            self.container.close()
            raise
        self.durations, self.count, self.last_pts = {}, 0, -1
        self.closed = False

    def _mux(self, packets):
        for packet in packets:
            pts = round(packet.pts * packet.time_base / VIDEO_TIME_BASE)
            if pts not in self.durations:
                raise ValueError("encoder_returned_unexpected_timestamp")
            packet.duration = round(self.durations.pop(pts) * VIDEO_TIME_BASE / packet.time_base)
            self.container.mux(packet)

    def write(self, image, pts, duration):
        if pts <= self.last_pts or duration < 1:
            raise ValueError("source_timestamps_not_distinct_at_microsecond_precision")
        self.last_pts = pts
        frame = self.av.VideoFrame.from_ndarray(image, format="bgr24")
        frame.pts, frame.time_base = pts, VIDEO_TIME_BASE
        self.durations[pts] = duration
        self._mux(self.stream.encode(frame))
        if len(self.durations) > 16:
            raise ValueError("encoder_buffer_exceeds_bound")
        self.count += 1

    def close(self):
        if self.closed:
            return
        self.closed = True
        try:
            self._mux(self.stream.encode())
            if self.durations:
                raise ValueError("encoder_did_not_emit_all_samples")
        finally:
            self.container.close()


def export_videos(session, output=None, *, tail_seconds=.2, max_file_bytes=64 * 1024**2):
    """One encoded frame per verified sample, with source receive-time VFR pacing.

    Per-camera pending samples and encoders are bounded by the ten-camera
    contract. The final frame has an explicitly declared presentation duration.
    """
    try:
        import av
    except ImportError as exc:
        raise RuntimeError("MP4 export requires PyAV; use the isolated environment in field-record-replay.md") from exc
    if not math.isfinite(tail_seconds) or tail_seconds <= 0:
        raise ValueError("tail_seconds_must_be_finite_and_positive")
    session = Path(session).expanduser().resolve(strict=True)
    manifest = manifest_for(session)
    if manifest["status"] != "complete":
        raise ValueError("finish_recording_before_video_export")
    if not manifest.get("stats", {}).get("saved", 0):
        raise ValueError("no_recorded_samples_to_export")
    output = Path(output).expanduser().resolve() if output else session / "videos"
    protected = [manifest.get("source"), manifest.get("cloud_root"),
                 manifest.get("provenance", {}).get("effective_config", {}).get("lidar_runtime_dir")]
    for path in filter(None, protected):
        if output.is_relative_to(Path(path).expanduser().resolve()):
            raise ValueError("video_output_must_be_outside_live_exchange_and_clouds")
    requested_hz = manifest.get("requested_sample_hz")
    if type(requested_hz) not in (int, float) or not math.isfinite(requested_hz) or requested_hz <= 0:
        requested_hz = None
    output.mkdir(parents=True, exist_ok=False)
    report = {"schema": "perception-field-videos", "version": 1, "status": "exporting",
              "session": str(session), "recording_manifest_sha256": sha256((session / "manifest.json").read_bytes()),
              "sampling_notice": SAMPLING_NOTICE, "timing": "VFR from request.received_monotonic; per-segment origin",
              "time_base": "1/1000000", "tail_seconds": tail_seconds,
              "tail_policy": "Final sample presentation hold only; not an observed source interval",
              "requested_sample_hz": requested_hz, "source_camera_fps": None,
              "missing_source_frames": None, "recording_stats": manifest.get("stats", {}),
              "provenance": manifest.get("provenance", {}), "encoder": {"name": "libx264", "pyav": av.__version__,
              "device": "cpu", "rate_hint": requested_hz or 5, "rate_hint_is_measured_fps": False},
              "per_camera": {}, "frame_index": "video_frames.jsonl"}
    atomic_json(output / "export.json", report)
    states, encoders, partials, delivered = {}, [], [], []

    def emit(state, row, encoded, next_stamp, index):
        request = row["request"]
        stamp = request["received_monotonic"]
        key = tuple(request[k] for k in ("serial", "generation", "width", "height"))
        if state.get("segment_key") != key:
            for writer in state.get("writers", []):
                writer.close()
            number = len(state["stats"]["segments"]) + 1
            segment = {"number": number, "source_start_monotonic": stamp, "serial": request["serial"],
                       "generation": request["generation"], "source_width": request["width"],
                       "source_height": request["height"], "frames": 0}
            state["stats"]["segments"].append(segment)
            state.update(segment_key=key, segment=segment, writers=[])
            for kind in ("original", "overlay"):
                name = f"{request['camera']}-{number:03d}-{kind}.mp4"
                path = output / ("." + name)
                partials.append((path, output / name))
                writer = TimestampVideo(path, max(960, request["width"] + request["width"] % 2),
                                        request["height"] + 96 + request["height"] % 2,
                                        rate_hint=requested_hz or 5)
                encoders.append(writer)
                state["writers"].append(writer)
                segment[kind] = name
        segment = state["segment"]
        pts = round((stamp - segment["source_start_monotonic"]) * 1_000_000)
        end = (round((next_stamp - segment["source_start_monotonic"]) * 1_000_000)
               if next_stamp is not None else pts + round(tail_seconds * 1_000_000))
        duration = end - pts
        frame = decode_image(encoded)
        pixel_digest = sha256(str(frame.shape).encode("ascii") + frame.tobytes())
        same_pixels = state.get("last_pixel_sha256") == pixel_digest
        state["last_pixel_sha256"] = pixel_digest
        state["stats"]["consecutive_equal_pixel_frames"] += int(same_pixels)
        for overlay, writer in zip((False, True), state["writers"]):
            writer.write(video_canvas(frame, row, overlay=overlay, duration=duration / 1_000_000,
                                      sample_hz=requested_hz), pts, duration)
        segment["frames"] += 1
        segment["presentation_duration_s"] = end / 1_000_000
        index.write(json.dumps({"camera": request["camera"], "sample_sequence": row["sequence"],
            "request_id": request["request_id"], "serial": request["serial"], "generation": request["generation"],
            "frame_id": request["frame_id"], "source_received_monotonic": stamp,
            "source_captured_at": request.get("captured_at"), "sampled_monotonic": row["sampled_monotonic"],
            "segment": segment["number"], "video_frame_index": segment["frames"] - 1,
            "video_pts_us": pts, "video_duration_us": duration, "terminal_hold": next_stamp is None,
            "consecutive_equal_pixels": same_pixels, "result_status": row["result_status"],
            "source_image": row["image"], "sampling_interval_s": row.get("_video_sampling_interval"),
            "numeric_source_id_gap": row.get("_video_source_id_gap")}, allow_nan=False) + "\n")

    try:
        with (output / "video_frames.jsonl").open("x", encoding="utf-8") as index:
            for row, encoded in iter_samples(session, max_file_bytes=max_file_bytes):
                request, camera = row["request"], row["request"]["camera"]
                stamp, sample_stamp = request["received_monotonic"], row["sampled_monotonic"]
                if camera not in states:
                    stats = {"samples": 0, "source_identity_duplicates": 0, "inserted_duplicate_frames": 0,
                        "consecutive_equal_pixel_frames": 0, "numeric_source_id_gap_sum": 0,
                        "numeric_source_id_comparable_pairs": 0, "sampling_gap_events": 0,
                        "estimated_missing_sample_slots": 0 if requested_hz else None,
                        "max_source_interval_s": None, "max_sampling_interval_s": None,
                        "matched_results": 0, "unavailable_results": 0, "error_results": 0, "segments": []}
                    report["per_camera"][camera] = stats
                    states[camera] = {"stats": stats, "first_source": stamp, "first_sample": sample_stamp,
                                      "identities": set()}
                state, stats = states[camera], states[camera]["stats"]
                identity = tuple(request[k] for k in ("serial", "generation", "frame_id"))
                if identity in state["identities"]:
                    stats["source_identity_duplicates"] += 1
                    raise ValueError("duplicate_source_identity_in_recording")
                state["identities"].add(identity)
                if "pending" in state:
                    previous, payload = state.pop("pending")
                    old = previous["request"]
                    source_delta = stamp - old["received_monotonic"]
                    sample_delta = sample_stamp - previous["sampled_monotonic"]
                    row["_video_sampling_interval"] = sample_delta
                    stats["max_source_interval_s"] = max(stats["max_source_interval_s"] or 0., source_delta)
                    stats["max_sampling_interval_s"] = max(stats["max_sampling_interval_s"] or 0., sample_delta)
                    if requested_hz and sample_delta > 1.5 / requested_hz:
                        stats["sampling_gap_events"] += 1
                        stats["estimated_missing_sample_slots"] += max(0, round(sample_delta * requested_hz) - 1)
                    if ((old["serial"], old["generation"]) == (request["serial"], request["generation"])
                            and old["frame_id"].isdecimal() and request["frame_id"].isdecimal()
                            and max(len(old["frame_id"]), len(request["frame_id"])) <= 20
                            and int(request["frame_id"]) > int(old["frame_id"])):
                        gap = int(request["frame_id"]) - int(old["frame_id"]) - 1
                        row["_video_source_id_gap"] = gap
                        stats["numeric_source_id_gap_sum"] += gap
                        stats["numeric_source_id_comparable_pairs"] += 1
                    emit(state, previous, payload, stamp, index)
                stats["samples"] += 1
                result = row["result"]
                stats["unavailable_results" if result is None else "error_results" if result["error"] else "matched_results"] += 1
                state.update(pending=(row, encoded), last_source=stamp, last_sample=sample_stamp)
            if sum(s["stats"]["samples"] for s in states.values()) != manifest["stats"]["saved"]:
                raise ValueError("manifest_saved_count_mismatch")
            for state in states.values():
                row, encoded = state.pop("pending")
                emit(state, row, encoded, None, index)
                stats = state["stats"]
                for prefix in ("source", "sample"):
                    span = state["last_" + prefix] - state["first_" + prefix]
                    name = "observed_source_sample_hz" if prefix == "source" else "observed_poll_sample_hz"
                    stats[name] = (stats["samples"] - 1) / span if span > 0 else None
        for writer in encoders:
            writer.close()
        for temporary, final in partials:
            temporary.rename(final)
            delivered.append(final)
        report["cameras_without_samples"] = [c for c in manifest["cameras"] if c not in states]
        report["status"] = "complete"
        atomic_json(output / "export.json", report)
    except BaseException as exc:
        for writer in encoders:
            try:
                writer.close()
            except Exception:
                pass
        for temporary, _ in partials:
            temporary.unlink(missing_ok=True)
        for path in delivered:
            path.unlink(missing_ok=True)
        report.update(status="failed", error=f"{type(exc).__name__}: {exc}")
        atomic_json(output / "export.json", report)
        raise
    return report


def manifest_for(directory):
    manifest = read_json(Path(directory) / "manifest.json")
    if (not manifest or manifest.get("schema") != "perception-field-recording"
            or manifest.get("version") != 1):
        raise ValueError("unsupported_recording_manifest")
    return manifest


def iter_samples(directory, *, max_file_bytes=64 * 1024**2, max_pixels=40_000_000):
    """Yield (metadata, encoded image) in observed order; verify before yielding.

    Original identities and timestamps remain unchanged. This iterator never
    calls publish() and can be used directly by offline evaluation consumers.
    cloud_metadata uses the recorder's shared bounded XYZ/optional-intensity
    archive validator; replay never synthesizes or rewrites measured samples.
    """
    directory = Path(directory).resolve(strict=True)
    manifest = manifest_for(directory)
    index = local_path(directory, manifest["index"])
    if not index.exists() and not manifest.get("stats", {}).get("saved", 0):
        return
    previous_sequence = 0
    previous_stamp = -1.
    seen = {}
    with index.open("rb") as stream:
        while True:
            line = stream.readline(1024 * 1024 + 1)
            if not line:
                break
            if len(line) > 1024 * 1024 or not line.endswith(b"\n"):
                raise ValueError("truncated_or_oversize_index_line")
            entry = json.loads(line)
            metadata = bounded_read(local_path(directory, entry["metadata"]), 8 * 1024**2)
            if sha256(metadata) != entry["sha256"]:
                raise ValueError("recorded_metadata_hash_mismatch")
            row = json.loads(metadata)
            if not row or row.get("sequence") != entry["sequence"] or row["sequence"] <= previous_sequence:
                raise ValueError("invalid_metadata_or_sequence")
            previous_sequence = row["sequence"]
            stamp = row["sampled_monotonic"]
            if type(stamp) not in (int, float) or not math.isfinite(stamp) or stamp < previous_stamp:
                raise ValueError("invalid_sample_timestamp")
            previous_stamp = stamp
            request = row["request"]
            validate_request(request, max_pixels=max_pixels)  # Offline clocks must NOT be aged against this boot.
            identity = tuple(request[k] for k in ("serial", "generation", "frame_id"))
            previous = seen.get(request["camera"])
            if previous and (identity == previous[0] or request["received_monotonic"] <= previous[1]):
                raise ValueError("duplicate_or_out_of_order_source_frame")
            seen[request["camera"]] = (identity, request["received_monotonic"])
            image = bounded_read(local_path(directory, row["image"]["path"]), max_file_bytes)
            if len(image) != row["image"]["bytes"] or sha256(image) != row["image"]["sha256"]:
                raise ValueError("recorded_image_hash_mismatch")
            validate_image(image, request, max_pixels)
            if row["result"] is not None and not result_matches(row["result"], request, max_pixels=max_pixels):
                raise ValueError("recorded_result_identity_mismatch")
            for cloud in row["clouds"]:
                payload = bounded_read(local_path(directory, cloud["path"]), max_file_bytes)
                if sha256(payload) != cloud["sha256"]:
                    raise ValueError("recorded_cloud_hash_mismatch")
                if cloud_metadata(payload, max_file_bytes) != cloud["metadata"]:
                    raise ValueError("recorded_cloud_metadata_mismatch")
            yield row, image


def decode_image(encoded):
    import numpy as np
    if encoded.startswith(NPY_MAGIC):
        width, height, offset = npy_frame_layout(encoded)
        return np.frombuffer(encoded, np.uint8, offset=offset).reshape(height, width, 3).copy()
    import cv2
    image = cv2.imdecode(np.frombuffer(encoded, np.uint8), cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
    if image is None:
        raise ValueError("recorded_image_decode_failed")
    return image


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session", required=True)
    parser.add_argument("--jsonl", action="store_true", help="Print verified per-frame metadata to stdout")
    parser.add_argument("--show", action="store_true", help="OpenCV sample viewer; Escape exits")
    parser.add_argument("--realtime", action="store_true", help="Pace by recorded sampling timestamps")
    parser.add_argument("--speed", type=positive, default=1.)
    parser.add_argument("--max-file-mib", type=positive, default=64.)
    parser.add_argument("--export-video", nargs="?", const="", metavar="NEW_DIRECTORY",
                        help="Offline per-camera original/overlay VFR MP4; default SESSION/videos")
    parser.add_argument("--tail-seconds", type=positive, default=.2,
                        help="Explicit last-frame display duration, not an observed source interval")
    args = parser.parse_args(argv)
    manifest = manifest_for(args.session)
    print(SAMPLING_NOTICE, file=sys.stderr)
    if args.export_video is not None:
        if args.show or args.jsonl or args.realtime or args.speed != 1.:
            parser.error("--export-video preserves source timing and cannot combine with --show/--jsonl/--realtime/--speed")
        report = export_videos(args.session, args.export_video or None, tail_seconds=args.tail_seconds,
                               max_file_bytes=int(args.max_file_mib * 1024**2))
        print(json.dumps({"status": report["status"], "sampling_notice": SAMPLING_NOTICE,
                          "per_camera": report["per_camera"]}, ensure_ascii=False))
        return 0
    counts, spans = Counter(), {}
    first_stamp = None
    started = time.monotonic()
    interrupted = False
    try:
        for row, encoded in iter_samples(args.session, max_file_bytes=int(args.max_file_mib * 1024**2)):
            stamp = row["sampled_monotonic"]
            if first_stamp is None:
                first_stamp = stamp
            if args.realtime or args.show:
                target = started + (stamp - first_stamp) / args.speed
                time.sleep(max(0., target - time.monotonic()))
            camera = row["request"]["camera"]
            counts[camera] += 1
            spans.setdefault(camera, [stamp, stamp])[1] = stamp
            if args.jsonl:
                print(json.dumps(row, ensure_ascii=False, allow_nan=False))
            if args.show:
                import cv2
                frame = decode_image(encoded)
                scale = min(1., 1280 / frame.shape[1])
                frame = cv2.resize(frame, (int(frame.shape[1] * scale), int(frame.shape[0] * scale)))
                cv2.putText(frame, f"SAMPLED RECORDING - NOT 30 FPS | {camera} | sample {row['sequence']}",
                            (12, 28), cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 255, 255), 2)
                cv2.imshow("Field samples", frame)
                if cv2.waitKey(1) == 27:
                    interrupted = True
                    break
    finally:
        if args.show:
            import cv2
            cv2.destroyAllWindows()
    summary = {"sampling_notice": SAMPLING_NOTICE, "recording_status": manifest["status"],
               "scenario": manifest["scenario"], "presence_verified": False,
               "verified_samples": dict(counts), "interrupted": interrupted,
               "observed_sample_hz": {c: (counts[c] - 1) / (b - a) if b > a else None
                                      for c, (a, b) in spans.items()},
               "recording_stats": manifest.get("stats", {}), "unobserved_source_frames": None}
    if not interrupted and manifest.get("status") == "complete":
        if sum(counts.values()) != manifest.get("stats", {}).get("saved", 0):
            raise ValueError("manifest_saved_count_mismatch")
    print(json.dumps(summary, ensure_ascii=False), file=sys.stderr if args.jsonl else sys.stdout)
    return 1 if manifest["status"] == "failed" else 0


if __name__ == "__main__":
    raise SystemExit(main())
