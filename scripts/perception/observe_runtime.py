#!/usr/bin/env python3
"""Observe an existing runtime using JSON metadata only (Python stdlib only).

Example: python3 scripts/perception/observe_runtime.py --duration 60 > observation.json
Exit 0 means every selected camera supplied fresh, error-free results and the
final heartbeat was healthy; 2 means incomplete/idle/degraded evidence. This is
not a performance acceptance threshold. No images, SDK, locks or worker control.
"""
import argparse
from collections import Counter, OrderedDict, deque
import json
import math
import os
from pathlib import Path
import random
import stat
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
CAMERAS = tuple(f"cam{i}" for i in range(1, 11))
TIMINGS = ("queue_ms", "frame_read_ms", "model_ms", "inference_ms", "fusion_ms",
           "batch_ms", "batch_size")
COUNTERS = ("processed", "published", "dropped", "errors", "batches",
            "batch_count", "batch_errors", "fusion_errors")
IDENTITY = ("request_id", "camera", "serial", "generation", "frame_id",
            "received_monotonic", "width", "height")


def finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def read_metadata(path, limit):
    """Pin a regular JSON inode without flock, creating files or following links."""
    try:
        fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK | os.O_NOFOLLOW)
        with os.fdopen(fd, "rb") as stream:
            info = os.fstat(stream.fileno())
            if not stat.S_ISREG(info.st_mode) or info.st_size > limit:
                return None, "non_regular_or_oversize"
            data = stream.read(limit + 1)
        if len(data) > limit:
            return None, "oversize"
        value = json.loads(data)
        return (value, None) if isinstance(value, dict) else (None, "not_object")
    except FileNotFoundError:
        return None, "missing"
    except (OSError, ValueError, UnicodeError, RecursionError):
        return None, "unreadable_or_invalid_json"


class Distribution:
    """Bounded uniform reservoir; count, mean and extrema use all observations."""
    def __init__(self, capacity):
        self.capacity = capacity
        self.values = []
        self.count = 0
        self.total = 0.
        self.minimum = self.maximum = None
        self.random = random.Random(0)

    def add(self, value):
        if not finite(value) or value < 0:
            return
        self.count += 1
        self.total += value
        self.minimum = value if self.minimum is None else min(self.minimum, value)
        self.maximum = value if self.maximum is None else max(self.maximum, value)
        if len(self.values) < self.capacity:
            self.values.append(value)
        else:
            index = self.random.randrange(self.count)
            if index < self.capacity:
                self.values[index] = value

    def report(self):
        ordered = sorted(self.values)
        return dict(count=self.count, sample_count=len(ordered),
                    quantiles_exact=self.count <= self.capacity,
                    p50=ordered[math.ceil(len(ordered) * .50) - 1] if ordered else None,
                    p95=ordered[math.ceil(len(ordered) * .95) - 1] if ordered else None,
                    mean=self.total / self.count if self.count else None,
                    min=self.minimum, max=self.maximum)


class Distinct:
    """Bounded identities plus an eviction watermark for monotonic exchanges."""
    def __init__(self, capacity):
        self.capacity = capacity
        self.seen = OrderedDict()
        self.floor = -math.inf

    def add(self, identity, stamp):
        if identity in self.seen or stamp <= self.floor:
            return False
        self.seen[identity] = stamp
        if len(self.seen) > self.capacity:
            _, evicted = self.seen.popitem(last=False)
            self.floor = max(self.floor, evicted)
        return True


def identity(document, camera, now, result=False):
    if (not document or document.get("camera") != camera or document.get("version") != 1 or
            document.get("clock_domain", "host_monotonic") != "host_monotonic" or
            any(type(document.get(k)) is not int or document[k] <= 0 for k in ("width", "height"))):
        return None
    fields = ("request_id", "serial", "generation", "frame_id")
    if any(not isinstance(document.get(k), str) or not 0 < len(document[k]) <= 256 for k in fields):
        return None
    received = document.get("received_monotonic")
    if not finite(received) or not 0 <= received <= now:
        return None
    if result:
        completed = document.get("completed_monotonic")
        if (not finite(completed) or not received <= completed <= now or
                "error" not in document or document["error"] is not None and
                not isinstance(document["error"], str)):
            return None
    return tuple(document[k] for k in ("serial", "generation", "request_id"))


class Observer:
    def __init__(self, runtime, *, cameras=CAMERAS, max_age_s=1., health_age_s=8.,
                 max_rows=200, sample_capacity=2048, max_json_bytes=8 * 1024**2,
                 health_counters=COUNTERS):
        self.runtime = Path(runtime).expanduser().resolve()
        self.cameras = tuple(cameras)
        self.max_age_s, self.health_age_s = max_age_s, health_age_s
        self.max_json_bytes = max_json_bytes
        self.rows = deque(maxlen=max_rows)
        self.row_count = 0
        self.started = None
        self.polls = 0
        self.io = Counter()
        self.cache = {}
        self.metadata_reads = self.cache_hits = 0
        self.counts = {c: Counter() for c in cameras}
        self.seen = {c: {kind: Distinct(max(4096, sample_capacity))
                         for kind in ("request", "result")} for c in cameras}
        names = TIMINGS + ("source_to_completed_ms", "result_age_at_observation_ms",
                           "expired_result_age_ms", "request_age_poll_ms", "expired_request_age_poll_ms")
        self.metrics = {c: {name: Distribution(sample_capacity) for name in names} for c in cameras}
        self.last_input = dict.fromkeys(cameras)
        self.baseline = {c: {} for c in cameras}
        self.health_counters = tuple(dict.fromkeys(health_counters))
        self.health_first = self.health_last = self.health_previous = None
        self.health_increments = Counter()
        self.counter_resets = Counter()
        self.worker_changes = 0
        self.health_fresh_polls = 0
        self.health_missing_polls = 0

    def read(self, path):
        # Exchange documents are atomically replaced. Cache only small scalar
        # metadata; never retain detections/point lists from a result document.
        try:
            info = path.stat(follow_symlinks=False)
            signature = (info.st_dev, info.st_ino, info.st_mtime_ns, info.st_size)
        except OSError:
            signature = None
        cached = self.cache.get(path)
        if signature is not None and cached and cached[0] == signature:
            self.cache_hits += 1
            return cached[1]
        self.metadata_reads += 1
        value, error = read_metadata(path, self.max_json_bytes)
        if error:
            self.io[error] += 1
            self.cache.pop(path, None)
        elif value is not None:
            fields = (self.health_counters + ("pid", "state", "updated_monotonic", "last_error", "last_fusion_error")
                      if path.name == "health.json" else
                      IDENTITY + TIMINGS + ("version", "clock_domain", "completed_monotonic", "error", "fusion_error"))
            value = {k: value[k][:257] if isinstance(value[k], str) else value[k]
                     for k in fields if k in value and
                     (value[k] is None or type(value[k]) in (str, int, float, bool))}
            self.cache[path] = (signature, value)
        return value

    def health(self, value, now):
        stamp = value.get("updated_monotonic") if value else None
        if not finite(stamp) or not 0 <= stamp <= now:
            self.health_missing_polls += 1
            self.health_last = None
            return
        counters = {k: value[k] for k in self.health_counters
                    if type(value.get(k)) is int and value[k] >= 0}
        current = dict(pid=value.get("pid") if type(value.get("pid")) is int else None,
                       state=str(value.get("state", ""))[:80],
                       updated_monotonic=stamp, counters=counters,
                       last_error=str(value.get("last_error") or "")[:256],
                       last_fusion_error=str(value.get("last_fusion_error") or "")[:256])
        if self.health_first is None:
            self.health_first = current
        previous = self.health_previous
        if previous:
            changed = current["pid"] != previous["pid"] or stamp < previous["updated_monotonic"]
            self.worker_changes += int(changed)
            for key, number in counters.items():
                before = previous["counters"].get(key)
                if before is not None:
                    if changed or number < before:
                        self.counter_resets[key] += 1
                    else:
                        self.health_increments[key] += number - before
        self.health_previous = self.health_last = current
        if now - stamp <= self.health_age_s and current["state"] in ("running", "inferencing", "degraded"):
            self.health_fresh_polls += 1

    def poll(self, now, *, clock=None):
        baseline = self.started is None
        if baseline:
            self.started = now
        self.polls += 1
        health = self.read(self.runtime / "health.json")
        self.health(health, clock() if clock else now)
        for camera in self.cameras:
            counts, metrics = self.counts[camera], self.metrics[camera]
            request = self.read(self.runtime / "requests" / f"{camera}.json")
            result = self.read(self.runtime / "results" / f"{camera}.json")
            now = clock() if clock else now  # File reads can cross a producer's timestamp.
            request_key = identity(request, camera, now)
            result_key = identity(result, camera, now, result=True)
            if request_key:
                age_ms = (now - request["received_monotonic"]) * 1000
                metrics["request_age_poll_ms"].add(age_ms)
                if age_ms > self.max_age_s * 1000:
                    counts["expired_request_polls"] += 1
                    metrics["expired_request_age_poll_ms"].add(age_ms)
                if self.seen[camera]["request"].add(request_key, request["received_monotonic"]):
                    self.last_input[camera] = now
                    if not baseline:
                        counts["distinct_new_requests"] += 1
            elif request is not None:
                counts["invalid_request_polls"] += 1
            if baseline:
                self.baseline[camera] = dict(request_present=bool(request_key), result_present=bool(result_key),
                    pending_request=bool(request_key and request_key != result_key and
                                         now - request["received_monotonic"] <= self.max_age_s))
            if result_key is None:
                if result is not None:
                    counts["invalid_result_polls"] += 1
                continue
            completed = result["completed_monotonic"]
            if not self.seen[camera]["result"].add(result_key, completed):
                continue
            if baseline or completed < self.started:
                counts["preexisting_results_excluded"] += 1
                continue
            counts["distinct_results"] += 1
            received = result["received_monotonic"]
            age_ms = (now - received) * 1000
            expired = age_ms > self.max_age_s * 1000
            metrics["result_age_at_observation_ms"].add(age_ms)
            if expired:
                counts["expired_results"] += 1
                metrics["expired_result_age_ms"].add(age_ms)
            if result["error"] is not None:
                counts["error_results"] += 1
            else:
                counts["successful_results"] += 1
                counts["fresh_successful_results"] += int(not expired)
                metrics["source_to_completed_ms"].add((completed - received) * 1000)
                for name in TIMINGS:
                    metrics[name].add(result.get(name))
            if result.get("fusion_error"):
                counts["fusion_error_results"] += 1
            matched = (all(result.get(k) == request.get(k) for k in IDENTITY)
                       if request_key else None)
            counts["matches_current_request"] += int(matched is True)
            counts["superseded_or_unmatched_results"] += int(matched is not True)
            self.row_count += 1
            self.rows.append(dict(camera=camera, request_id=result["request_id"],
                serial=result["serial"], generation=result["generation"], frame_id=result["frame_id"],
                observed_monotonic=now, received_monotonic=received, completed_monotonic=completed,
                source_to_completed_ms=(completed - received) * 1000, age_ms=age_ms,
                expired=expired, matches_current_request=matched,
                error=str(result["error"])[:256] if result["error"] is not None else None,
                fusion_error=str(result.get("fusion_error") or "")[:256],
                **{k: result[k] for k in TIMINGS if finite(result.get(k)) and result[k] >= 0}))

    def report(self, ended, *, interrupted=False):
        duration = max(0., ended - self.started)
        cameras = {}
        for camera in self.cameras:
            counts = self.counts[camera]
            status = ("observed" if counts["fresh_successful_results"] else
                      "expired_results_only" if counts["successful_results"] else
                      "error_results_only" if counts["distinct_results"] else
                      "input_without_results" if counts["distinct_new_requests"] else
                      "pending_without_results" if self.baseline[camera].get("pending_request") else
                      "idle_no_new_input")
            count_keys = ("distinct_new_requests", "distinct_results", "successful_results", "fresh_successful_results",
                          "error_results", "fusion_error_results", "expired_results", "expired_request_polls",
                          "invalid_request_polls", "invalid_result_polls", "preexisting_results_excluded",
                          "matches_current_request", "superseded_or_unmatched_results")
            cameras[camera] = dict(status=status, counts={k: counts[k] for k in count_keys}, baseline=self.baseline[camera],
                distinct_request_fps=counts["distinct_new_requests"] / duration if duration else 0.,
                distinct_result_fps=counts["distinct_results"] / duration if duration else 0.,
                successful_result_fps=counts["successful_results"] / duration if duration else 0.,
                fresh_result_fps=counts["fresh_successful_results"] / duration if duration else 0.,
                seconds_since_last_observed_input=(ended - self.last_input[camera]
                    if self.last_input[camera] is not None else None),
                metrics={k: v.report() for k, v in self.metrics[camera].items()})
        last = self.health_last
        health_age = ended - last["updated_monotonic"] if last else None
        healthy = bool(last and 0 <= health_age <= self.health_age_s and
                       last["state"] in ("running", "inferencing", "degraded"))
        observed = [c for c in cameras.values() if c["status"] == "observed"]
        errors = any(c["error_results"] or c["fusion_error_results"] or
                     c["invalid_request_polls"] or c["invalid_result_polls"] for c in self.counts.values())
        errors = errors or any(count for key, count in self.io.items() if key != "missing")
        valid = (len(observed) == len(cameras) and healthy and not errors and not interrupted
                 and not self.worker_changes and not any(self.counter_resets.values())
                 and not last["last_error"] and not last["last_fusion_error"])
        status = ("interrupted" if interrupted else "observed" if valid else
                  "degraded" if errors or any(c["distinct_results"] for c in self.counts.values()) else
                  "input_without_results" if any(c["status"] in ("input_without_results", "pending_without_results")
                                                 for c in cameras.values()) else
                  "idle_no_new_input" if healthy else "no_valid_data")
        deltas = {}
        for key in self.health_counters:
            start = self.health_first["counters"].get(key) if self.health_first else None
            end = last["counters"].get(key) if last else None
            deltas[key] = dict(start=start, end=end,
                delta=end - start if start is not None and end is not None and
                    not self.counter_resets[key] and not self.worker_changes else None,
                observed_increments=self.health_increments[key], resets=self.counter_resets[key])
        return dict(schema="perception-runtime-observation", version=1, runtime=str(self.runtime),
            status=status, measurement_valid=valid, performance_pass=None,
            duration_s=duration, started_monotonic=self.started, ended_monotonic=ended,
            mean_poll_interval_s=duration / (self.polls - 1) if self.polls > 1 else None,
            polls=self.polls, max_age_s=self.max_age_s, cameras=cameras,
            aggregate_distinct_result_fps=sum(c["distinct_result_fps"] for c in cameras.values()),
            health=dict(first=self.health_first, last=last, final_age_s=health_age,
                        fresh_polls=self.health_fresh_polls, missing_or_invalid_polls=self.health_missing_polls,
                        worker_changes=self.worker_changes, counters=deltas),
            io_counts=dict(self.io), metadata_reads=self.metadata_reads, metadata_cache_hits=self.cache_hits,
            rows=list(self.rows), rows_total=self.row_count,
            rows_omitted=self.row_count - len(self.rows),
            notes=["Read-only JSON metadata; no image, SDK, GPU, lock or service access.",
                   "Unchanged metadata is cached by inode/mtime/size, relying on atomic exchange publication.",
                   "Distinct result FPS is an observed lower bound: latest-slot polling can miss replacements.",
                   "Baseline results and pre-window completions are excluded; health timing is not a final result.",
                   "Results may already be superseded by a new request; matching is diagnostic, not a count gate.",
                   "Timings describe successful final results, including async fusion completion; absent fields stay null.",
                   "batch_ms is per-result batch context, not additive GPU time across cameras.",
                   "Quantiles use nearest-rank uniform reservoir samples; counts/means/extrema cover all observations.",
                   "Request age metrics are poll-weighted and can include a completed request left in its slot.",
                   "Health counter deltas span observed heartbeat timestamps, not exact observation boundaries.",
                   "After counter reset, observed_increments excludes the unknown restart boundary."])


def observe(observer, duration, interval, *, clock=time.monotonic, sleep=time.sleep):
    started = clock()
    observer.poll(started, clock=clock)
    interrupted = False
    try:
        while clock() < started + duration:
            sleep(min(interval, max(0., started + duration - clock())))
            observer.poll(clock(), clock=clock)
    except KeyboardInterrupt:
        interrupted = True
    return observer.report(clock(), interrupted=interrupted)


def positive(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("must be positive and finite")
    return number


def bounded_int(value):
    number = int(value)
    if not 0 <= number <= 100000:
        raise argparse.ArgumentTypeError("must be between 0 and 100000")
    return number


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runtime-dir", default=os.environ.get("PERCEPTION_RUNTIME", str(ROOT / "data/perception/runtime")))
    parser.add_argument("--duration", type=positive, default=60., help="Observation seconds (default 60)")
    parser.add_argument("--poll-interval", type=positive, default=.01, help="Seconds between metadata polls")
    parser.add_argument("--max-age-s", type=positive, default=1., help="GUI source-age budget")
    parser.add_argument("--health-age-s", type=positive, default=8.)
    parser.add_argument("--cameras", nargs="+", choices=CAMERAS, default=list(CAMERAS))
    parser.add_argument("--max-rows", type=bounded_int, default=200, help="Retain last N result summaries; 0 omits rows")
    parser.add_argument("--sample-capacity", type=bounded_int, default=2048)
    parser.add_argument("--max-json-mib", type=positive, default=8.)
    parser.add_argument("--health-counter", action="append", default=[], help="Additional top-level monotonic counter")
    parser.add_argument("--output", type=Path, help="New JSON file outside runtime; default stdout")
    args = parser.parse_args(argv)
    if (args.sample_capacity < 1 or args.max_json_mib > 64 or len(args.health_counter) > 32
            or any(not name or len(name) > 128 for name in args.health_counter)):
        parser.error("sample-capacity must be >=1, max-json-mib <=64, at most 32 extra counters")
    runtime = Path(args.runtime_dir).expanduser().resolve()
    output = args.output.expanduser().resolve() if args.output else None
    if output and (output.is_relative_to(runtime) or output.exists() or not output.parent.is_dir()):
        parser.error("output must be a new file outside runtime in an existing directory")
    observer = Observer(runtime, cameras=tuple(dict.fromkeys(args.cameras)), max_age_s=args.max_age_s,
        health_age_s=args.health_age_s, max_rows=args.max_rows, sample_capacity=args.sample_capacity,
        max_json_bytes=int(args.max_json_mib * 1024**2), health_counters=COUNTERS + tuple(args.health_counter))
    report = observe(observer, args.duration, args.poll_interval)
    report.update(requested_duration_s=args.duration, requested_poll_interval_s=args.poll_interval)
    encoded = json.dumps(report, ensure_ascii=False, allow_nan=False, indent=2) + "\n"
    if output:
        with output.open("x", encoding="utf-8") as stream:
            stream.write(encoded)
    else:
        sys.stdout.write(encoded)
    return 0 if report["measurement_valid"] else 2


if __name__ == "__main__":
    sys.exit(main())
