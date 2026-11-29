"""Bounded, class-aware IoU association. IDs are local to (camera, generation).

This intentionally simple tracker does not promise re-identification after occlusion.
Only the current generation of each camera is retained.
"""
from dataclasses import dataclass, field
import math
import time


def iou(a, b):
    width = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    height = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    intersection = width * height
    union = ((a[2] - a[0]) * (a[3] - a[1])
             + (b[2] - b[0]) * (b[3] - b[1]) - intersection)
    return intersection / union if union > 0 else 0.0


@dataclass
class _State:
    generation: str
    next_id: int = 1
    tracks: dict = field(default_factory=dict)
    last_timestamp: float | None = None
    last_frame_index: int | None = None


class CameraTracker:
    def __init__(self, iou_threshold=0.3, max_missed=15, max_tracks=300, max_age_s=2.0):
        if (not 0 < iou_threshold <= 1 or max_missed < 0 or max_tracks < 1
                or not math.isfinite(max_age_s) or max_age_s <= 0):
            raise ValueError("Invalid tracker limits")
        self.iou_threshold = float(iou_threshold)
        self.max_missed = int(max_missed)
        self.max_tracks = int(max_tracks)
        self.max_age_s = float(max_age_s)
        self._states = {}

    def reset(self, camera=None):
        if camera is None:
            self._states.clear()
        else:
            self._states.pop(camera, None)

    def update(self, detections, camera, generation, *, timestamp=None, frame_index=None):
        """Expire tracks by source time AND skipped source frames, before matching.

        A timeout never recycles IDs inside a generation. Numeric frame counters
        must increase; callers must change generation after a source restart.
        """
        if camera not in {f"cam{i}" for i in range(1, 11)} or not generation:
            raise ValueError("Expected cam1..cam10 and nonempty generation")
        state = self._states.get(camera)
        if state is None or state.generation != generation:
            state = self._states[camera] = _State(generation)
        timestamp = time.monotonic() if timestamp is None else float(timestamp)
        if not math.isfinite(timestamp) or timestamp < 0:
            raise ValueError("Invalid tracking timestamp")
        if state.last_timestamp is not None and timestamp < state.last_timestamp:
            raise ValueError("Tracking timestamps must not regress")
        if frame_index is not None and (type(frame_index) is not int or frame_index < 0):
            raise ValueError("Invalid source frame counter")
        skipped = 0
        if frame_index is not None and state.last_frame_index is not None:
            if frame_index <= state.last_frame_index:
                raise ValueError("Source frame counter must increase or generation must change")
            skipped = frame_index - state.last_frame_index - 1
        for track_id in list(state.tracks):
            track = state.tracks[track_id]
            track["missed"] += skipped
            if track["missed"] > self.max_missed or timestamp - track["last_seen"] > self.max_age_s:
                del state.tracks[track_id]
        state.last_timestamp = timestamp
        state.last_frame_index = frame_index
        output = [dict(d, track_id=None) for d in detections]
        # Highest overlap first; tie breaks make association reproducible.
        candidates = []
        for index, detection in enumerate(output[:self.max_tracks]):
            for track_id, track in state.tracks.items():
                if track["class_id"] == detection["class_id"]:
                    overlap = iou(track["bbox"], detection["bbox_xyxy"])
                    if overlap >= self.iou_threshold:
                        candidates.append((-overlap, track_id, index))
        used_tracks, used_detections = set(), set()
        for _, track_id, index in sorted(candidates):
            if track_id not in used_tracks and index not in used_detections:
                output[index]["track_id"] = track_id
                used_tracks.add(track_id)
                used_detections.add(index)
        for track_id in list(state.tracks):
            state.tracks[track_id]["missed"] += 1
            if state.tracks[track_id]["missed"] > self.max_missed and track_id not in used_tracks:
                del state.tracks[track_id]
        for detection in output[:self.max_tracks]:
            track_id = detection["track_id"]
            if track_id is None:
                if len(state.tracks) >= self.max_tracks:
                    # Prefer evicting a missed track over losing a current detection.
                    missed = [t for t in state.tracks if t not in used_tracks]
                    if not missed:
                        continue
                    del state.tracks[max(missed, key=lambda t: state.tracks[t]["missed"])]
                track_id = state.next_id
                state.next_id += 1
                detection["track_id"] = track_id
            used_tracks.add(track_id)
            state.tracks[track_id] = dict(bbox=list(detection["bbox_xyxy"]),
                                           class_id=detection["class_id"], missed=0, last_seen=timestamp)
        return output
