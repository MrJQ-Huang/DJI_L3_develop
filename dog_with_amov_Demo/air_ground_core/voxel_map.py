"""Sparse static map with per-source occupancy and transient foreground suppression."""

from __future__ import annotations

from dataclasses import dataclass
import math
import numpy as np

from .registration import static_mask

VEH_ONLY, CO_OBSERVED, UAV_BLIND_SPOT = 1, 2, 3
PALETTE = np.array([[0, 0, 0], [110, 148, 184], [124, 196, 216], [46, 229, 157]], dtype=np.uint8)
BIAS = 1 << 20
MASK = (1 << 21) - 1
_FIELDS = (
    ('keys', np.int64),
    ('bits', np.uint8),
    ('hits', np.uint8),
    ('seen', np.float64),
    ('intensity', np.float32),
)


def _delete_in_place(buf, n, del_idx):
    first = int(del_idx[0])
    if len(del_idx) <= 600:
        cuts = np.flatnonzero(del_idx[1:] != del_idx[:-1] + 1)
        starts = np.r_[del_idx[0], del_idx[cuts + 1]].tolist()
        ends = (np.r_[del_idx[cuts], del_idx[-1]] + 1).tolist()
        write = first
        for cur_end, next_start in zip(ends, starts[1:] + [n]):
            span = next_start - cur_end
            if span > 0:
                buf[write:write + span] = buf[cur_end:next_start]
                write += span
        return write
    rel = del_idx - first
    kept = np.delete(buf[first:n], rel)
    buf[first:first + len(kept)] = kept
    return first + len(kept)


def _insert_in_place(buf, n, ins_at, values):
    count = len(ins_at)
    first = int(ins_at[0])
    if first == n:
        buf[n:n + count] = values
        return n + count
    if count <= 600:
        cuts = np.flatnonzero(ins_at[1:] != ins_at[:-1])
        run_starts = np.r_[0, cuts + 1].tolist()
        run_ends = np.r_[cuts + 1, count].tolist()
        positions = ins_at[run_starts].tolist()
        is_scalar = np.ndim(values) == 0
        write_end = n + count
        read_end = n
        for pos, rs, re in zip(reversed(positions), reversed(run_starts), reversed(run_ends)):
            if read_end > pos:
                span = read_end - pos
                buf[write_end - span:write_end] = buf[pos:read_end]
                write_end -= span
                read_end = pos
            k = re - rs
            write_end -= k
            buf[write_end:write_end + k] = values if is_scalar else values[rs:re]
        return n + count
    rel = ins_at - first
    merged = np.insert(buf[first:n], rel, values)
    buf[first:n + count] = merged
    return n + count


@dataclass(frozen=True)
class MapSnapshot:
    points: np.ndarray
    classes: np.ndarray
    colors: np.ndarray
    foreground: np.ndarray
    revision: int


class DynamicAwareVoxelMap:
    def __init__(self, resolution=.05, capacity=600_000):
        self.resolution = resolution
        self.capacity = capacity
        self._cap = 0
        self._size = 0
        self._buf = {name: np.empty(0, dtype=dtype) for name, dtype in _FIELDS}
        self._sync_views()
        self.foreground = {source: np.empty((0, 4), dtype=np.float32) for source in ('vehicle', 'uav')}
        self.revision = 0
        self._static_revision = 0
        self._display_cache = None
        self._vehicle_index = None

    def _sync_views(self):
        n = self._size
        for name, _ in _FIELDS:
            setattr(self, name, self._buf[name][:n])

    def _ensure_capacity(self, needed):
        if needed <= self._cap:
            return
        new_cap = max(needed + 16_384, int(needed * 1.15))
        n = self._size
        for name, dtype in _FIELDS:
            grown = np.empty(new_cap, dtype=dtype)
            if n:
                grown[:n] = self._buf[name][:n]
            self._buf[name] = grown
        self._cap = new_cap
        self._sync_views()

    def _replace_all(self, arrays):
        n = len(arrays['keys'])
        self._cap = max(n + 16_384, self._cap)
        for name, dtype in _FIELDS:
            if len(self._buf[name]) < self._cap:
                self._buf[name] = np.empty(self._cap, dtype=dtype)
            if n:
                self._buf[name][:n] = arrays[name]
        self._size = n
        self._sync_views()

    def _keys(self, points):
        xyz = np.floor(points[:, :3] / self.resolution).astype(np.int64)
        if np.any(xyz < -BIAS) or np.any(xyz >= BIAS):
            raise ValueError('体素坐标超出索引范围')
        x, y, z = (xyz + BIAS).T
        return (x << 42) | (y << 21) | z

    def _centers(self, key):
        return ((np.column_stack((key >> 42, (key >> 21) & MASK, key & MASK)) - BIAS + .5)
                * self.resolution).astype(np.float32)

    def set_foreground(self, points, source, boxes=()):
        if points is None:
            if len(self.foreground[source]):
                self.foreground[source] = self.foreground[source][:0]
                self.revision += 1
            return
        mask = np.isfinite(points[:, :3]).all(axis=1) & ~static_mask(points, boxes)
        self._foreground(points[mask], source)
        self.revision += 1

    def _foreground(self, points, source):
        values = points[::max(1, (len(points) + 19_999) // 20_000)]
        if values.shape[1] == 3:
            values = np.column_stack((values, np.zeros(len(values), np.float32)))
        self.foreground[source] = values.astype(np.float32, copy=False)

    def _clear_dynamic(self, boxes):
        for box in boxes:
            center = np.asarray(box[:3])
            half = np.asarray(box[3:6]) / 2 + .20
            sine, cosine = abs(math.sin(box[6])), abs(math.cos(box[6]))
            extent = np.array((cosine * half[0] + sine * half[1], sine * half[0] + cosine * half[1], half[2]))
            low = np.floor((center - extent) / self.resolution).astype(np.int64) + BIAS
            high = np.floor((center + extent) / self.resolution).astype(np.int64) + BIAS
            if np.any(high < 0) or np.any(low > MASK):
                continue
            low, high = np.maximum(low, 0), np.minimum(high, MASK)
            start = self.keys.searchsorted(low[0] << 42)
            end = self.keys.searchsorted((high[0] << 42) | ((1 << 42) - 1), side='right')
            slab = self.keys[start:end]
            y, z = (slab >> 21) & MASK, slab & MASK
            inside = (low[1] <= y) & (y <= high[1]) & (low[2] <= z) & (z <= high[2])
            candidates = start + np.flatnonzero(inside & ((self.bits[start:end] & 2 != 0) |
                                                         (self.hits[start:end] != 0)))
            if not len(candidates):
                continue
            affected = candidates[~static_mask(self._centers(self.keys[candidates]), (box,))]
            self.bits[affected] &= 1
            self.hits[affected] = 0

    def _locate_or_insert(self, key):
        n = self._size
        if not n:
            m = len(key)
            self._ensure_capacity(m)
            self._buf['keys'][:m] = key
            for name in ('bits', 'hits', 'seen', 'intensity'):
                self._buf[name][:m] = 0
            self._size = m
            self._sync_views()
            return np.arange(m)
        raw_locations = self.keys.searchsorted(key)
        insert = (raw_locations == n) | (self.keys[np.minimum(raw_locations, n - 1)] != key)
        count = int(np.count_nonzero(insert))
        if not count:
            return raw_locations
        self._ensure_capacity(n + count)
        ins_at = raw_locations[insert]
        ins_keys = key[insert]
        _insert_in_place(self._buf['keys'], n, ins_at, ins_keys)
        for name in ('bits', 'hits', 'seen', 'intensity'):
            _insert_in_place(self._buf[name], n, ins_at, 0)
        self._size = n + count
        self._sync_views()
        return raw_locations + np.cumsum(insert) - insert

    def ingest(self, points, source, when, boxes=()):
        if source not in ('vehicle', 'uav'):
            raise ValueError('Unknown map source')
        valid = np.isfinite(points[:, :3]).all(axis=1)
        if boxes:
            stationary = valid.copy()
            if np.any(valid):
                stationary[valid] = static_mask(points[valid], boxes)
        else:
            stationary = valid
        foreground_mask = valid & ~stationary
        self._foreground(points[foreground_mask], source)
        xyz = points[stationary]
        if boxes and self._size:
            self._clear_dynamic(boxes)
        input_keys = self._keys(xyz)
        key, idx = np.unique(input_keys, return_index=True)
        if source == 'uav' and self._vehicle_index is not None and len(key):
            vehicle_keys = self._vehicle_index
            n_veh = len(vehicle_keys)
            if n_veh:
                pos = np.minimum(vehicle_keys.searchsorted(key), n_veh - 1)
                matched = vehicle_keys[pos] == key
                unresolved = np.flatnonzero(~matched)
                for step in (1 << 42, -(1 << 42), 1 << 21, -(1 << 21), 1, -1):
                    if not len(unresolved):
                        break
                    shifted = key[unresolved] + step
                    s_pos = np.minimum(vehicle_keys.searchsorted(shifted), n_veh - 1)
                    hit = vehicle_keys[s_pos] == shifted
                    if np.any(hit):
                        key[unresolved[hit]] = shifted[hit]
                        unresolved = unresolved[~hit]
                if len(unresolved) < len(key) - np.count_nonzero(matched):
                    key, sub_idx = np.unique(key, return_index=True)
                    idx = idx[sub_idx]
        new = self._locate_or_insert(key)
        bits, hits, seen = self.bits, self.hits, self.seen
        if source == 'vehicle':
            bits[new] |= 1
        else:
            elapsed = when - seen[new]
            hits[new[(hits[new] < 3) & (elapsed > .8)]] = 0
            count = new[(elapsed > .025) | (hits[new] == 0)]
            hits[count] = np.minimum(hits[count], 249) + 1
            bits[new[hits[new] >= 3]] |= 2
        seen[new] = when
        if xyz.shape[1] > 3:
            self.intensity[new] = xyz[idx, 3]
        n = self._size
        if n < 8_192 or n > self.capacity or (self.revision & 15) == 15:
            transient = np.flatnonzero(bits == 0)
            expired = transient[(hits[transient] == 0) | (when - seen[transient] > .8)]
        else:
            expired = ()
        should_compact = len(expired) and (n < 8_192 or len(expired) >= 12_000 or n > self.capacity)
        if should_compact and n - len(expired) <= self.capacity:
            exp_first = int(expired[0])
            new_n = n - len(expired)
            if len(expired) == n - exp_first:
                self._size = new_n
                self._sync_views()
            else:
                for name, _ in _FIELDS:
                    _delete_in_place(self._buf[name], n, expired)
                self._size = new_n
                self._sync_views()
        elif should_compact or n > self.capacity:
            keep = np.ones(n, dtype=bool)
            keep[expired] = False
            if np.count_nonzero(keep) > self.capacity:
                indices = np.flatnonzero(keep)
                priority = seen[indices] + (bits[indices] & 1 != 0) * 1e12
                keep = np.sort(indices[np.argpartition(priority, -self.capacity)[-self.capacity:]])
            self._replace_all({name: getattr(self, name)[keep] for name, _ in _FIELDS})
        if source == 'vehicle' and self._size:
            self._vehicle_index = self.keys[(self.bits & 1) != 0].copy()
        self.revision += 1
        self._static_revision += 1

    def snapshot(self, ceiling=None, show_vehicle=True):
        signature = self._static_revision, ceiling, bool(show_vehicle)
        if self._display_cache is None or self._display_cache[0] != signature:
            effective = self.bits if show_vehicle else (self.bits & 2)
            include = effective != 0
            points = self._centers(self.keys[include])
            bits = effective[include]
            classes = np.array([0, VEH_ONLY, UAV_BLIND_SPOT, CO_OBSERVED], np.uint8)[bits]
            points = np.column_stack((points, self.intensity[include])).astype(np.float32, copy=False)
            if ceiling is not None:
                mask = points[:, 2] <= ceiling
                points, classes = points[mask], classes[mask]
            colors = PALETTE[classes]
            self._display_cache = signature, points, classes, colors
        _, points, classes, colors = self._display_cache
        fg_sources = tuple(self.foreground.values()) if show_vehicle else (self.foreground['uav'],)
        foreground = np.concatenate(fg_sources) if fg_sources else np.empty((0, 4), dtype=np.float32)
        for value in (points, classes, colors, foreground):
            value.setflags(write=False)
        return MapSnapshot(points, classes, colors, foreground, self.revision)

    def clear_uav(self):
        self.set_foreground(None, 'uav')
        keep = (self.bits & 1) != 0
        kept = {
            'keys': self.keys[keep],
            'bits': np.ones(int(np.count_nonzero(keep)), dtype=np.uint8),
            'hits': np.zeros(int(np.count_nonzero(keep)), dtype=np.uint8),
            'seen': self.seen[keep],
            'intensity': self.intensity[keep],
        }
        self._replace_all(kept)
        self.revision += 1
        self._static_revision += 1
