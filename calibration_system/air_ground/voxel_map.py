"""Sparse static map with per-source occupancy and transient foreground suppression."""

from dataclasses import dataclass
import numpy as np
from scipy.spatial import cKDTree

from .registration import static_mask

VEH_ONLY, CO_OBSERVED, UAV_BLIND_SPOT = 1, 2, 3
PALETTE = np.array([[0, 0, 0], [110, 148, 184], [124, 196, 216], [46, 229, 157]], dtype=np.uint8)
BIAS = 1 << 20
MASK = (1 << 21) - 1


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
        self.keys = np.empty(0, dtype=np.int64)
        self.bits = np.empty(0, dtype=np.uint8)
        self.hits = np.empty(0, dtype=np.uint8)
        self.seen = np.empty(0)
        self.intensity = np.empty(0, dtype=np.float32)
        self.foreground = {source: np.empty((0, 4), dtype=np.float32) for source in ('vehicle', 'uav')}
        self.revision = 0
        self._static_revision = 0
        self._display_cache = None
        self._vehicle_index = None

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

    def ingest(self, points, source, when, boxes=()):
        valid = np.isfinite(points[:, :3]).all(axis=1)
        foreground_mask = valid & ~static_mask(points, boxes)
        self._foreground(points[foreground_mask], source)
        xyz = points[valid & ~foreground_mask]
        if boxes and len(self.keys):
            centers = self._centers(self.keys)
            affected = ~static_mask(centers, boxes)
            self.bits[affected] &= 1
            self.hits[affected] = 0
        input_keys = self._keys(xyz)
        if source == 'uav' and self._vehicle_index is not None and len(input_keys):
            vehicle_keys, tree = self._vehicle_index
            distance, index = tree.query(self._centers(input_keys), distance_upper_bound=self.resolution * 1.1)
            match = np.isfinite(distance)
            input_keys[match] = vehicle_keys[index[match]]
        key, idx = np.unique(input_keys, return_index=True)
        merged = np.union1d(self.keys, key)
        old = np.searchsorted(merged, self.keys)
        new = np.searchsorted(merged, key)
        n = len(merged)
        bits, hits = np.zeros(n, dtype=np.uint8), np.zeros(n, dtype=np.uint8)
        seen, intensities = np.zeros(n), np.zeros(n, dtype=np.float32)
        bits[old], hits[old], seen[old], intensities[old] = self.bits, self.hits, self.seen, self.intensity
        if source == 'vehicle':
            bits[new] |= 1
        elif source == 'uav':
            count = new[(seen[new] < when - .025) | (hits[new] == 0)]
            hits[count] = np.minimum(hits[count], 249) + 1
            bits[new[hits[new] >= 3]] |= 2
        else:
            raise ValueError('Unknown map source')
        seen[new] = when
        if xyz.shape[1] > 3:
            intensities[new] = xyz[idx, 3]
        keep = np.flatnonzero((bits != 0) | ((hits > 0) & (when - seen <= .8)))
        if len(keep) > self.capacity:
            priority = seen[keep] + (bits[keep] & 1 != 0) * 1e12
            keep = np.sort(keep[np.argpartition(priority, -self.capacity)[-self.capacity:]])
        self.keys, self.bits, self.hits, self.seen, self.intensity = (value[keep] for value in
                                                                     (merged, bits, hits, seen, intensities))
        if source == 'vehicle' and len(self.keys):
            vehicle_keys = self.keys[(self.bits & 1) != 0]
            self._vehicle_index = vehicle_keys, cKDTree(self._centers(vehicle_keys))
        self.revision += 1
        self._static_revision += 1

    def snapshot(self, ceiling=None):
        signature = self._static_revision, ceiling
        if self._display_cache is None or self._display_cache[0] != signature:
            include = self.bits != 0
            points = self._centers(self.keys[include])
            bits = self.bits[include]
            classes = np.array([0, VEH_ONLY, UAV_BLIND_SPOT, CO_OBSERVED], np.uint8)[bits]
            points = np.column_stack((points, self.intensity[include])).astype(np.float32, copy=False)
            if ceiling is not None:
                mask = points[:, 2] <= ceiling
                points, classes = points[mask], classes[mask]
            colors = PALETTE[classes]
            self._display_cache = signature, points, classes, colors
        _, points, classes, colors = self._display_cache
        foreground = np.concatenate(tuple(self.foreground.values()))
        for value in (points, classes, colors, foreground):
            value.setflags(write=False)
        return MapSnapshot(points, classes, colors, foreground, self.revision)

    def clear_uav(self):
        self.set_foreground(None, 'uav')
        keep = (self.bits & 1) != 0
        self.keys, self.seen, self.intensity = self.keys[keep], self.seen[keep], self.intensity[keep]
        self.bits = np.ones(len(self.keys), dtype=np.uint8)
        self.hits = np.zeros(len(self.keys), dtype=np.uint8)
        self.revision += 1
        self._static_revision += 1
