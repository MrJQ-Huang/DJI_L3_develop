"""Pure NumPy persistence and RSTA-BEV Lite algorithms."""

from math import exp

import numpy as np


def decay_factor(delta_time, time_constant, enabled=True):
    if not enabled:
        return 1.0
    if time_constant <= 0.0:
        raise ValueError('time_constant must be greater than zero.')
    return exp(-max(delta_time, 0.0) / time_constant)


def warp_forward_max(values, velocity_x, velocity_y, delta_time, resolution,
                     max_speed):
    """Nearest-cell forward warp in grid_map's max-to-min buffer order."""
    values = np.asarray(values, dtype=np.float32)
    velocity_x = np.asarray(velocity_x, dtype=np.float32)
    velocity_y = np.asarray(velocity_y, dtype=np.float32)
    if values.shape != velocity_x.shape or values.shape != velocity_y.shape:
        raise ValueError('values and velocity layers must have equal shapes.')
    if resolution <= 0.0:
        raise ValueError('resolution must be greater than zero.')
    finite = (
        np.isfinite(values) & np.isfinite(velocity_x) & np.isfinite(velocity_y) &
        (values > 0.0))
    if not np.any(finite):
        return np.zeros_like(values)

    speed = np.hypot(velocity_x, velocity_y)
    scale = np.ones_like(speed, dtype=np.float32)
    over_limit = speed > max_speed
    scale[over_limit] = max_speed / speed[over_limit]
    clipped_x = velocity_x * scale
    clipped_y = velocity_y * scale
    rows, columns = np.indices(values.shape)
    target_rows = rows - np.rint(clipped_x * delta_time / resolution).astype(np.int32)
    target_columns = columns - np.rint(clipped_y * delta_time / resolution).astype(np.int32)
    valid = (
        finite &
        (target_rows >= 0) & (target_rows < values.shape[0]) &
        (target_columns >= 0) & (target_columns < values.shape[1]))
    warped = np.zeros_like(values)
    np.maximum.at(
        warped,
        (target_rows[valid], target_columns[valid]),
        values[valid])
    return warped


def normalized_rcs(rcs, minimum, maximum):
    if maximum <= minimum:
        raise ValueError('RCS maximum must be greater than minimum.')
    normalized = (np.asarray(rcs, dtype=np.float32) - minimum) / (maximum - minimum)
    normalized = np.clip(normalized, 0.0, 1.0)
    normalized[~np.isfinite(rcs)] = 0.0
    return normalized


def evidence_gate(confidence, rcs, confidence_weight, rcs_weight,
                  rcs_minimum, rcs_maximum, minimum_gate,
                  enable_confidence=True, enable_rcs=True):
    components = []
    weights = []
    if enable_confidence and confidence_weight > 0.0:
        components.append(np.clip(confidence, 0.0, 1.0))
        weights.append(confidence_weight)
    if enable_rcs and rcs_weight > 0.0:
        components.append(normalized_rcs(rcs, rcs_minimum, rcs_maximum))
        weights.append(rcs_weight)
    if not components:
        return np.ones_like(confidence, dtype=np.float32)
    weighted = np.zeros_like(confidence, dtype=np.float32)
    for component, weight in zip(components, weights):
        weighted += component * weight
    weighted /= sum(weights)
    return minimum_gate + (1.0 - minimum_gate) * weighted


class TemporalBevProcessor:
    """Stateful persistence and lightweight radar spatiotemporal fusion."""

    def __init__(self, resolution, persistence_tau, rsta_tau,
                 max_compensation_speed, minimum_gate,
                 confidence_weight, rcs_weight, rcs_minimum, rcs_maximum,
                 minimum_temporal_value,
                 enable_velocity_compensation=True, enable_time_decay=True,
                 enable_confidence_gate=True, enable_rcs_gate=True):
        self.resolution = resolution
        self.persistence_tau = persistence_tau
        self.rsta_tau = rsta_tau
        self.max_compensation_speed = max_compensation_speed
        self.minimum_gate = minimum_gate
        self.confidence_weight = confidence_weight
        self.rcs_weight = rcs_weight
        self.rcs_minimum = rcs_minimum
        self.rcs_maximum = rcs_maximum
        self.minimum_temporal_value = minimum_temporal_value
        self.enable_velocity_compensation = enable_velocity_compensation
        self.enable_time_decay = enable_time_decay
        self.enable_confidence_gate = enable_confidence_gate
        self.enable_rcs_gate = enable_rcs_gate
        self.persistence = None
        self.rsta_occupancy = None
        self.previous_velocity_x = None
        self.previous_velocity_y = None

    def reset(self):
        self.persistence = None
        self.rsta_occupancy = None
        self.previous_velocity_x = None
        self.previous_velocity_y = None

    def update(self, layers, delta_time, object_persistence=None):
        occupancy = np.nan_to_num(
            layers['occupancy'], nan=0.0, posinf=0.0, neginf=0.0).astype(np.float32)
        velocity_x = np.nan_to_num(
            layers['velocity_x'], nan=0.0, posinf=0.0, neginf=0.0).astype(np.float32)
        velocity_y = np.nan_to_num(
            layers['velocity_y'], nan=0.0, posinf=0.0, neginf=0.0).astype(np.float32)
        confidence = np.nan_to_num(
            layers['confidence'], nan=0.0, posinf=0.0, neginf=0.0).astype(np.float32)
        rcs = np.asarray(layers['rcs'], dtype=np.float32)
        gate = evidence_gate(
            confidence,
            rcs,
            self.confidence_weight,
            self.rcs_weight,
            self.rcs_minimum,
            self.rcs_maximum,
            self.minimum_gate,
            self.enable_confidence_gate,
            self.enable_rcs_gate)

        if self.persistence is None or self.persistence.shape != occupancy.shape:
            self.persistence = occupancy.copy()
            self.rsta_occupancy = occupancy * gate
        else:
            persistence_history = self.persistence * decay_factor(
                delta_time, self.persistence_tau, self.enable_time_decay)
            self.persistence = np.maximum(occupancy, persistence_history)

            history = self.rsta_occupancy
            if self.enable_velocity_compensation:
                history = warp_forward_max(
                    history,
                    self.previous_velocity_x,
                    self.previous_velocity_y,
                    delta_time,
                    self.resolution,
                    self.max_compensation_speed)
            history = history * decay_factor(
                delta_time, self.rsta_tau, self.enable_time_decay)
            current_evidence = occupancy * gate
            self.rsta_occupancy = np.maximum(current_evidence, history)

        if object_persistence is not None:
            self.persistence = np.maximum(self.persistence, object_persistence)
        self.persistence = np.clip(self.persistence, 0.0, 1.0)
        self.rsta_occupancy = np.clip(self.rsta_occupancy, 0.0, 1.0)
        self.persistence[self.persistence < self.minimum_temporal_value] = 0.0
        self.rsta_occupancy[
            self.rsta_occupancy < self.minimum_temporal_value] = 0.0
        self.previous_velocity_x = velocity_x.copy()
        self.previous_velocity_y = velocity_y.copy()
        return self.persistence.copy(), self.rsta_occupancy.copy()
