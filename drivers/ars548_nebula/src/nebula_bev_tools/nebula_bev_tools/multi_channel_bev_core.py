"""ROS- and driver-independent single-frame radar BEV rasterization."""

from dataclasses import dataclass
from math import ceil, cos, floor, isfinite, sin

import numpy as np

from nebula_bev_tools.channel_schema import CHANNEL_ORDER


@dataclass(frozen=True)
class BevRasterizerConfig:
    """Parameters controlling normalized radar record rasterization."""

    x_min: float
    x_max: float
    y_min: float
    y_max: float
    resolution: float
    require_valid_detection: bool
    min_detection_confidence: float
    min_object_existence_probability: float
    detection_count_saturation: float
    rcs_aggregation: str
    rasterize_object_footprint: bool
    min_object_length: float
    max_object_length: float
    min_object_width: float
    max_object_width: float
    object_velocity_source: str


class BevRasterizer:
    """Build the canonical six-channel BEV from normalized radar records."""

    LAYERS = CHANNEL_ORDER

    def __init__(self, config):
        self.config = config
        self._validate_config()
        self.size_x = round(
            (config.x_max - config.x_min) / config.resolution)
        self.size_y = round(
            (config.y_max - config.y_min) / config.resolution)

    def _validate_config(self):
        config = self.config
        if config.x_max <= config.x_min or config.y_max <= config.y_min:
            raise ValueError(
                'BEV maximum bounds must be greater than minimum bounds.')
        if config.resolution <= 0.0:
            raise ValueError('resolution must be greater than zero.')
        if config.detection_count_saturation <= 0.0:
            raise ValueError(
                'detection_count_saturation must be greater than zero.')
        if config.rcs_aggregation not in ('max', 'mean'):
            raise ValueError("rcs_aggregation must be 'max' or 'mean'.")
        if config.object_velocity_source not in ('relative', 'absolute'):
            raise ValueError(
                "object_velocity_source must be 'relative' or 'absolute'.")
        if not 0.0 <= config.min_detection_confidence <= 1.0:
            raise ValueError(
                'min_detection_confidence must be within [0, 1].')
        if not 0.0 <= config.min_object_existence_probability <= 1.0:
            raise ValueError(
                'min_object_existence_probability must be within [0, 1].')
        if config.min_object_length <= 0.0 or config.min_object_width <= 0.0:
            raise ValueError(
                'Minimum object dimensions must be greater than zero.')
        if (
            config.max_object_length < config.min_object_length or
            config.max_object_width < config.min_object_width
        ):
            raise ValueError(
                'Maximum object dimensions must not be below minimums.')

    def build(self, detections, objects=()):
        """Return channel matrices for one normalized radar frame."""
        layers = self._new_layers()
        velocity_weight = np.zeros_like(layers['occupancy'])
        rcs_sum = np.zeros_like(layers['occupancy'])
        rcs_count = np.zeros_like(layers['occupancy'])
        rcs_has_value = np.zeros(layers['occupancy'].shape, dtype=bool)

        self._accumulate_detections(
            detections,
            layers,
            velocity_weight,
            rcs_sum,
            rcs_count,
            rcs_has_value,
        )
        self._finalize_detection_layers(
            layers,
            velocity_weight,
            rcs_sum,
            rcs_count,
            rcs_has_value,
        )
        self._overlay_objects(objects, layers)
        return layers

    def _new_layers(self):
        shape = (self.size_x, self.size_y)
        return {
            name: np.zeros(shape, dtype=np.float32)
            for name in self.LAYERS
        }

    def _accumulate_detections(
        self,
        detections,
        layers,
        velocity_weight,
        rcs_sum,
        rcs_count,
        rcs_has_value,
    ):
        for detection in detections:
            if (
                self.config.require_valid_detection and
                not detection.valid_measurement
            ):
                continue
            confidence = detection.confidence
            if confidence is None:
                continue
            if confidence < self.config.min_detection_confidence:
                continue
            if not all(isfinite(value) for value in (
                *detection.position_xyz,
                detection.radial_velocity_mps,
                confidence,
            )):
                continue
            x, y, _ = detection.position_xyz
            index = self.cell_index(x, y)
            if index is None:
                continue
            row, column = index
            weight = max(confidence, 0.01)
            radial_velocity = detection.radial_velocity_mps
            velocity_x = (
                radial_velocity *
                cos(detection.elevation_rad) *
                cos(detection.azimuth_rad)
            )
            velocity_y = (
                radial_velocity *
                cos(detection.elevation_rad) *
                sin(detection.azimuth_rad)
            )

            layers['detection_count'][row, column] += 1.0
            layers['velocity_x'][row, column] += velocity_x * weight
            layers['velocity_y'][row, column] += velocity_y * weight
            velocity_weight[row, column] += weight
            layers['confidence'][row, column] = max(
                layers['confidence'][row, column], confidence)

            rcs = detection.rcs_dbsm
            if isfinite(rcs):
                if (
                    not rcs_has_value[row, column] or
                    rcs > layers['rcs'][row, column]
                ):
                    layers['rcs'][row, column] = rcs
                rcs_has_value[row, column] = True
                rcs_sum[row, column] += rcs
                rcs_count[row, column] += 1.0

    def _finalize_detection_layers(
        self,
        layers,
        velocity_weight,
        rcs_sum,
        rcs_count,
        rcs_has_value,
    ):
        detected = layers['detection_count'] > 0.0
        layers['occupancy'][detected] = np.minimum(
            layers['detection_count'][detected] /
            self.config.detection_count_saturation,
            1.0,
        )
        layers['velocity_x'][detected] /= velocity_weight[detected]
        layers['velocity_y'][detected] /= velocity_weight[detected]
        if self.config.rcs_aggregation == 'mean':
            layers['rcs'][rcs_has_value] = (
                rcs_sum[rcs_has_value] / rcs_count[rcs_has_value])
        layers['rcs'][~rcs_has_value] = np.nan

    def _overlay_objects(self, objects, layers):
        for radar_object in objects:
            if not radar_object.validity.position:
                continue
            probability = radar_object.existence_probability
            if probability is None:
                continue
            if probability < self.config.min_object_existence_probability:
                continue
            x, y, _ = radar_object.position_xyz
            yaw = radar_object.orientation_yaw_rad
            if not all(isfinite(value) for value in (
                x, y, yaw, probability,
            )):
                continue
            center_index = self.cell_index(x, y)
            if center_index is None:
                continue

            cells = [center_index]
            length, width, _ = radar_object.size_lwh
            if (
                self.config.rasterize_object_footprint and
                radar_object.validity.size and
                length is not None and width is not None
            ):
                length = min(max(
                    length, self.config.min_object_length),
                    self.config.max_object_length)
                width = min(max(
                    width, self.config.min_object_width),
                    self.config.max_object_width)
                cells = self._footprint_cells(
                    x, y, yaw, length, width)

            velocity = self._object_velocity(radar_object)
            for row, column in cells:
                layers['occupancy'][row, column] = 1.0
                layers['confidence'][row, column] = max(
                    layers['confidence'][row, column], probability)
                if velocity is not None:
                    layers['velocity_x'][row, column] = velocity[0]
                    layers['velocity_y'][row, column] = velocity[1]

    def _object_velocity(self, radar_object):
        if self.config.object_velocity_source == 'relative':
            if not radar_object.validity.relative_velocity:
                return None
            velocity = radar_object.relative_velocity_xy
        else:
            if not radar_object.validity.absolute_velocity:
                return None
            velocity = radar_object.absolute_velocity_xy
        return (
            velocity
            if all(isfinite(value) for value in velocity)
            else None
        )

    def _footprint_cells(self, center_x, center_y, yaw, length, width):
        half_length = length * 0.5
        half_width = width * 0.5
        radius_x = (
            abs(cos(yaw)) * half_length +
            abs(sin(yaw)) * half_width
        )
        radius_y = (
            abs(sin(yaw)) * half_length +
            abs(cos(yaw)) * half_width
        )
        config = self.config
        ix_min = max(
            0,
            floor(
                (center_x - radius_x - config.x_min) /
                config.resolution),
        )
        ix_max = min(
            self.size_x - 1,
            ceil(
                (center_x + radius_x - config.x_min) /
                config.resolution),
        )
        iy_min = max(
            0,
            floor(
                (center_y - radius_y - config.y_min) /
                config.resolution),
        )
        iy_max = min(
            self.size_y - 1,
            ceil(
                (center_y + radius_y - config.y_min) /
                config.resolution),
        )
        cos_yaw = cos(yaw)
        sin_yaw = sin(yaw)
        cells = []
        for ix in range(ix_min, ix_max + 1):
            cell_x = config.x_min + (ix + 0.5) * config.resolution
            for iy in range(iy_min, iy_max + 1):
                cell_y = (
                    config.y_min + (iy + 0.5) * config.resolution)
                dx = cell_x - center_x
                dy = cell_y - center_y
                local_x = cos_yaw * dx + sin_yaw * dy
                local_y = -sin_yaw * dx + cos_yaw * dy
                if (
                    abs(local_x) <= half_length and
                    abs(local_y) <= half_width
                ):
                    cells.append(self._grid_map_index(ix, iy))
        return cells or [self.cell_index(center_x, center_y)]

    def cell_index(self, x, y):
        """Return grid-map buffer indices for one Cartesian coordinate."""
        config = self.config
        if not (
            config.x_min <= x < config.x_max and
            config.y_min <= y < config.y_max
        ):
            return None
        ix = floor((x - config.x_min) / config.resolution)
        iy = floor((y - config.y_min) / config.resolution)
        return self._grid_map_index(ix, iy)

    def _grid_map_index(self, x_index_from_min, y_index_from_min):
        return (
            self.size_x - 1 - x_index_from_min,
            self.size_y - 1 - y_index_from_min,
        )


def visualization_layers(layers):
    """Copy layers and mask empty cells with NaN for RViz heatmaps."""
    visualization = {
        name: values.copy() for name, values in layers.items()
    }
    occupied = np.isfinite(layers['occupancy']) & (
        layers['occupancy'] > 0.0)
    for name in ('occupancy', 'velocity_x', 'velocity_y', 'confidence'):
        visualization[name][~occupied] = np.nan
    visualization['detection_count'][
        layers['detection_count'] <= 0.0] = np.nan
    return visualization
