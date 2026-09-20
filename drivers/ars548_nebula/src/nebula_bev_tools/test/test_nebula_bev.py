from types import SimpleNamespace
from math import isclose, pi

from continental_msgs.msg import (
    ContinentalArs548Object,
    ContinentalArs548ObjectList,
)
import numpy as np

from nebula_bev_tools.adapters import nebula_detection_list
from nebula_bev_tools.corner_reflector_node import CornerReflectorNode
from nebula_bev_tools.multi_channel_bev_core import (
    BevRasterizer,
    BevRasterizerConfig,
)
from nebula_bev_tools.object_bev_grid_node import ObjectBevGridNode
from nebula_bev_tools.object_markers_node import ObjectMarkersNode
from nebula_bev_tools.radar_transform import transform_detection
from nebula_bev_tools.temporal_core import (
    TemporalBevProcessor,
    decay_factor,
)


def namespace(**values):
    return SimpleNamespace(**values)


def detection_message(ppv=80):
    detection = namespace(
        range=20.0,
        azimuth_angle=0.0,
        elevation_angle=0.0,
        range_rate=-3.0,
        rcs=12,
        raw_positive_predictive_value=ppv,
        measurement_id=42,
        object_id=7,
        classification=2,
        invalid_distance=False,
        invalid_distance_std=False,
        invalid_azimuth=False,
        invalid_azimuth_std=False,
        invalid_elevation=False,
        invalid_elevation_std=False,
        invalid_range_rate=False,
        invalid_range_rate_std=False,
    )
    return namespace(
        header=namespace(
            stamp=namespace(sec=12, nanosec=345),
            frame_id='continental',
        ),
        detections=[detection],
        alignment_azimuth_correction=0.0,
        alignment_elevation_correction=0.0,
    )


def reflector_candidate(range_m, rcs=10.0, confidence=0.75):
    return namespace(
        range_m=range_m,
        rcs_dbsm=rcs,
        confidence=confidence,
        position_xyz=(range_m, 0.0, 0.0),
    )


def corner_reflector_selector(expected_range=0.0, tolerance=1.5):
    node = object.__new__(CornerReflectorNode)
    node._expected_range = expected_range
    node._expected_tolerance = tolerance
    node._acquisition_rcs_margin = 3.0
    node._acquisition_ppv_margin = 0.15
    node._log_range_hint_miss = lambda: None
    return node


def test_corner_reflector_auto_mode_prefers_nearest_competitive_candidate():
    node = corner_reflector_selector()
    target = node._select_acquisition_target([
        reflector_candidate(5.34, rcs=11.0),
        reflector_candidate(3.11, rcs=10.0),
    ])

    assert target.range_m == 3.11


def test_corner_reflector_range_hint_prioritizes_moved_target():
    node = corner_reflector_selector(expected_range=10.0, tolerance=1.0)
    target = node._select_acquisition_target([
        reflector_candidate(5.34, rcs=20.0),
        reflector_candidate(9.82, rcs=8.0),
    ])

    assert target.range_m == 9.82


def test_corner_reflector_range_hint_falls_back_when_empty():
    node = corner_reflector_selector(expected_range=10.0, tolerance=0.5)
    target = node._select_acquisition_target([
        reflector_candidate(3.11, rcs=10.0),
        reflector_candidate(5.34, rcs=11.0),
    ])

    assert target.range_m == 5.34


def rasterizer():
    return BevRasterizer(BevRasterizerConfig(
        x_min=0.0,
        x_max=80.0,
        y_min=-30.0,
        y_max=30.0,
        resolution=0.5,
        require_valid_detection=True,
        min_detection_confidence=0.0,
        min_object_existence_probability=0.6,
        detection_count_saturation=5.0,
        rcs_aggregation='max',
        rasterize_object_footprint=True,
        min_object_length=0.4,
        max_object_length=20.0,
        min_object_width=0.3,
        max_object_width=8.0,
        object_velocity_source='relative',
    ))


def test_nebula_detection_is_normalized_to_si_record():
    record = nebula_detection_list(detection_message())[0]

    assert record.stamp_ns == 12_000_000_345
    assert record.frame_id == 'continental'
    assert record.position_xyz == (20.0, 0.0, 0.0)
    assert record.radial_velocity_mps == -3.0
    assert record.confidence == 0.8
    assert record.valid_measurement


def test_normalized_detection_populates_six_channel_bev():
    layers = rasterizer().build(
        nebula_detection_list(detection_message()))
    occupied = layers['occupancy'] > 0.0

    assert tuple(layers) == (
        'occupancy',
        'velocity_x',
        'velocity_y',
        'rcs',
        'confidence',
        'detection_count',
    )
    assert layers['occupancy'].shape == (160, 120)
    assert np.count_nonzero(occupied) == 1
    assert np.max(layers['occupancy']) == np.float32(0.2)
    assert np.min(layers['velocity_x'][occupied]) == np.float32(-3.0)
    assert np.max(layers['confidence']) == np.float32(0.8)


def test_invalid_ppv_is_not_silently_clamped():
    record = nebula_detection_list(detection_message(ppv=255))[0]

    assert record.confidence is None


class CapturePublisher:

    def __init__(self):
        self.message = None

    def publish(self, message):
        self.message = message


class IdentityTransformer:

    def objects(self, records, header):
        return records, header


def object_message():
    radar_object = ContinentalArs548Object()
    radar_object.object_id = 17
    radar_object.position.x = 10.0
    radar_object.position.y = 1.0
    radar_object.position.z = 0.2
    radar_object.orientation = 0.1
    radar_object.relative_velocity.x = -2.0
    radar_object.relative_velocity.y = 0.5
    radar_object.raw_existence_probability = 90.0
    radar_object.raw_classification_car = 90
    radar_object.shape_length_edge_mean = 4.2
    radar_object.shape_width_edge_mean = 1.8
    message = ContinentalArs548ObjectList()
    message.header.frame_id = 'continental'
    message.objects = [radar_object]
    return message


def test_valid_nebula_object_populates_occupancy_grid():
    node = object.__new__(ObjectBevGridNode)
    node._x_min = 0.0
    node._x_max = 80.0
    node._y_min = -30.0
    node._y_max = 30.0
    node._resolution = 0.5
    node._width = 160
    node._height = 120
    node._min_probability = 0.6
    node._min_length = 0.4
    node._min_width = 0.3
    node._rasterize_footprint = True
    node._publisher = CapturePublisher()
    node._tf_transformer = IdentityTransformer()

    node._object_list_callback(object_message())

    assert node._publisher.message.header.frame_id == 'continental'
    assert node._publisher.message.info.width == 160
    assert 100 in node._publisher.message.data


def test_valid_nebula_object_populates_box_arrow_and_label():
    node = object.__new__(ObjectMarkersNode)
    node._min_probability = 0.6
    node._min_class_probability = 0.5
    node._allowed_classes = {
        'car', 'truck', 'motorcycle', 'bicycle', 'pedestrian'}
    node._x_min = 0.0
    node._x_max = 80.0
    node._y_min = -30.0
    node._y_max = 30.0
    node._default_height = 1.2
    node._min_length = 0.4
    node._min_width = 0.3
    node._velocity_scale = 1.0
    node._lifetime_sec = 0.25
    node._publisher = CapturePublisher()
    node._tf_transformer = IdentityTransformer()

    node._object_list_callback(object_message())

    markers = node._publisher.message.markers
    assert len(markers) == 4
    assert [marker.type for marker in markers[1:]] == [1, 0, 9]
    assert markers[1].header.frame_id == 'continental'
    assert 'ID 17' in markers[3].text
    assert 'car' in markers[3].text


def test_hazard_object_is_hidden_from_filtered_markers():
    message = object_message()
    message.objects[0].raw_classification_car = 0
    message.objects[0].raw_classification_hazard = 100
    node = object.__new__(ObjectMarkersNode)
    node._min_probability = 0.6
    node._min_class_probability = 0.5
    node._allowed_classes = {
        'car', 'truck', 'motorcycle', 'bicycle', 'pedestrian'}
    node._x_min = 0.0
    node._x_max = 80.0
    node._y_min = -30.0
    node._y_max = 30.0
    node._default_height = 1.2
    node._min_length = 0.4
    node._min_width = 0.3
    node._velocity_scale = 1.0
    node._lifetime_sec = 0.25
    node._publisher = CapturePublisher()
    node._tf_transformer = IdentityTransformer()

    node._object_list_callback(message)

    assert len(node._publisher.message.markers) == 1
    assert node._publisher.message.markers[0].action == 3


def test_detection_transform_rotates_and_translates_position():
    record = nebula_detection_list(detection_message())[0]
    half_angle = pi * 0.25

    transformed = transform_detection(
        record,
        'base_link',
        (1.0, 2.0, 0.0),
        (0.0, 0.0, np.sin(half_angle), np.cos(half_angle)),
    )

    assert transformed.frame_id == 'base_link'
    assert isclose(transformed.position_xyz[0], 1.0, abs_tol=1e-6)
    assert isclose(transformed.position_xyz[1], 22.0, abs_tol=1e-6)
    assert isclose(transformed.azimuth_rad, pi * 0.5, abs_tol=1e-6)


def test_temporal_processor_retains_decayed_persistence():
    processor = TemporalBevProcessor(
        resolution=1.0,
        persistence_tau=1.0,
        rsta_tau=1.0,
        max_compensation_speed=10.0,
        minimum_gate=0.25,
        confidence_weight=1.0,
        rcs_weight=0.0,
        rcs_minimum=-20.0,
        rcs_maximum=40.0,
        minimum_temporal_value=0.01,
        enable_velocity_compensation=False,
        enable_time_decay=True,
        enable_confidence_gate=False,
        enable_rcs_gate=False,
    )
    layers = {
        'occupancy': np.array([[1.0]], dtype=np.float32),
        'velocity_x': np.array([[0.0]], dtype=np.float32),
        'velocity_y': np.array([[0.0]], dtype=np.float32),
        'rcs': np.array([[np.nan]], dtype=np.float32),
        'confidence': np.array([[1.0]], dtype=np.float32),
    }
    processor.update(layers, 0.0)
    layers['occupancy'][0, 0] = 0.0

    persistence, _ = processor.update(layers, 1.0)

    assert isclose(
        float(persistence[0, 0]),
        decay_factor(1.0, 1.0),
        rel_tol=1e-6,
    )
