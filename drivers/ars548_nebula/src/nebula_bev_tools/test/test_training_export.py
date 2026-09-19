"""Tests for the offline ARS548 training export contract."""

from types import SimpleNamespace

import numpy as np

from nebula_bev_tools.adapters import nebula_detection_list
from nebula_bev_tools.offline_training_export import (
    POINT_FIELDS,
    StaticTransformGraph,
    detection_matrix,
)


def namespace(**values):
    return SimpleNamespace(**values)


def test_static_transform_graph_composes_recorded_chain():
    graph = StaticTransformGraph()
    transforms = []
    for parent, child, z in (
        ('ground_base', 'radar_front', 0.545),
        ('radar_front', 'continental', 0.0),
    ):
        transforms.append(namespace(
            header=namespace(frame_id=parent),
            child_frame_id=child,
            transform=namespace(
                translation=namespace(x=0.0, y=0.0, z=z),
                rotation=namespace(x=0.0, y=0.0, z=0.0, w=1.0))))
    graph.add_message(namespace(transforms=transforms))

    matrix = graph.resolve('continental', 'ground_base')

    assert np.allclose(matrix[:3, 3], (0.0, 0.0, 0.545))


def test_detection_matrix_uses_seven_finite_float32_fields():
    detection = namespace(
        range=20.0,
        azimuth_angle=0.0,
        elevation_angle=0.0,
        range_rate=-3.0,
        rcs=12,
        raw_positive_predictive_value=80,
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
    message = namespace(
        header=namespace(
            stamp=namespace(sec=12, nanosec=345),
            frame_id='continental'),
        detections=[detection],
        alignment_azimuth_correction=0.0,
        alignment_elevation_correction=0.0)

    points, invalid, confidence = detection_matrix(
        nebula_detection_list(message), np.eye(4))

    assert points.shape == (1, len(POINT_FIELDS))
    assert points.dtype == np.float32
    assert np.isfinite(points).all()
    assert np.allclose(points[0], (20.0, 0.0, 0.0, -3.0, 12.0, 0.8, 0.0))
    assert invalid == 0
    assert confidence == 0
