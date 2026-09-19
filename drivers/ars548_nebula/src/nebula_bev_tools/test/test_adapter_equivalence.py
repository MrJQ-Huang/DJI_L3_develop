from math import isclose
from types import SimpleNamespace
import unittest

from nebula_bev_tools.adapters import (
    legacy_detection_list,
    legacy_object_list,
    nebula_detection_list,
    nebula_object_list,
)


def ns(**values):
    return SimpleNamespace(**values)


def header():
    return ns(stamp=ns(sec=12, nanosec=345), frame_id='radar_front')


def legacy_detection():
    return ns(
        f_range=20.0,
        f_azimuthangle=0.2,
        f_elevationangle=0.1,
        f_rangerate=-3.0,
        s_rcs=12,
        u_positivepredictivevalue=80,
        u_measurementid=42,
        u_objectid=7,
        u_classification=2,
        u_invalidflags=0x08,
    )


def nebula_detection():
    return ns(
        range=20.0,
        azimuth_angle=0.2,
        elevation_angle=0.1,
        range_rate=-3.0,
        rcs=12,
        raw_positive_predictive_value=80,
        measurement_id=42,
        object_id=7,
        classification=2,
        invalid_distance=False,
        invalid_distance_std=False,
        invalid_azimuth=False,
        invalid_azimuth_std=True,
        invalid_elevation=False,
        invalid_elevation_std=False,
        invalid_range_rate=False,
        invalid_range_rate_std=False,
    )


def classifications(prefix):
    return {
        prefix + name: value for name, value in (
            ('car', 70),
            ('truck', 10),
            ('motorcycle', 0),
            ('bicycle', 0),
            ('pedestrian', 5),
            ('animal', 0),
            ('hazard', 0),
            ('unknown', 15),
        )
    }


def legacy_object():
    values = dict(
        u_id=9,
        u_age=11,
        u_position_x=8.0,
        u_position_y=-1.5,
        u_position_z=0.2,
        u_position_orientation=0.3,
        f_dynamics_relvel_x=-2.0,
        f_dynamics_relvel_y=0.4,
        f_dynamics_absvel_x=1.0,
        f_dynamics_absvel_y=0.5,
        f_dynamics_relaccel_x=-0.2,
        f_dynamics_relaccel_y=0.1,
        f_dynamics_absaccel_x=0.3,
        f_dynamics_absaccel_y=0.2,
        u_existence_probability=75.0,
        u_shape_length_edge_mean=4.2,
        u_shape_width_edge_mean=1.8,
        u_statusmovement=1,
        u_statusmeasurement=2,
        u_position_reference=4,
        u_position_invalidflags=0,
        u_dynamics_relvel_invalidflags=0,
        u_dynamics_absvel_invalidflags=0,
        u_dynamics_relaccel_invalidflags=0,
        u_dynamics_absaccel_invalidflags=0,
        u_existence_invalidflags=0,
        u_shape_length_edge_invalidflags=0,
        u_shape_width_edge_invalidflags=0,
    )
    values.update(classifications('u_classification_'))
    return ns(**values)


def nebula_object():
    values = dict(
        object_id=9,
        age=11,
        position=ns(x=8.0, y=-1.5, z=0.2),
        orientation=0.3,
        relative_velocity=ns(x=-2.0, y=0.4, z=0.0),
        absolute_velocity=ns(x=1.0, y=0.5, z=0.0),
        relative_acceleration=ns(x=-0.2, y=0.1, z=0.0),
        absolute_acceleration=ns(x=0.3, y=0.2, z=0.0),
        raw_existence_probability=75.0,
        shape_length_edge_mean=4.2,
        shape_width_edge_mean=1.8,
        status_movement=1,
        status_measurement=2,
        position_reference=4,
    )
    values.update(classifications('raw_classification_'))
    return ns(**values)


class TestRadarAdapters(unittest.TestCase):

    def test_equivalent_detection_messages_produce_equal_records(self):
        legacy_message = ns(
            header=header(),
            list_numofdetections=1,
            list_detections=[legacy_detection()],
            aln_azimuthcorrection=0.01,
            aln_elevationcorrection=-0.02,
        )
        nebula_message = ns(
            header=header(),
            detections=[nebula_detection()],
            alignment_azimuth_correction=0.01,
            alignment_elevation_correction=-0.02,
        )

        legacy = legacy_detection_list(legacy_message)[0]
        nebula = nebula_detection_list(nebula_message)[0]

        self.assertEqual(legacy, nebula)
        self.assertEqual(legacy.stamp_ns, 12_000_000_345)
        self.assertEqual(legacy.invalid_flags, 0x08)
        self.assertTrue(isclose(legacy.confidence, 0.8))
        self.assertTrue(legacy.valid_measurement)

    def test_equivalent_object_messages_produce_equal_records(self):
        legacy_message = ns(
            header=header(),
            objectlist_numofobjects=1,
            objectlist_objects=[legacy_object()],
        )
        nebula_message = ns(
            header=header(),
            objects=[nebula_object()],
        )

        legacy = legacy_object_list(legacy_message)[0]
        nebula = nebula_object_list(nebula_message)[0]

        self.assertEqual(legacy, nebula)
        self.assertEqual(legacy.object_id, 9)
        self.assertEqual(legacy.size_lwh, (4.2, 1.8, None))
        self.assertTrue(legacy.validity.position)
        self.assertTrue(legacy.validity.size)

    def test_legacy_fixed_arrays_respect_reported_counts(self):
        message = ns(
            header=header(),
            list_numofdetections=1,
            list_detections=[legacy_detection(), legacy_detection()],
            aln_azimuthcorrection=0.0,
            aln_elevationcorrection=0.0,
        )
        self.assertEqual(len(legacy_detection_list(message)), 1)

    def test_invalid_probability_is_not_silently_clamped(self):
        source = nebula_detection()
        source.raw_positive_predictive_value = 255
        message = ns(
            header=header(),
            detections=[source],
            alignment_azimuth_correction=0.0,
            alignment_elevation_correction=0.0,
        )
        self.assertIsNone(nebula_detection_list(message)[0].confidence)


if __name__ == '__main__':
    unittest.main()
