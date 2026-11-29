#!/usr/bin/env python3
"""Track a high-quality ARS548 corner-reflector candidate in an ROI."""

from math import degrees, dist, isfinite
import json

from continental_msgs.msg import ContinentalArs548DetectionList
from geometry_msgs.msg import Point
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from nebula_bev_tools.adapters import nebula_detection_list
from nebula_bev_tools.reflector_candidates import rank_candidates


class CornerReflectorNode(Node):
    """Select a stable high-quality detection and publish RViz markers."""

    ACQUISITION_FRAMES = 3

    def __init__(self):
        super().__init__('corner_reflector_detector')
        self._declare_parameters()
        self._read_parameters()
        self._publisher = self.create_publisher(
            MarkerArray, self._marker_topic, 10)
        self._subscription = self.create_subscription(
            ContinentalArs548DetectionList,
            self._detection_topic,
            self._callback,
            qos_profile_sensor_data,
        )
        self._reacquire_service = self.create_service(
            Trigger, '/radar/calibration/reacquire', self._reacquire)
        self._last_log_ns = 0
        self._last_selection_warning_ns = 0
        self._tracked_position = None
        self._track_id = 0
        self._pending_position = None
        self._pending_frames = 0
        self._missed_frames = 0
        self.add_on_set_parameters_callback(self._update_filter_parameters)
        expected = (
            f'{self._expected_range:.1f} +/- {self._expected_tolerance:.1f} m'
            if self._expected_range > 0.0 else 'automatic')
        self.get_logger().info(
            f'Corner-reflector ROI: range=[{self._range_min:.1f}, '
            f'{self._range_max:.1f}] m, azimuth=['
            f'{self._azimuth_min:.1f}, {self._azimuth_max:.1f}] deg, '
            f'elevation=[{self._elevation_min:.1f}, '
            f'{self._elevation_max:.1f}] deg, RCS>={self._min_rcs:.1f} dBsm, '
            f'range hint={expected}.')

    def _declare_parameters(self):
        parameters = {
            'detection_topic': '/continental_detections',
            'marker_topic': '/radar/calibration/corner_reflector',
            'detection_mode': 'indoor',
            'range_min_m': 0.2,
            'range_max_m': 80.0,
            # Zero disables the optional range prior; mode-specific ranking
            # then chooses the strongest surviving candidate.
            'expected_range_m': 0.0,
            'expected_range_tolerance_m': 1.0,
            'azimuth_min_deg': -60.0,
            'azimuth_max_deg': 60.0,
            'elevation_min_deg': -12.0,
            'elevation_max_deg': 12.0,
            'min_rcs_dbsm': 0.0,
            'min_ppv_percent': 50.0,
            'acquisition_rcs_margin_db': 3.0,
            'acquisition_ppv_margin_percent': 15.0,
            'require_valid_detection': True,
            'apply_alignment_correction': True,
            'marker_diameter_m': 0.7,
            'marker_lifetime_sec': 0.3,
            'tracking_gate_m': 1.0,
            'reacquire_after_missed_frames': 5,
        }
        for name, default in parameters.items():
            self.declare_parameter(name, default)

    def _read_parameters(self):
        def value(name):
            return self.get_parameter(name).value

        self._detection_topic = str(value('detection_topic'))
        self._marker_topic = str(value('marker_topic'))
        self._mode = str(value('detection_mode'))
        if self._mode not in ('indoor', 'outdoor'):
            raise ValueError('detection_mode must be indoor or outdoor')
        self._range_min = float(value('range_min_m'))
        self._range_max = float(value('range_max_m'))
        self._expected_range = float(value('expected_range_m'))
        self._expected_tolerance = float(value('expected_range_tolerance_m'))
        self._azimuth_min = float(value('azimuth_min_deg'))
        self._azimuth_max = float(value('azimuth_max_deg'))
        self._elevation_min = float(value('elevation_min_deg'))
        self._elevation_max = float(value('elevation_max_deg'))
        self._min_rcs = float(value('min_rcs_dbsm'))
        self._min_ppv = float(value('min_ppv_percent')) / 100.0
        self._acquisition_rcs_margin = float(
            value('acquisition_rcs_margin_db'))
        self._acquisition_ppv_margin = float(
            value('acquisition_ppv_margin_percent')) / 100.0
        self._require_valid = bool(value('require_valid_detection'))
        self._apply_alignment = bool(value('apply_alignment_correction'))
        self._diameter = float(value('marker_diameter_m'))
        self._lifetime_sec = float(value('marker_lifetime_sec'))
        self._tracking_gate = float(value('tracking_gate_m'))
        self._reacquire_after_missed = int(
            value('reacquire_after_missed_frames'))

    def _callback(self, message):
        detections = nebula_detection_list(
            message, apply_alignment_correction=self._apply_alignment)
        scene = [item for item in detections if self._in_roi(item)]
        candidates, suppression = rank_candidates(
            [item for item in scene if self._accept(item)], scene, self._mode)
        markers = MarkerArray()
        delete_all = Marker()
        delete_all.action = Marker.DELETEALL
        markers.markers.append(delete_all)
        target = None
        if candidates:
            target = self._select_target(candidates)
            if target is not None:
                markers.markers.extend(self._target_markers(message, target))
                self._log_target(target)
        else:
            self._pending_position = None
            self._pending_frames = 0
            if self._tracked_position is not None:
                self._missed_frames += 1
                if self._missed_frames >= self._reacquire_after_missed:
                    self._tracked_position = None
        markers.markers.append(self._candidate_marker(message, candidates, target, suppression))
        self._publisher.publish(markers)

    def _reacquire(self, _request, response):
        self._tracked_position = None
        self._pending_position = None
        self._pending_frames = 0
        self._missed_frames = 0
        response.success = True
        response.message = 'Tracking lock cleared; the next frame will reacquire.'
        self.get_logger().info('Corner-reflector tracking lock cleared.')
        return response

    def _update_filter_parameters(self, parameters):
        values = {parameter.name: parameter.value for parameter in parameters}
        mode = values.get('detection_mode', self._mode)
        if mode not in ('indoor', 'outdoor'):
            return SetParametersResult(successful=False, reason='unknown detection_mode')
        range_min = float(values.get('range_min_m', self._range_min))
        range_max = float(values.get('range_max_m', self._range_max))
        expected_range = float(
            values.get('expected_range_m', self._expected_range))
        expected_tolerance = float(values.get(
            'expected_range_tolerance_m', self._expected_tolerance))
        azimuth_min = float(values.get('azimuth_min_deg', self._azimuth_min))
        azimuth_max = float(values.get('azimuth_max_deg', self._azimuth_max))
        elevation_min = float(
            values.get('elevation_min_deg', self._elevation_min))
        elevation_max = float(
            values.get('elevation_max_deg', self._elevation_max))
        min_rcs = float(values.get('min_rcs_dbsm', self._min_rcs))
        ppv = float(values.get(
            'min_ppv_percent', 100.0 * self._min_ppv))
        rcs_margin = float(values.get(
            'acquisition_rcs_margin_db', self._acquisition_rcs_margin))
        ppv_margin = float(values.get(
            'acquisition_ppv_margin_percent',
            100.0 * self._acquisition_ppv_margin))
        numeric_values = (
            range_min, range_max, expected_range, expected_tolerance,
            azimuth_min, azimuth_max, elevation_min, elevation_max,
            min_rcs, ppv, rcs_margin, ppv_margin,
        )
        if not all(isfinite(item) for item in numeric_values):
            return SetParametersResult(
                successful=False, reason='filter parameters must be finite')
        if range_min < 0.0 or range_max <= range_min:
            return SetParametersResult(
                successful=False, reason='range_max_m must exceed range_min_m >= 0')
        if expected_range < 0.0 or expected_tolerance < 0.0:
            return SetParametersResult(
                successful=False,
                reason='expected range and tolerance must be non-negative')
        if azimuth_max <= azimuth_min or elevation_max <= elevation_min:
            return SetParametersResult(
                successful=False,
                reason='angle max must exceed angle min')
        if not 0.0 <= ppv <= 100.0:
            return SetParametersResult(
                successful=False, reason='min_ppv_percent must be in [0, 100]')
        if rcs_margin < 0.0 or not 0.0 <= ppv_margin <= 100.0:
            return SetParametersResult(
                successful=False,
                reason='acquisition margins are out of range')

        self._range_min = range_min
        self._range_max = range_max
        self._expected_range = expected_range
        self._expected_tolerance = expected_tolerance
        self._azimuth_min = azimuth_min
        self._azimuth_max = azimuth_max
        self._elevation_min = elevation_min
        self._elevation_max = elevation_max
        self._min_rcs = min_rcs
        self._min_ppv = ppv / 100.0
        self._mode = mode
        self._require_valid = bool(values.get('require_valid_detection', self._require_valid))
        self._acquisition_rcs_margin = rcs_margin
        self._acquisition_ppv_margin = ppv_margin / 100.0
        if any(name in values for name in (
                'range_min_m', 'range_max_m', 'expected_range_m',
                'expected_range_tolerance_m', 'azimuth_min_deg',
                'azimuth_max_deg', 'elevation_min_deg',
                'elevation_max_deg', 'min_rcs_dbsm', 'min_ppv_percent',
                'require_valid_detection', 'detection_mode')):
            self._tracked_position = None
            self._pending_position = None
            self._pending_frames = 0
            self._missed_frames = 0
        expected = (
            f'{self._expected_range:.2f} +/- {self._expected_tolerance:.2f} m'
            if self._expected_range > 0.0 else 'automatic')
        self.get_logger().info(
            f'Updated acquisition range=[{self._range_min:.2f}, '
            f'{self._range_max:.2f}] m, range hint={expected}, '
            f'PPV>={100.0 * self._min_ppv:.0f}%.')
        return SetParametersResult(successful=True)

    def _select_target(self, candidates):
        best = self._select_acquisition_target(candidates)
        if self._tracked_position is not None:
            nearby = [
                item for item in candidates
                if dist(item.position_xyz, self._tracked_position) <=
                self._tracking_gate
            ]
            if nearby:
                # Single-reflector calibration: preserve spatial identity.
                # A brighter wall outside the gate is not evidence that the
                # tracked reflector moved. Release only after actual misses
                # or an explicit reacquire/filter change.
                target = min(
                    nearby,
                    key=lambda item: dist(
                        item.position_xyz, self._tracked_position),
                )
                self._pending_position = None
                self._pending_frames = 0
                self._tracked_position = target.position_xyz
                self._missed_frames = 0
                return target
            else:
                self._missed_frames += 1
                confirmed = self._confirm_acquisition(best)
                if self._missed_frames < self._reacquire_after_missed or not confirmed:
                    return None

        elif not self._confirm_acquisition(best):
            return None

        target = best
        self._track_id += 1
        self._tracked_position = target.position_xyz
        self._missed_frames = 0
        self._pending_position = None
        self._pending_frames = 0
        return target

    def _confirm_acquisition(self, target):
        if (self._pending_position is not None and
                dist(target.position_xyz, self._pending_position) <= self._tracking_gate):
            self._pending_frames += 1
        else:
            self._pending_frames = 1
        self._pending_position = target.position_xyz
        return self._pending_frames >= self.ACQUISITION_FRAMES

    def _select_acquisition_target(self, candidates):
        """Acquire a target without making one distance a permanent lock."""
        pool = list(candidates)
        if self._expected_range > 0.0:
            hinted = [
                item for item in pool
                if abs(item.range_m - self._expected_range) <=
                self._expected_tolerance
            ]
            if hinted:
                pool = hinted
            else:
                self._log_range_hint_miss()

        return min(pool, key=lambda item: (-item.rcs_dbsm, -(item.confidence or 0), item.range_m))

    def _log_range_hint_miss(self):
        now_ns = self.get_clock().now().nanoseconds
        if now_ns - self._last_selection_warning_ns < 2_000_000_000:
            return
        self._last_selection_warning_ns = now_ns
        self.get_logger().warning(
            f'No candidate near range hint {self._expected_range:.2f} +/- '
            f'{self._expected_tolerance:.2f} m; falling back to all '
            'accepted candidates.')

    def _accept(self, detection):
        confidence = detection.confidence
        return (
            (not self._require_valid or detection.invalid_flags == 0) and
            confidence is not None and confidence >= self._min_ppv and
            detection.rcs_dbsm >= self._min_rcs and
            self._in_roi(detection)
        )

    def _in_roi(self, detection):
        return (
            all(isfinite(value) for value in (*detection.position_xyz, detection.range_m,
                                              detection.azimuth_rad, detection.elevation_rad)) and
            self._range_min <= detection.range_m <= self._range_max and
            self._azimuth_min <= degrees(detection.azimuth_rad) <=
            self._azimuth_max and
            self._elevation_min <= degrees(detection.elevation_rad) <=
            self._elevation_max
        )

    def _candidate_marker(self, message, candidates, target, suppression):
        marker = Marker()
        marker.header = message.header
        if not marker.header.frame_id:
            marker.header.frame_id = 'continental'
        marker.ns = 'corner_reflector_candidates'
        marker.id = 0
        marker.type = Marker.SPHERE_LIST
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = self._diameter * .6
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1.0, .05, .05, 1.0
        marker.points = [Point(x=p.position_xyz[0], y=p.position_xyz[1], z=p.position_xyz[2])
                         for p in candidates]
        marker.lifetime = self._marker_lifetime()
        # SPHERE_LIST ignores text visually; carry structured bridge metadata
        # here without adding another visible caption to the point cloud.
        marker.text = json.dumps(dict(mode=self._mode, track_id=self._track_id if target else None,
                                      **suppression))
        return marker

    def _target_markers(self, message, target):
        header = message.header
        if not header.frame_id:
            header.frame_id = 'continental'
        lifetime = self._marker_lifetime()
        x, y, z = target.position_xyz

        sphere = Marker()
        sphere.header = header
        sphere.ns = 'corner_reflector'
        sphere.id = 0
        sphere.type = Marker.SPHERE
        sphere.action = Marker.ADD
        sphere.pose.position = Point(x=x, y=y, z=z)
        sphere.pose.orientation.w = 1.0
        sphere.scale.x = self._diameter
        sphere.scale.y = self._diameter
        sphere.scale.z = self._diameter
        sphere.color.r = 1.0
        sphere.color.g = 0.05
        sphere.color.b = 0.05
        sphere.color.a = 1.0
        sphere.lifetime = lifetime

        ray = Marker()
        ray.header = header
        ray.ns = 'corner_reflector'
        ray.id = 1
        ray.type = Marker.LINE_LIST
        ray.action = Marker.ADD
        ray.points = [Point(x=0.0, y=0.0, z=0.0), Point(x=x, y=y, z=z)]
        ray.scale.x = 0.08
        ray.color.r = 1.0
        ray.color.g = 0.8
        ray.color.b = 0.0
        ray.color.a = 0.9
        ray.lifetime = lifetime

        label = Marker()
        label.header = header
        label.ns = 'corner_reflector'
        label.id = 2
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position = Point(x=x, y=y, z=z + 0.8)
        label.pose.orientation.w = 1.0
        label.scale.z = 0.45
        label.color.r = 1.0
        label.color.g = 1.0
        label.color.b = 1.0
        label.color.a = 1.0
        ppv = 100.0 * target.confidence
        label.text = (
            'CORNER REFLECTOR\n'
            f'r={target.range_m:.3f} m  '
            f'az={degrees(target.azimuth_rad):.2f} deg\n'
            f'el={degrees(target.elevation_rad):.2f} deg  '
            f'RCS={target.rcs_dbsm:.0f} dBsm  PPV={ppv:.0f}%\n'
            f'XYZ=({x:.3f}, {y:.3f}, {z:.3f}) m'
        )
        label.lifetime = lifetime
        return [sphere, ray, label]

    def _marker_lifetime(self):
        seconds = int(self._lifetime_sec)
        nanoseconds = int(
            (self._lifetime_sec - seconds) * 1_000_000_000)
        return rclpy.duration.Duration(
            seconds=seconds, nanoseconds=nanoseconds).to_msg()

    def _log_target(self, target):
        now_ns = self.get_clock().now().nanoseconds
        if now_ns - self._last_log_ns < 1_000_000_000:
            return
        self._last_log_ns = now_ns
        x, y, z = target.position_xyz
        self.get_logger().info(
            f'candidate XYZ=({x:.3f}, {y:.3f}, {z:.3f}) m, '
            f'range={target.range_m:.3f} m, '
            f'az={degrees(target.azimuth_rad):.2f} deg, '
            f'el={degrees(target.elevation_rad):.2f} deg, '
            f'RCS={target.rcs_dbsm:.0f} dBsm, '
            f'PPV={100.0 * target.confidence:.0f}%')


def main(args=None):
    rclpy.init(args=args)
    node = CornerReflectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        # rclpy may shut down the context from its signal handler before
        # spin() wakes up; that is a normal process stop, not a node fault.
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
