"""Measured model frame plus current direct cam1 pair authorization."""
import hashlib
from pathlib import Path

import numpy as np

from ..perception.calibration import CalibrationSession, load_session
from ..perception.calibration.session import rigid
from ..perception.fusion.projection import project_pixels
from .protocol import Unavailable, bounded_bytes, finite, local_path


class Geometry:
    def __init__(self, config, session=None):
        if not config.geometry_profile:
            raise Unavailable("needs_geometry", "measured_model_ref_profile_missing")
        self.config = config
        self.path = Path(config.geometry_profile).resolve()
        raw = bounded_bytes(self.path, 1024 * 1024)
        import json
        self.profile = p = json.loads(raw)
        self.digest = hashlib.sha256(raw).hexdigest()
        if not isinstance(p, dict) or p.get("version") != 1 or p.get("model_id") != config.model_id:
            raise Unavailable("needs_geometry", "geometry_profile_version_or_model_mismatch")
        if (not isinstance(p.get("model_ref"), str) or not p["model_ref"]
                or p.get("axes") != "x_forward_y_left_z_up" or p.get("units") != "m"
                or p.get("measurement_method") not in ("surveyed", "target_fit", "ground_plane_fit")):
            raise Unavailable("needs_geometry", "geometry_profile_measurement_unproven")
        if p["measurement_method"] == "ground_plane_fit" and p.get("qa_status") != "trial":
            raise Unavailable("needs_geometry", "ground_plane_fit_requires_trial_qa_status")
        self.T = rigid(p.get("T_model_from_lidar"))
        ground = p.get("ground_alignment", {})
        if not isinstance(ground, dict):
            raise Unavailable("needs_geometry", "ground_alignment_missing_or_invalid")
        plane = np.asarray(ground.get("plane_lidar"), dtype=float)
        ground_z = ground.get("ground_z_model_m")
        if (plane.shape != (4,) or not np.isfinite(plane).all()
                or not np.isclose(np.linalg.norm(plane[:3]), 1., atol=1e-5)
                or not finite(ground_z)):
            raise Unavailable("needs_geometry", "ground_alignment_missing_or_invalid")
        transformed = np.linalg.inv(self.T).T @ plane
        if not np.allclose(transformed, [0, 0, 1, -ground_z], atol=1e-4, rtol=0):
            raise Unavailable("needs_geometry", "ground_alignment_transform_inconsistent")
        evidence = p.get("evidence", {})
        if not isinstance(evidence, dict):
            raise Unavailable("needs_geometry", "geometry_evidence_missing_or_invalid")
        self.evidence_path = local_path(self.path.parent, evidence.get("path"))
        self.evidence_bytes = bounded_bytes(self.evidence_path, 1024 * 1024)
        if hashlib.sha256(self.evidence_bytes).hexdigest() != evidence.get("sha256"):
            raise Unavailable("needs_geometry", "geometry_evidence_hash_mismatch")
        proof = json.loads(self.evidence_bytes)
        # The evidence binds every profile field, including physical identity,
        # transform, surveyed ground height, intensity conversion and image path.
        if proof != {k: v for k, v in p.items() if k != "evidence"}:
            raise Unavailable("needs_geometry", "geometry_evidence_profile_mismatch")
        self.intensity = intensity = p.get("intensity", {})
        if (not isinstance(intensity, dict) or intensity.get("input_convention") != "raw_measured"
                or not finite(intensity.get("scale")) or intensity["scale"] <= 0
                or not finite(intensity.get("offset"))):
            raise Unavailable("needs_geometry", "intensity_conversion_unproven")
        if p.get("camera_input") != "undistort_raw_to_same_K":
            raise Unavailable("needs_geometry", "camera_preprocessing_unproven")
        if session is None:
            if not config.calibration_session:
                raise Unavailable("needs_geometry", "explicit_calibration_session_required")
            session = load_session(config.calibration_session)
        if not isinstance(session, CalibrationSession):
            raise Unavailable("needs_geometry", "calibration_session_type_invalid")
        self.session = session
        self.authorize()

    def current(self):
        try:
            return (self.session.is_current()
                    and hashlib.sha256(bounded_bytes(self.path, 1024 * 1024)).hexdigest() == self.digest
                    and bounded_bytes(self.evidence_path, 1024 * 1024) == self.evidence_bytes)
        except (OSError, ValueError):
            return False

    def authorize(self):
        p, session, lid = self.profile, self.session, self.config.lidar_id
        if not self.current():
            raise Unavailable("needs_geometry", "geometry_or_session_stale")
        if session.measurement_scope("cam1", lid) != "local_direct":
            raise Unavailable("needs_geometry", "cam1_direct_pair_required")
        errors = session.measurement_errors("cam1", lid)
        if errors:
            raise Unavailable("needs_geometry", "cam1_pair_unauthorized:" + ",".join(errors))
        self.camera = cam = session.cameras["cam1"]
        camera_binding = dict(serial=cam.serial, width=cam.width, height=cam.height, orientation=cam.orientation)
        profile = session.lidars[lid]
        lidar_binding = dict(lidar_id=lid, serial=profile["serial"], frame_id=profile["frame"])
        if p.get("camera") != camera_binding or p.get("lidar") != lidar_binding or cam.orientation != "raw":
            raise Unavailable("needs_geometry", "geometry_sensor_binding_mismatch")
        self.camera_from_model = rigid(session.transform("cam1", lid)) @ np.linalg.inv(self.T)

    def validate_inputs(self, request, metadata):
        self.authorize()
        p = self.profile
        if any(request.get(k) != v for k, v in p["camera"].items() if k != "orientation") or request.get("camera") != "cam1":
            raise Unavailable("needs_input", "camera_identity_or_geometry_mismatch")
        if any(metadata.get(k) != v for k, v in p["lidar"].items()):
            raise Unavailable("needs_input", "lidar_identity_or_frame_mismatch")

    def provenance(self):
        return dict(model_ref=self.profile["model_ref"], profile_sha256=self.digest,
                    measurement_method=self.profile["measurement_method"], qa_status=self.profile.get("qa_status"),
                    evidence_sha256=hashlib.sha256(self.evidence_bytes).hexdigest(),
                    session_id=self.session.session_id, session_sha256=self.session.provenance.get("session_sha256"),
                    measurement_scope="local_direct", camera="cam1", lidar_id=self.config.lidar_id,
                    T_model_from_lidar=self.T.tolist(), ground_alignment=self.profile["ground_alignment"])

    def project_boxes(self, boxes):
        self.authorize()
        projected = []
        for index, (x, y, z, dx, dy, dz, yaw) in enumerate(boxes):
            corners = np.array([[sx * dx / 2, sy * dy / 2, sz * dz]
                                for sz in (0, 1) for sy in (-1, 1) for sx in (-1, 1)])
            c, s = np.cos(yaw), np.sin(yaw)
            corners = corners @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]).T + [x, y, z]
            camera = corners @ self.camera_from_model[:3, :3].T + self.camera_from_model[:3, 3]
            # Conservative: boxes crossing the camera plane are omitted.
            if (camera[:, 2] <= .05).any():
                continue
            pixels = project_pixels(camera, self.camera.K, self.camera.D)
            if np.isfinite(pixels).all():
                projected.append(dict(box_index=index, corners_uv=pixels.tolist()))
        return dict(camera="cam1", serial=self.camera.serial, width=self.camera.width,
                    height=self.camera.height, orientation="raw", boxes=projected,
                    provenance=self.provenance())
