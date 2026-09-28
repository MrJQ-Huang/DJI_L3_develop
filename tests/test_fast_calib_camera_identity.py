"""Pure metadata checks: no camera SDK, ROS, GUI, or hardware is required."""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from tools.cam1_at128p.camera_identity import (
    resolve_camera_identity,
    target_frame_for_serial,
    validate_capture_session,
)


class FastCalibCameraIdentityTest(unittest.TestCase):
    CAM1 = "DB2189859"
    CAM2 = "DB2189878"

    def setUp(self):
        self.temporary = TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.session = Path(self.temporary.name) / "session"
        self.session.mkdir()

    def scene(self, name="scene_001", *, image=None, capture=None):
        path = self.session / name
        path.mkdir()
        for filename, metadata in (
            ("image.json", image),
            ("capture_result.json", capture),
        ):
            if metadata is not None:
                (path / filename).write_text(json.dumps(metadata), encoding="utf-8")
        return path

    def assert_identity(self, result, serial, frame, *, verified=True):
        self.assertEqual(result["camera_serial"], serial)
        self.assertEqual(result["target_frame"], frame)
        self.assertIs(result["identity_verified"], verified)
        self.assertIsInstance(result["identity_notes"], list)
        if not verified:
            self.assertTrue(result["identity_notes"])

    def geometry_intrinsics(self):
        return {
            "camera_serial": self.CAM2,
            "camera_model": "MV-CS023-10GC",
            "image_size": [1920, 1200],
            "camera_settings": {
                "OffsetX": 0,
                "OffsetY": 0,
                "BinningHorizontal": 1,
                "BinningVertical": 1,
                "DecimationHorizontal": 1,
                "DecimationVertical": 1,
            },
        }

    def geometry_image(self):
        intrinsics = self.geometry_intrinsics()
        return {
            "camera_serial": self.CAM2,
            "camera_model": intrinsics["camera_model"],
            "frame": {"width": 1920, "height": 1200},
            "settings": intrinsics["camera_settings"].copy(),
        }

    def test_cam2_uses_verified_metadata_and_its_own_target_frame(self):
        scenes = [
            self.scene(image={"camera_serial": self.CAM2}),
            self.scene("scene_002", capture={"serial": self.CAM2}),
        ]
        result = resolve_camera_identity(scenes, {"camera_serial": self.CAM2})
        self.assert_identity(result, self.CAM2, "camera_DB2189878_optical_frame")

    def test_cam1_preserves_legacy_target_frame_with_verified_identity(self):
        scene = self.scene(image={"camera_serial": self.CAM1})
        result = resolve_camera_identity([scene], {"camera_serial": self.CAM1})
        self.assert_identity(result, self.CAM1, "cam1_optical_frame")

    def test_serial_alias_is_accepted_in_scene_and_intrinsics(self):
        scene = self.scene(image={"serial": self.CAM2})
        result = resolve_camera_identity([scene], {"serial": self.CAM2})
        self.assert_identity(result, self.CAM2, "camera_DB2189878_optical_frame")

    def test_matching_metadata_sources_and_selection_are_verified(self):
        scene = self.scene(
            image={"camera_serial": self.CAM2, "serial": self.CAM2},
            capture={"camera_serial": self.CAM2},
        )
        result = resolve_camera_identity(
            [scene], {"camera_serial": self.CAM2}, serial=self.CAM2
        )
        self.assert_identity(result, self.CAM2, "camera_DB2189878_optical_frame")

    def test_one_identity_source_per_scene_is_sufficient(self):
        scene = self.scene(image={}, capture={"serial": self.CAM2})
        result = resolve_camera_identity([scene], {"camera_serial": self.CAM2})
        self.assertIs(result["identity_verified"], True)

    def test_scenes_from_different_cameras_are_rejected(self):
        scenes = [
            self.scene(image={"camera_serial": self.CAM1}),
            self.scene("scene_002", capture={"camera_serial": self.CAM2}),
        ]
        with self.assertRaises(RuntimeError):
            resolve_camera_identity(scenes, {"camera_serial": self.CAM1})

    def test_intrinsic_camera_mismatch_is_rejected(self):
        scene = self.scene(image={"camera_serial": self.CAM2})
        with self.assertRaises(RuntimeError):
            resolve_camera_identity([scene], {"camera_serial": self.CAM1})

    def test_selected_camera_mismatch_is_rejected(self):
        scene = self.scene(image={"camera_serial": self.CAM2})
        with self.assertRaises(RuntimeError):
            resolve_camera_identity(
                [scene], {"camera_serial": self.CAM2}, serial=self.CAM1
            )

    def test_conflicting_scene_metadata_files_are_rejected(self):
        scene = self.scene(
            image={"camera_serial": self.CAM1},
            capture={"camera_serial": self.CAM2},
        )
        with self.assertRaises(RuntimeError):
            resolve_camera_identity([scene], {"camera_serial": self.CAM1})

    def test_conflicting_identity_fields_are_rejected(self):
        scene = self.scene(image={"camera_serial": self.CAM1, "serial": self.CAM2})
        with self.assertRaises(RuntimeError):
            resolve_camera_identity([scene], {"camera_serial": self.CAM1})

    def test_missing_scene_identity_is_rejected_by_default(self):
        scene = self.scene(image={"width": 1920})
        with self.assertRaises(RuntimeError):
            resolve_camera_identity([scene], {"camera_serial": self.CAM2})

    def test_missing_intrinsic_identity_is_rejected_by_default(self):
        scene = self.scene(image={"camera_serial": self.CAM2})
        with self.assertRaises(RuntimeError):
            resolve_camera_identity([scene], {"camera_matrix": []})

    def test_explicit_serial_alone_does_not_allow_missing_identity(self):
        scene = self.scene(image={})
        with self.assertRaises(RuntimeError):
            resolve_camera_identity([scene], {}, serial=self.CAM2)

    def test_legacy_override_requires_explicit_serial(self):
        scene = self.scene(image={"camera_serial": self.CAM2})
        with self.assertRaises(RuntimeError):
            resolve_camera_identity([scene], {}, allow_legacy_identity=True)

    def test_explicit_legacy_override_marks_missing_identity_unverified(self):
        scene = self.scene(image={})
        result = resolve_camera_identity(
            [scene], {}, serial=self.CAM1, allow_legacy_identity=True
        )
        self.assert_identity(result, self.CAM1, "cam1_optical_frame", verified=False)

    def test_legacy_override_does_not_bypass_known_identity_conflicts(self):
        scene = self.scene(
            image={"camera_serial": self.CAM1}, capture={"serial": self.CAM2}
        )
        with self.assertRaises(RuntimeError):
            resolve_camera_identity(
                [scene], {}, serial=self.CAM1, allow_legacy_identity=True
            )

    def test_legacy_override_does_not_bypass_intrinsic_conflict(self):
        scene = self.scene(image={})
        with self.assertRaises(RuntimeError):
            resolve_camera_identity(
                [scene], {"camera_serial": self.CAM2},
                serial=self.CAM1, allow_legacy_identity=True,
            )

    def test_directory_name_is_not_used_as_camera_identity(self):
        scene = self.scene(f"cam1_{self.CAM1}", image={})
        with self.assertRaises(RuntimeError):
            resolve_camera_identity([scene], {"camera_serial": self.CAM1})

    def test_directory_name_does_not_override_verified_metadata(self):
        scene = self.scene(f"cam1_{self.CAM1}", image={"serial": self.CAM2})
        result = resolve_camera_identity([scene], {"serial": self.CAM2})
        self.assert_identity(result, self.CAM2, "camera_DB2189878_optical_frame")

    def test_matching_geometry_in_every_scene_is_accepted(self):
        scenes = [
            self.scene(image=self.geometry_image()),
            self.scene("scene_002", image=self.geometry_image()),
        ]
        result = resolve_camera_identity(scenes, self.geometry_intrinsics())
        self.assert_identity(result, self.CAM2, "camera_DB2189878_optical_frame")

    def test_second_scene_camera_model_conflict_is_rejected(self):
        second = self.geometry_image()
        second["camera_model"] = "OTHER-CAMERA-MODEL"
        scenes = [
            self.scene(image=self.geometry_image()),
            self.scene("scene_002", image=second),
        ]
        with self.assertRaises(RuntimeError):
            resolve_camera_identity(scenes, self.geometry_intrinsics())

    def test_second_scene_resolution_conflict_is_rejected(self):
        second = self.geometry_image()
        second["frame"] = {"width": 960, "height": 600}
        scenes = [
            self.scene(image=self.geometry_image()),
            self.scene("scene_002", image=second),
        ]
        with self.assertRaises(RuntimeError):
            resolve_camera_identity(scenes, self.geometry_intrinsics())

    def test_flat_intrinsic_image_dimensions_are_checked(self):
        intrinsics = self.geometry_intrinsics()
        intrinsics["image_width"], intrinsics["image_height"] = intrinsics.pop("image_size")
        scene = self.scene(image=self.geometry_image())
        result = resolve_camera_identity([scene], intrinsics)
        self.assertIs(result["identity_verified"], True)
        intrinsics["image_height"] = 600
        with self.assertRaises(RuntimeError):
            resolve_camera_identity([scene], intrinsics)

    def test_second_scene_offset_binning_and_decimation_conflicts_are_rejected(self):
        first = self.scene(image=self.geometry_image())
        for index, key in enumerate(self.geometry_intrinsics()["camera_settings"], start=2):
            with self.subTest(setting=key):
                second = self.geometry_image()
                second["settings"][key] += 1
                scene = self.scene(f"scene_{index:03d}", image=second)
                with self.assertRaises(RuntimeError):
                    resolve_camera_identity([first, scene], self.geometry_intrinsics())

    def test_missing_geometry_does_not_invalidate_verified_identity(self):
        scene = self.scene(image={"camera_serial": self.CAM2})
        result = resolve_camera_identity([scene], self.geometry_intrinsics())
        self.assertIs(result["identity_verified"], True)
        scene = self.scene("scene_002", image=self.geometry_image())
        result = resolve_camera_identity([scene], {"camera_serial": self.CAM2})
        self.assertIs(result["identity_verified"], True)

    def test_legacy_override_does_not_bypass_known_geometry_conflicts(self):
        conflicting_images = []
        image = self.geometry_image()
        image["camera_model"] = "OTHER-CAMERA-MODEL"
        conflicting_images.append(image)
        image = self.geometry_image()
        image["frame"]["width"] = 960
        conflicting_images.append(image)
        image = self.geometry_image()
        image["settings"]["OffsetY"] = 8
        conflicting_images.append(image)
        for index, image in enumerate(conflicting_images, start=1):
            with self.subTest(conflict=index):
                image.pop("camera_serial")
                scene = self.scene(f"scene_{index:03d}", image=image)
                with self.assertRaises(RuntimeError):
                    resolve_camera_identity(
                        [scene], self.geometry_intrinsics(),
                        serial=self.CAM2, allow_legacy_identity=True,
                    )

    def test_legacy_override_accepts_matching_geometry_but_not_as_verified(self):
        image = self.geometry_image()
        image.pop("camera_serial")
        scene = self.scene(image=image)
        result = resolve_camera_identity(
            [scene], self.geometry_intrinsics(),
            serial=self.CAM2, allow_legacy_identity=True,
        )
        self.assert_identity(
            result, self.CAM2, "camera_DB2189878_optical_frame", verified=False
        )

    def test_target_frame_accepts_safe_serials_only(self):
        self.assertEqual(target_frame_for_serial(self.CAM1), "cam1_optical_frame")
        self.assertEqual(
            target_frame_for_serial("CAM_2-A"), "camera_CAM_2-A_optical_frame"
        )
        for serial in ("", "../cam2", "cam/2", "cam 2", "cam;2", "相机2"):
            with self.subTest(serial=serial), self.assertRaises(RuntimeError):
                target_frame_for_serial(serial)

    def test_empty_capture_session_is_allowed(self):
        validate_capture_session(self.session, self.CAM2)

    def test_existing_capture_session_with_matching_identity_is_allowed(self):
        self.scene(image={"camera_serial": self.CAM2})
        self.scene("scene_002", capture={"serial": self.CAM2})
        validate_capture_session(self.session, self.CAM2)

    def test_capture_session_for_another_camera_is_rejected(self):
        self.scene(image={"camera_serial": self.CAM1})
        with self.assertRaises(RuntimeError):
            validate_capture_session(self.session, self.CAM2)

    def test_capture_session_with_unknown_scene_identity_is_rejected(self):
        self.scene(image={"camera_serial": self.CAM2})
        self.scene("scene_002", image={})
        with self.assertRaises(RuntimeError):
            validate_capture_session(self.session, self.CAM2)

    def test_capture_session_with_conflicting_metadata_is_rejected(self):
        self.scene(
            image={"camera_serial": self.CAM2},
            capture={"camera_serial": self.CAM1},
        )
        with self.assertRaises(RuntimeError):
            validate_capture_session(self.session, self.CAM2)


if __name__ == "__main__":
    unittest.main()
