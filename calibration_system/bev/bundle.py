"""Read fixture evidence from the original ZIP or extracted runtime workspace."""
import hashlib
import json
from pathlib import Path
import zipfile

from .protocol import Unavailable, bounded_bytes, local_path, validate_prediction


class Bundle:
    def __init__(self, config):
        self.root = Path(config.bundle_dir).resolve()
        self.zip_path = Path(config.bundle_zip)

    def read(self, relative, limit=1024 * 1024):
        if self.root.is_dir():
            return bounded_bytes(local_path(self.root, relative), limit)
        with zipfile.ZipFile(self.zip_path) as archive:
            info = archive.getinfo("bev_vehicle_bundle/" + relative)
            if info.file_size > limit:
                raise ValueError("bundle_member_exceeds_budget")
            with archive.open(info) as stream:
                value = stream.read(limit + 1)
            if len(value) > limit:
                raise ValueError("bundle_member_exceeds_budget")
            return value

    def golden(self, fixture_id, mode):
        prefix = "fixtures/" + fixture_id + "/"
        frame_bytes = self.read(prefix + "frame.json")
        reference_bytes = self.read(prefix + "reference_" + mode + ".json")
        manifest = json.loads(self.read("manifest.json"))
        from .backend import CHECKPOINT_SHA256
        if manifest.get("checkpoint_sha256") != CHECKPOINT_SHA256:
            raise ValueError("unexpected_fixture_checkpoint")
        files = {v["path"]: v for v in manifest["files"]}
        for relative, payload in ((prefix + "frame.json", frame_bytes),
                                  (prefix + "reference_" + mode + ".json", reference_bytes)):
            entry = files[relative]
            if entry["bytes"] != len(payload) or entry["sha256"] != hashlib.sha256(payload).hexdigest():
                raise ValueError("fixture_manifest_hash_mismatch")
        frame = json.loads(frame_bytes)
        if frame["mmbev"]["frame_id"] != fixture_id:
            raise ValueError("fixture_frame_identity_mismatch")
        prediction = validate_prediction(json.loads(reference_bytes))
        provenance = dict(kind="golden_reference", inference_executed=False,
                          frame_sha256=hashlib.sha256(frame_bytes).hexdigest(),
                          reference_sha256=hashlib.sha256(reference_bytes).hexdigest(),
                          frame_member=prefix + "frame.json", reference_member=prefix + "reference_" + mode + ".json",
                          bundle=str(self.root if self.root.is_dir() else self.zip_path),
                          source_provenance=json.loads(self.read(prefix + "source_provenance.json")),
                          checkpoint_sha256=CHECKPOINT_SHA256,
                          notice="Recorded server reference output; sample capture timestamp is unknown.")
        return prediction, provenance

    def fixture(self, fixture_id, config):
        """Verify raw fixture files before allowing the bundle's GPU loader."""
        if not self.root.is_dir():
            raise Unavailable("model_unavailable", "fixture_inference_requires_extracted_bundle")
        prefix = "fixtures/" + fixture_id + "/"
        manifest = json.loads(self.read("manifest.json"))
        from .backend import CHECKPOINT_SHA256
        if manifest.get("checkpoint_sha256") != CHECKPOINT_SHA256:
            raise ValueError("unexpected_fixture_checkpoint")
        files = {v["path"]: v for v in manifest["files"]}
        verified = {}
        for name in ("frame.json", "lidar.bin", "image.jpg", "source_provenance.json"):
            member = prefix + name
            payload = self.read(member, config.max_file_bytes)
            entry = files[member]
            digest = hashlib.sha256(payload).hexdigest()
            if len(payload) != entry["bytes"] or digest != entry["sha256"]:
                raise ValueError("fixture_manifest_hash_mismatch:" + name)
            verified[name] = digest
            if name == "frame.json":
                record = json.loads(payload)
            elif name == "lidar.bin":
                if len(payload) % 16 or not 0 < len(payload) // 16 <= config.max_points:
                    raise ValueError("fixture_point_budget_or_layout_invalid")
            elif name == "image.jpg":
                from ..perception.runtime.image_header import encoded_image_dimensions
                width, height = encoded_image_dimensions(payload)
                if width * height > config.max_pixels:
                    raise ValueError("fixture_image_exceeds_pixel_budget")
        if (record["mmbev"]["frame_id"] != fixture_id
                or record["mmbev"]["paths"]["lidar"] != "lidar.bin"
                or record["mmbev"]["paths"]["image"] != "image.jpg"):
            raise ValueError("fixture_frame_identity_or_paths_mismatch")
        provenance = dict(kind="fixture_inference", inference_executed=False,
                          frame_member=prefix + "frame.json", bundle=str(self.root),
                          verified_files=verified, checkpoint_sha256=CHECKPOINT_SHA256,
                          notice="Model inference on a recorded dataset fixture; capture timestamp unknown.")
        return local_path(self.root, prefix + "frame.json"), provenance
