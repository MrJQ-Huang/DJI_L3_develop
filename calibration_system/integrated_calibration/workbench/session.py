"""Versioned session storage; raw data and result imports are never overwritten."""
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import uuid

from calibration_system.integrated_calibration.camera.bindings import VERIFIED_SERIALS
from calibration_system.integrated_calibration.camera.stereo_calibration import load_intrinsics
from calibration_system.integrated_calibration.lidar.devices import device_defaults

from ..paths import PROJECT_ROOT, RESOURCE_ROOT, DATA_ROOT, relocate_document, require_owned_session

ROOT = PROJECT_ROOT
DEFAULT_SESSION_ROOT = DATA_ROOT / "sessions"
CAMERAS = {f"cam{i}": s for i, s in enumerate(VERIFIED_SERIALS, 1)}
EDGES = [(f"cam{i}", f"cam{i % 10 + 1}") for i in range(1, 11)]
# Historical ordering first; every other local combination is independently solvable.
LASER_EDGES = [(camera, model, "primary") for camera in CAMERAS
               for model in ("AT128", "QT128")]



def stamp():
    return datetime.now().strftime("%Y%m%d_%H%M%S_%f")


def read_json(path):
    return relocate_document(path, json.loads(Path(path).read_text(encoding="utf-8")))


def digest(path):
    result = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            result.update(chunk)
    return result.hexdigest()


def source_fingerprints():
    return {str(p.relative_to(ROOT)): digest(p)
            for base in (RESOURCE_ROOT,)
            for p in base.rglob("*.py")}


def atomic_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile("w", dir=path.parent, suffix=".tmp",
                                         encoding="utf-8", delete=False) as stream:
            temporary = Path(stream.name)
            os.fchmod(stream.fileno(), 0o644)
            json.dump(value, stream, indent=2, ensure_ascii=False, allow_nan=False)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def lidar_defaults():
    return {model: dict(device_defaults(model), frame=f"{model.lower()}_lidar",
                       topic=f"/calibration/{model.lower()}/points")
            for model in ("AT128", "QT128")}


class Session:
    def __init__(self, folder, *, create=False):
        self.root = require_owned_session(folder)
        self.path = self.root / "session.json"
        self._disk_sha = None
        if create:
            self.root.mkdir(parents=True, exist_ok=True)
            if self.path.exists() or any(self.root.iterdir()):
                raise ValueError("新会话必须使用空目录")
            git = subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT,
                                 capture_output=True, text=True)
            self.data = dict(schema=1, id=uuid.uuid4().hex, created=stamp(), cameras=CAMERAS,
                             board=dict(inner_corners=[9, 6], square_mm=50.,
                                        size_m=[1.4, 1.],
                                        marker_size_m=.2, marker_center_m=[1.1, .7],
                                        hole_center_m=[.5, .4], hole_diameter_m=.24),
                             software_commit=git.stdout.strip(), lidar=lidar_defaults(),
                             intrinsics={}, stereo={}, laser={}, laser_edges={}, laser_active={}, reports=[], measurements=[],
                             visual=None)
            patch = subprocess.run(["git", "diff", "--binary", "HEAD"], cwd=ROOT,
                                   capture_output=True)
            (self.root / "software.patch").write_bytes(patch.stdout)
            self.data["software_files"] = source_fingerprints()
            self.save()
        else:
            original = self.path.read_bytes()
            self.data = relocate_document(self.path, json.loads(original))
            self._disk_sha = hashlib.sha256(original).hexdigest()
            if self.data.get("schema") != 1 or self.data.get("cameras") != CAMERAS:
                raise ValueError("会话版本或设备绑定与本机配置不一致")

    def save(self):
        from .dataset import operation_lock
        with operation_lock(self):
            current = digest(self.path) if self.path.exists() else None
            if hasattr(self, "_disk_sha") and current != self._disk_sha:
                raise ValueError("会话已由其他任务更新；请重新加载，未覆盖已有参数或结果")
            if os.geteuid() == 0 and self.root.is_relative_to(ROOT / "data"):
                owner = ROOT.stat()
                os.chown(self.root, owner.st_uid, owner.st_gid)
            atomic_json(self.path, self.data)
            self._disk_sha = digest(self.path)

    def folder(self, kind, device, role="train"):
        if role not in ("train", "validation"):
            raise ValueError("无效的数据角色")
        if kind == "laser":
            from .laser_registry import pair_key
            try:
                camera, model = device.split("_", 1)
                pair_key(camera, model)
            except (ValueError, AttributeError):
                raise ValueError("未知相机—雷达组合") from None
        if kind == "intrinsics" and device not in CAMERAS:
            raise ValueError("未知相机")
        path = self.root / kind / device / role
        path.mkdir(parents=True, exist_ok=True)
        return path

    def record(self, path):
        path = Path(path).resolve()
        return dict(path=str(path.relative_to(self.root)), sha256=digest(path))

    def resolve(self, record):
        path = (self.root / record["path"]).resolve()
        if not path.is_relative_to(self.root) or digest(path) != record["sha256"]:
            raise ValueError("归档文件缺失、被修改或越出会话目录")
        return path

    def archive(self, path, category):
        target = self.root / "results" / category / stamp() / Path(path).name
        target.parent.mkdir(parents=True)
        shutil.copy2(path, target)
        return self.record(target)

    def intrinsic(self, camera, *, require_current=False):
        """Read archives by default; numerical jobs explicitly require valid training inputs."""
        if camera not in self.data["intrinsics"]:
            raise ValueError(f"{camera} 尚未登记本轮内参")
        reference = self.data["intrinsics"][camera]
        path = self.resolve(reference)
        if require_current:
            from .dataset import result_dataset_current
            if not result_dataset_current(self, reference):
                raise ValueError(f"{camera} 内参训练数据已变化，请重新标定后再采集或求解")
        return path

    def import_intrinsic(self, camera, path):
        data, _, _ = load_intrinsics(path)
        if (data["camera_serial"] != CAMERAS[camera] or
                data["camera_model"] != "MV-CS023-10GC"):
            raise ValueError("内参设备身份不符")
        if float(data["square_mm"]) != self.data["board"]["square_mm"]:
            raise ValueError("内参棋盘格距与会话不一致")
        record = self.archive(path, f"intrinsics/{camera}")
        self.data["intrinsics"][camera] = record
        self.data["visual"] = None
        self.save()

    def import_stereo(self, first, second, path):
        if (first, second) not in EDGES:
            raise ValueError("不是已配置的相邻连接")
        data = read_json(path)
        if data.get("square_mm") != self.data["board"]["square_mm"]:
            raise ValueError("双目结果格距不符")
        for i, camera in enumerate((first, second), 1):
            entry = data[f"camera{i}"]
            current = read_json(self.intrinsic(camera))
            if entry["serial"] != CAMERAS[camera]:
                raise ValueError("双目结果设备或变换方向不符")
            if digest(entry["intrinsics"]) != digest(self.intrinsic(camera)):
                raise ValueError("双目结果使用的内参与当前版本不一致")
            if data[f"camera{i}_image_size"] != [current["image_width"], current["image_height"]]:
                raise ValueError("双目结果尺寸不符")
        if not data.get("pair_review", {}).get("accepted"):
            raise ValueError("双目配对审查未通过")
        from .geometry import stereo_transform
        stereo_transform(data)
        key = f"{first}_{second}"
        self.data["stereo"][key] = dict(result=self.archive(path, f"stereo/{key}"),
            intrinsics={c: self.data["intrinsics"][c].copy() for c in (first, second)})
        self.data["visual"] = None
        self.save()

    def current_stereo(self, *, allow_missing=False):
        results = {}
        for first, second in EDGES:
            key = f"{first}_{second}"
            entry = self.data["stereo"].get(key)
            if entry is None and allow_missing:
                continue
            if not entry or entry["intrinsics"] != {
                    c: self.data["intrinsics"].get(c) for c in (first, second)}:
                raise ValueError(f"{key} 缺失或其内参版本已过期")
            results[key] = read_json(self.resolve(entry["result"]))
        return results
