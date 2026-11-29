#!/usr/bin/env python3
"""Prune imports in the dated L/CL working copy, without importing ML packages.

Run from any directory with Python 3.12. Only the working bundle and its sibling
runtime-patch-provenance.json may be written. The immutable bundle, original
manifest, model calculations, config, weights, and MMCV are never patched.
"""
import argparse
import ast
import hashlib
import json
import os
from pathlib import Path
import stat
import tempfile


REPO = Path(__file__).resolve().parents[2]
ORIGINAL = Path("data/bev/bundles/20261105/bev_vehicle_bundle")
WORKING = Path("data/bev/workspaces/20261105/bev_vehicle_bundle")
PROVENANCE = WORKING.parent / "runtime-patch-provenance.json"
MANIFEST_SHA256 = "d86e88724c586fe3b0fe7e09621d5819c6a79802cd1b6e7b3c63bb3c0ac43923"
HEADER = "# Copyright (c) OpenMMLab. All rights reserved.\n# Deployment copy: bounded L/CL imports only.\n"

# These exports cover the unchanged model constructors, including the head's
# training utilities. Leaf implementation files are deliberately not rewritten.
INITIALIZERS = {
    "": """from .backbones import SECOND
from .necks import SECONDFPN
from .voxel_encoders import PillarFeatureNet
from .middle_encoders import PointPillarsScatter
from .dense_heads import Anchor3DHead
__all__ = ['SECOND', 'SECONDFPN', 'PillarFeatureNet', 'PointPillarsScatter', 'Anchor3DHead']
""",
    "backbones/": "from .second import SECOND\n__all__ = ['SECOND']\n",
    "necks/": "from .second_fpn import SECONDFPN\n__all__ = ['SECONDFPN']\n",
    "middle_encoders/": "from .pillar_scatter import PointPillarsScatter\n__all__ = ['PointPillarsScatter']\n",
    "voxel_encoders/": "from .pillar_encoder import PillarFeatureNet\n__all__ = ['PillarFeatureNet']\n",
    "dense_heads/": "from .anchor3d_head import Anchor3DHead\n__all__ = ['Anchor3DHead']\n",
    "data_preprocessors/": "__all__ = []\n",
    "layers/": """from .box3d_nms import (aligned_3d_nms, box3d_multiclass_nms, circle_nms,
                        nms_bev, nms_normal_bev)
__all__ = ['aligned_3d_nms', 'box3d_multiclass_nms', 'circle_nms', 'nms_bev', 'nms_normal_bev']
""",
    "task_modules/": """from .anchor import AlignedAnchor3DRangeGenerator, Anchor3DRangeGenerator
from .assigners import Max3DIoUAssigner
from .coders import DeltaXYZWLHRBBoxCoder
from .samplers import PseudoSampler
__all__ = ['AlignedAnchor3DRangeGenerator', 'Anchor3DRangeGenerator',
           'Max3DIoUAssigner', 'DeltaXYZWLHRBBoxCoder', 'PseudoSampler']
""",
    "task_modules/coders/": "from .delta_xyzwhlr_bbox_coder import DeltaXYZWLHRBBoxCoder\n__all__ = ['DeltaXYZWLHRBBoxCoder']\n",
    # pseudosample.py imports these two names back from its parent package.
    "task_modules/samplers/": """from mmdet.models.task_modules.samplers import BaseSampler, SamplingResult
from .pseudosample import PseudoSampler
__all__ = ['BaseSampler', 'SamplingResult', 'PseudoSampler']
""",
}
REGISTRATION = '''"""Register real L/CL modules; do not load datasets, engine, or evaluation."""
from mmengine.registry import init_default_scope


def register_lcl_modules():
    # MMDetection remains eager: supplies ResNet/FPN and the original losses.
    import mmdet.models  # noqa: F401
    import mmdet3d.models  # noqa: F401
    init_default_scope('mmdet3d')
'''
DATA_SOURCE = "source/projects/mmbev/data.py"
PRESERVED = (
    DATA_SOURCE,
    "source/projects/mmbev/geometry.py",
    "configs/original_resolved.py",
    "runtime/components.py",
    "source/mmdet3d/registry.py",
    "source/mmdet3d/models/backbones/second.py",
    "source/mmdet3d/models/necks/second_fpn.py",
    "source/mmdet3d/models/voxel_encoders/pillar_encoder.py",
    "source/mmdet3d/models/voxel_encoders/utils.py",
    "source/mmdet3d/models/middle_encoders/pillar_scatter.py",
    "source/mmdet3d/models/data_preprocessors/voxelize.py",
    "source/mmdet3d/models/dense_heads/anchor3d_head.py",
    "source/mmdet3d/models/dense_heads/base_3d_dense_head.py",
    "source/mmdet3d/models/dense_heads/train_mixins.py",
    "source/mmdet3d/models/layers/box3d_nms.py",
)


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def source_segment(source, node):
    """Retain decorators and the original formatting of extracted definitions."""
    start = min([node.lineno] + [d.lineno for d in getattr(node, "decorator_list", [])])
    return "".join(source.splitlines(keepends=True)[start - 1:node.end_lineno])


def extract_preprocessing(source, *, correct_metadata=True):
    chunks = ['"""Runtime preprocessing extracted verbatim from projects.mmbev.data."""\n']
    found = set()
    for node in ast.parse(source).body:
        if isinstance(node, (ast.Import, ast.ImportFrom)):
            module = getattr(node, "module", None)
            if module in {"mmdet3d.datasets.vod_dataset", "mmengine.dataset",
                          "mmengine.dataset.base_dataset"}:
                continue
            if module == "mmdet3d.registry":
                chunks.append("from mmdet3d.registry import MODELS, TRANSFORMS\n")
            elif module == "geometry" and node.level == 1:
                chunks.append("from projects.mmbev.geometry import augmentation_matrix, transform_xyz\n")
            else:
                chunks.append(source_segment(source, node))
        elif isinstance(node, ast.Assign) and any(
                isinstance(t, ast.Name) and t.id == "MODES" for t in node.targets):
            chunks.append(source_segment(source, node))
            found.add("MODES")
        elif isinstance(node, ast.ClassDef) and node.name in {
                "LoadMMBeVFrame", "MMBeVDataPreprocessor"}:
            chunks.append(source_segment(source, node))
            found.add(node.name)
    if found != {"MODES", "LoadMMBeVFrame", "MMBeVDataPreprocessor"}:
        raise ValueError("Unexpected preprocessing definitions")
    content = "\n".join(chunks)
    if correct_metadata:
        # This is a tracing-only correction. The original loader reads LiDAR
        # tensors through load_points('lidar', 4), independently of this field.
        before = 'lidar_path=record["paths"]["radar"],'
        after = 'lidar_path=record["paths"]["lidar"],'
        if content.count(before) != 1:
            raise ValueError("Unexpected lidar_path metadata anchor")
        content = content.replace(before, after)
        content = content.replace(
            "Runtime preprocessing extracted verbatim from projects.mmbev.data.",
            "Runtime preprocessing from projects.mmbev.data; tracing metadata corrected.")
    return content.encode()


def build_patch(originals):
    changes = {
        f"source/mmdet3d/models/{name}__init__.py": (HEADER + body).encode()
        for name, body in INITIALIZERS.items()
    }
    source = originals["runtime/runtime.py"].decode()
    replacements = {
        "from mmdet3d.utils import register_all_modules":
            "from .registration import register_lcl_modules",
        "from projects.mmbev.data import LoadMMBeVFrame, MMBeVDataPreprocessor":
            "from .preprocessing import LoadMMBeVFrame, MMBeVDataPreprocessor",
        "        register_all_modules()": "        register_lcl_modules()",
    }
    for before, after in replacements.items():
        if source.count(before) != 1:
            raise ValueError(f"Unexpected runtime anchor: {before}")
        source = source.replace(before, after)
    changes["runtime/runtime.py"] = source.encode()
    changes["runtime/preprocessing.py"] = extract_preprocessing(originals[DATA_SOURCE].decode())
    changes["runtime/registration.py"] = REGISTRATION.encode()
    for path, content in changes.items():
        ast.parse(content, filename=path)
    return changes


def bounded_path(repo, relative):
    """Reject symlinks, including ancestors, before any reads or writes."""
    path = repo / relative
    for part in (path, *path.parents):
        if part == repo:
            break
        if part.is_symlink():
            raise ValueError(f"Symlink is outside the patch contract: {part}")
    if not path.resolve().is_relative_to(repo):
        raise ValueError(f"Path escapes repository: {path}")
    return path


def atomic_write(path, content):
    mode = stat.S_IMODE(path.stat().st_mode) if path.exists() else 0o644
    fd, temporary = tempfile.mkstemp(prefix=".runtime-patch-", dir=path.parent)
    try:
        with os.fdopen(fd, "wb") as stream:
            stream.write(content)
        os.chmod(temporary, mode)
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def patch_runtime(repo=REPO, *, check=False):
    repo = Path(repo).resolve()
    original = bounded_path(repo, ORIGINAL)
    working = bounded_path(repo, WORKING)
    manifest_bytes = bounded_path(repo, ORIGINAL / "manifest.json").read_bytes()
    if sha256(manifest_bytes) != MANIFEST_SHA256:
        raise ValueError("Immutable source manifest differs from the pinned bundle")
    if bounded_path(repo, WORKING / "manifest.json").read_bytes() != manifest_bytes:
        raise ValueError("Working manifest differs from the immutable source manifest")
    manifest = {item["path"]: item for item in json.loads(manifest_bytes)["files"]}
    replaced = [f"source/mmdet3d/models/{name}__init__.py" for name in INITIALIZERS]
    originals = {}
    for relative in [*replaced, "runtime/runtime.py", *PRESERVED]:
        content = bounded_path(repo, ORIGINAL / relative).read_bytes()
        item = manifest[relative]
        if sha256(content) != item["sha256"] or len(content) != item["bytes"]:
            raise ValueError(f"Immutable source hash mismatch: {relative}")
        originals[relative] = content
    changes = build_patch(originals)
    # Permit migration only from our exact v1 extraction, never arbitrary edits.
    legacy_preprocessing = extract_preprocessing(originals[DATA_SOURCE].decode(),
                                                 correct_metadata=False)
    pending, records = {}, []
    # Complete every precondition before writing anything, including provenance.
    for relative, after in changes.items():
        target = bounded_path(repo, WORKING / relative)
        before = originals.get(relative)
        current = target.read_bytes() if target.exists() else None
        legacy = relative == "runtime/preprocessing.py" and current == legacy_preprocessing
        if current != before and current != after and not legacy:
            raise ValueError(f"Unexpected working-copy content: {relative}")
        if current != after:
            pending[relative] = after
        records.append(dict(path=relative, action="create" if before is None else "replace",
                            before_sha256=sha256(before) if before is not None else None,
                            after_sha256=sha256(after)))
    for relative in PRESERVED:
        if bounded_path(repo, WORKING / relative).read_bytes() != originals[relative]:
            raise ValueError(f"Protected calculation/input changed: {relative}")
    provenance_path = bounded_path(repo, PROVENANCE)
    metadata_line = next(n for n, line in enumerate(originals[DATA_SOURCE].decode().splitlines(), 1)
                         if 'lidar_path=record["paths"]["radar"],' in line)
    report = dict(schema_version=2, patch="bev-lcl-runtime-imports-v2",
                  patcher_sha256=sha256(Path(__file__).read_bytes()),
                  source_manifest_sha256=MANIFEST_SHA256,
                  original_bundle=str(ORIGINAL), working_bundle=str(WORKING),
                  files=records,
                  semantic_changes=[dict(
                      id="lidar-path-tracing", file="runtime/preprocessing.py",
                      original_source=DATA_SOURCE, original_line=metadata_line,
                      field="data_samples.metainfo.lidar_path",
                      before='record["paths"]["radar"]', after='record["paths"]["lidar"]',
                      scope="tracing metadata only; tensor loading and model calculations unchanged",
                      previous_generated_sha256=sha256(legacy_preprocessing))],
                  preserved_sha256={p: sha256(originals[p]) for p in PRESERVED},
                  validation=dict(python_ast=True, runtime_imports=False,
                                  model_inference=False, mmcv_modified=False))
    if not check:
        for relative, content in pending.items():
            atomic_write(working / relative, content)
        encoded = (json.dumps(report, indent=2, sort_keys=True) + "\n").encode()
        if not provenance_path.exists() or provenance_path.read_bytes() != encoded:
            atomic_write(provenance_path, encoded)
    return dict(check_only=check, pending_files=list(pending),
                provenance=str(PROVENANCE), **report)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Validate and show pending paths without writing")
    args = parser.parse_args()
    try:
        result = patch_runtime(check=args.check)
    except (OSError, ValueError, KeyError, SyntaxError) as exc:
        parser.exit(1, f"Runtime patch refused: {exc}\n")
    print(json.dumps(result, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
