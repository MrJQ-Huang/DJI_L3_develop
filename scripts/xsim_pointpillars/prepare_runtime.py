"""Create an audited private source copy; preserve trained numerical modules."""
import hashlib
import json
from pathlib import Path
import shutil

ROOT = Path(__file__).resolve().parents[2]
BASE = ROOT / 'data/xsim_pointpillars'
SOURCE = BASE / 'source_job3999_20261126/XSIM_PointPillars_deploy_source/L4DR'
DEST = BASE / 'runtime/L4DR'

REGISTRIES = {
    'pcdet/datasets/__init__.py': 'from .dataset import DatasetTemplate\n',
    'pcdet/models/detectors/__init__.py': '''from .pointpillar import PointPillar
def build_detector(model_cfg, num_class, dataset):
    if model_cfg.NAME != 'PointPillar':
        raise ValueError('This runtime only enables the supplied PointPillar')
    return PointPillar(model_cfg=model_cfg, num_class=num_class, dataset=dataset)
''',
    'pcdet/models/backbones_2d/__init__.py': "from .base_bev_backbone import BaseBEVBackbone\n__all__ = {'BaseBEVBackbone': BaseBEVBackbone}\n",
    'pcdet/models/backbones_2d/map_to_bev/__init__.py': "from .pointpillar_scatter import PointPillarScatter\n__all__ = {'PointPillarScatter': PointPillarScatter}\n",
    'pcdet/models/backbones_3d/__init__.py': '__all__ = {}\n',
    'pcdet/models/backbones_3d/pfe/__init__.py': '__all__ = {}\n',
    'pcdet/models/backbones_3d/vfe/__init__.py': "from .pillar_vfe import PillarVFE\n__all__ = {'PillarVFE': PillarVFE}\n",
    'pcdet/models/dense_heads/__init__.py': "from .anchor_head_single import AnchorHeadSingle\n__all__ = {'AnchorHeadSingle': AnchorHeadSingle}\n",
    'pcdet/models/roi_heads/__init__.py': '__all__ = {}\n',
}


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def main():
    if DEST.exists():
        raise FileExistsError(f'Refusing to overwrite an existing runtime: {DEST}')
    shutil.copytree(SOURCE, DEST)
    changes = []
    for name, content in REGISTRIES.items():
        p = DEST / name
        before = digest(p)
        p.write_text(content)
        changes.append(dict(path=name, before=before, after=digest(p),
                            reason='Import only configured modules; no numerical model changes'))
    manifest = dict(source=str(SOURCE), runtime=str(DEST), changes=changes,
                    original_files={str(p.relative_to(SOURCE)): digest(p)
                                    for p in SOURCE.rglob('*') if p.is_file()})
    (DEST.parent / 'adaptations.json').write_text(json.dumps(manifest, indent=2) + '\n')
    print(DEST)


if __name__ == '__main__':
    main()
