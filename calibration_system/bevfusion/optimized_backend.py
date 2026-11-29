"""Explicitly qualified runtime optimization; original model assets stay intact."""
import hashlib
import json
from pathlib import Path

from .config import ROOT


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def signature(path):
    s=Path(path).stat()
    return s.st_dev,s.st_ino,s.st_size,s.st_mtime_ns,s.st_ctime_ns


def validate_runtime_optimization(config, mode):
    path=Path(config.runtime_optimization_manifest).resolve()
    if not path.is_relative_to(ROOT/'data/bevfusion/artifacts'):
        raise ValueError('runtime optimization manifest must be in isolated artifacts')
    report=json.loads(path.read_text())
    if (report.get('schema')!='agps-bevfusion-runtime-optimization-admission-v1'
        or report.get('variant')!='fast-voxel-tf32' or mode not in report.get('supported_modes',[])
        or report.get('accuracy_improvement_accepted')is not False
        or report.get('geometry_profile_sha256')!=digest(config.geometry_profile)
        or report.get('model_manifest_sha256')!=digest(config.model_manifest)):
        raise ValueError('runtime optimization identity/scope mismatch')
    bound={str(path):signature(path)}
    for group in ('source_files','evidence'):
        refs=report.get(group)
        if not isinstance(refs,list)or not refs:raise ValueError('runtime optimization evidence required')
        for ref in refs:
            relative=Path(ref['path']);p=(ROOT/relative).resolve()
            if relative.is_absolute()or not p.is_relative_to(ROOT)or digest(p)!=ref['sha256']:
                raise ValueError('runtime optimization binding changed:'+str(relative))
            bound[str(p)]=signature(p)
    required={'calibration_system/bevfusion/fast_voxel.py','calibration_system/bevfusion/performance.py',
              'calibration_system/bevfusion/optimized_backend.py','calibration_system/bevfusion/backend.py',
              'calibration_system/bevfusion/runtime_profile.py'}
    if not required<={r['path']for r in report['source_files']}:
        raise ValueError('runtime optimization source coverage incomplete')
    exact=report.get('exact_voxel_evidence')
    if exact not in report['evidence']:raise ValueError('exact voxel evidence must be bound')
    voxel=json.loads((ROOT/exact['path']).read_text())
    if not voxel.get('passed')or not voxel.get('arrays_bitwise_identical'):
        raise ValueError('exact voxel qualification failed')
    exact_source='calibration_system/bevfusion/fast_voxel.py'
    if (not voxel.get('sources_unchanged')or voxel.get('source_hashes',{}).get(exact_source)!=digest(ROOT/exact_source)):
        raise ValueError('exact voxel implementation differs from qualified source')
    evidence=report.get('mode_evidence',{}).get(mode)
    if evidence not in report['evidence']:raise ValueError('mode regression evidence must be bound')
    proof=json.loads((ROOT/evidence['path']).read_text())
    if (not proof.get('completed')or not proof.get('optimization_regression_passed')or proof.get('mode')!=mode
        or proof.get('variant')!=report['variant']or not proof.get('sources_unchanged')):
        raise ValueError('runtime candidate regression failed')
    manifest=json.loads(Path(config.model_manifest).read_text())
    expected_checkpoint=manifest['models'][mode]['checkpoint']['sha256']
    session=Path(config.calibration_session)
    if session.is_dir():session=session/'session.json'
    contract=dict(geometry_profile_sha256=digest(config.geometry_profile),
        calibration_session_sha256=digest(session),model_manifest_sha256=digest(config.model_manifest),
        cl_image_policy=config.cl_image_policy if mode=='CL'else None,
        lidar_id=config.lidar_id,temporal_scope='single_complete_scan')
    if proof.get('checkpoint_sha256')!=expected_checkpoint or proof.get('input_contract')!=contract:
        raise ValueError('runtime optimization checkpoint/image policy/calibration binding differs')
    for p in (config.geometry_profile,config.model_manifest,session):bound[str(p)]=signature(p)
    for name,value in proof.get('source_hashes',{}).items():
        p=ROOT/name
        if not p.resolve().is_relative_to(ROOT)or digest(p)!=value:
            raise ValueError('runtime comparison source has changed:'+name)
        bound[str(p)]=signature(p)
    return report,bound


class OptimizedBackend:
    def __init__(self,config,mode='L'):
        report,self.bound=validate_runtime_optimization(config,mode)
        from .backend import OfficialBackend
        from .performance import PrecisionExperiment
        self.base=OfficialBackend(config,mode)
        try:self.experiment=PrecisionExperiment(self.base,report['variant'])
        except Exception:self.base.close();raise
        self.mode=mode
        self.coverage=dict(self.base.coverage,tf32=True,tf32_scope='per_prediction_call',
            runtime_optimization=dict(variant=report['variant'],
            manifest_sha256=digest(config.runtime_optimization_manifest),
            exact_voxel_order_and_content=True,precision='TF32 for permitted FP32 matrix/convolution paths',
            regression_qualified=True,accuracy_improvement_accepted=False))

    def _current(self):
        if any(signature(p)!=expected for p,expected in self.bound.items()):
            raise ValueError('runtime optimization source/evidence changed; revalidate before use')

    def predict(self,*args,**kwargs):
        self._current()
        with self.experiment.context():return self.base.predict(*args,**kwargs)

    def predict_fixture(self):
        self._current()
        with self.experiment.context():return self.base.predict_fixture()

    def close(self):
        self.experiment.close();self.base.close()
