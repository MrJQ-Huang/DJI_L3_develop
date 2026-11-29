"""Strict, optional, experimental pedestrian-head weight adapter.

This is a model change learned from weak 2D supervision, never a display-score
multiplier or 3D accuracy certification. The frozen source checkpoint remains
mandatory. Native inference libraries are deliberately not imported here.
"""
import hashlib
import io
import json
from pathlib import Path
import zipfile

import numpy as np

CHECKPOINT_SHA256 = '3103e01c9d4173ac8d1959ffe8a4cb6523b63210fe80f8d25de715b64352297d'
ROOT = Path(__file__).resolve().parents[2]
CLASSES = ['Pedestrian', 'Cyclist', 'Car']
FIXTURES = {'00000', '00200', '04673', '05073', '08385'}


def geometry_binding(geometry):
    """Bind both measured profile and session-derived pinhole projection."""
    geometry.authorize()
    cam = geometry.camera
    value = dict(schema='agps-bev-projection-binding-v1', provenance=geometry.provenance(),
                 camera=dict(serial=cam.serial, width=cam.width, height=cam.height, orientation=cam.orientation,
                             K=np.asarray(cam.K).round(12).tolist(), D=None if cam.D is None else np.asarray(cam.D).round(12).tolist()),
                 camera_from_model=np.asarray(geometry.camera_from_model).round(12).tolist(),
                 calibration_artifacts=geometry.session.provenance.get('artifacts', {}))
    raw = json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode()
    return dict(value,sha256=hashlib.sha256(raw).hexdigest())


def projection_binding_from_config(config):
    from .geometry import Geometry
    return geometry_binding(Geometry(config))


def _read(path, limit):
    if path.is_symlink() or not path.is_file() or path.stat().st_size > limit:
        raise ValueError('adapter file missing, symlinked or oversized')
    data = path.read_bytes()
    if len(data) > limit:
        raise ValueError('adapter file oversized')
    return data


def _object(data):
    value = json.loads(data)
    if not isinstance(value, dict):
        raise ValueError('adapter JSON object required')
    return value


def _child(folder, item, root, limit):
    if not isinstance(item, dict) or set(item)!={'path','sha256'} or not isinstance(item.get('path'), str):
        raise ValueError('adapter artifact reference invalid')
    relative = Path(item['path'])
    if relative.is_absolute() or '..' in relative.parts:
        raise ValueError('adapter artifact path escapes directory')
    path = folder / relative
    if not path.resolve().is_relative_to(root):
        raise ValueError('adapter artifact path escapes root')
    payload = _read(path, limit)
    if hashlib.sha256(payload).hexdigest() != item.get('sha256'):
        raise ValueError('adapter artifact hash mismatch')
    return payload


def _metrics(value):
    if not isinstance(value, dict):
        raise ValueError('adapter evaluation metrics missing')
    keys = ('operator_frames', 'baseline_visible_matches', 'candidate_visible_matches',
            'negative_frames', 'baseline_negative_candidates', 'candidate_negative_candidates')
    if any(type(value.get(k)) is not int or value[k] < 0 for k in keys):
        raise ValueError('adapter evaluation counts invalid')
    if (not value['operator_frames'] or not value['negative_frames']
            or value['candidate_visible_matches'] > value['operator_frames']
            or value['baseline_visible_matches'] > value['operator_frames']):
        raise ValueError('adapter evaluation counts invalid')
    return value


def load_adapter(manifest_path, *, source_weights, profile_path, projection_identity, artifact_root=None):
    """Return validated selected-row weights plus truthful experimental metadata."""
    root = Path(artifact_root or ROOT/'data/bev/artifacts/adapters').resolve()
    path = Path(manifest_path)
    if not path.resolve().is_relative_to(root):
        raise ValueError('adapter manifest outside artifact root')
    raw = _read(path, 128*1024)
    manifest = _object(raw)
    fields = {'schema','version','mode','classes','qa_status','method','source_checkpoint_sha256',
              'source_pedestrian_weights_sha256','profile','weights','evaluation','parameter','output_rows','application'}
    if (set(manifest)!=fields or type(manifest.get('version'))is not int or manifest['version']!=1
            or manifest.get('parameter')!='v19_head.conv_cls.weight' or manifest.get('output_rows')!='0::3'
            or manifest.get('application')!='source_pedestrian_proposals'
            or manifest.get('schema') != 'agps-bev-pedestrian-head-adapter'
            or manifest.get('mode') != 'CL' or manifest.get('classes') != CLASSES
            or manifest.get('qa_status') != 'experimental'
            or manifest.get('method') != 'weak_2d_roi_head_training'
            or manifest.get('source_checkpoint_sha256') != CHECKPOINT_SHA256):
        raise ValueError('adapter source/method/class contract invalid')
    source = np.ascontiguousarray(source_weights)
    if source.dtype != np.float32 or source.ndim != 4 or source.shape[2:] != (1, 1):
        raise ValueError('source pedestrian weights must be FP32 AxCx1x1')
    if hashlib.sha256(source.tobytes()).hexdigest() != manifest.get('source_pedestrian_weights_sha256'):
        raise ValueError('adapter source pedestrian weights hash mismatch')
    profile_data = _read(Path(profile_path), 1024*1024)
    profile = _object(profile_data)
    identity = manifest.get('profile', {})
    if (identity.get('sha256') != hashlib.sha256(profile_data).hexdigest()
            or identity.get('camera_serial') != profile.get('camera', {}).get('serial')
            or identity.get('lidar_id') != profile.get('lidar', {}).get('lidar_id')
            or identity.get('lidar_serial') != profile.get('lidar', {}).get('serial')
            or not all(isinstance(identity.get(k),str)and identity[k] for k in ('camera_serial','lidar_id','lidar_serial'))):
        raise ValueError('adapter calibration/device identity mismatch')
    if (not isinstance(projection_identity,dict) or not projection_identity.get('sha256')
            or identity.get('projection_sha256') != projection_identity['sha256']):
        raise ValueError('adapter session/projection identity mismatch')
    payload = _child(path.parent, manifest.get('weights'), root, 4*1024*1024)
    evidence_data = _child(path.parent, manifest.get('evaluation'), root, 1024*1024)
    evidence = _object(evidence_data)
    if (evidence.get('schema') != 'agps-bev-adaptation-evaluation' or evidence.get('completed') is not True
            or evidence.get('accepted') is not True or evidence.get('source_preservation_verified') is not True
            or evidence.get('scope') != 'historical_2d_only' or evidence.get('ground_truth_3d') is not False
            or evidence.get('display_threshold') != .30
            or evidence.get('candidate_weights_sha256') != hashlib.sha256(payload).hexdigest()
            or evidence.get('regression_and_direction_parameters_unchanged') is not True
            or evidence.get('nonpedestrian_parameters_unchanged') is not True
            or evidence.get('all_biases_unchanged') is not True
            or evidence.get('source_fixture_review_passed') is not True):
        raise ValueError('adapter evaluation scope or preservation evidence invalid')
    training = _object(_child(path.parent,evidence.get('training_report'),root,2*1024*1024))
    if (training.get('schema')!='bev-reviewed-proposal-adaptation-v1'
            or training.get('completed')is not True or training.get('accepted')is not True
            or training.get('training_performed')is not True
            or training.get('source_preservation_verified')is not True
            or training.get('frozen_model_state_exact')is not True
            or training.get('source_checkpoint_sha256')!=CHECKPOINT_SHA256
            or training.get('source_pedestrian_weights_sha256')!=manifest['source_pedestrian_weights_sha256']
            or training.get('candidate',{}).get('npz_sha256')!=evidence['candidate_weights_sha256']):
        raise ValueError('adapter detailed training report rejected or mismatched')
    if training['schema']=='bev-reviewed-proposal-adaptation-v1':
        assessment=_object(_child(path.parent,training.get('raw_assessment'),root,2*1024*1024))
        original_training=_object(_child(path.parent,training.get('raw_training'),root,2*1024*1024))
        review=_object(_child(path.parent,training.get('independent_review'),root,128*1024))
        if (assessment.get('schema')!='bev-weak-proposal-assessment-v1'
                or not all(assessment.get(k)is True for k in ('completed','machine_gates_passed',
                    'source_preservation_verified','frozen_model_state_exact'))
                or assessment.get('candidate_weights_sha256')!=evidence['candidate_weights_sha256']
                or assessment.get('ground_truth_3d')is not False
                or original_training.get('schema')!='bev-weak-head-refinement-v1'
                or original_training.get('candidate',{}).get('npz_sha256')!=evidence['candidate_weights_sha256']
                or original_training.get('training_performed')is not True
                or original_training.get('accepted')is not False
                or original_training.get('frozen_model_state_exact')is not True
                or review.get('assessment_sha256')!=training['raw_assessment']['sha256']
                or review.get('source_fixture_review_passed')is not True
                or review.get('walking_projection_review_passed')is not True
                or review.get('ground_truth_3d')is not False
                or not review.get('validation_order_limitation')):
            raise ValueError('reviewed proposal artifact lacks original rejected-training and limited-scope review evidence')
    selection, check = _metrics(evidence.get('selection')), _metrics(evidence.get('check'))
    inventory = evidence.get('inventory', [])
    if not isinstance(inventory,list) or len(inventory) != 24:
        raise ValueError('adapter requires exact hashed selection/check frame inventory')
    observed = {role:dict(operator_frames=0,baseline_visible_matches=0,candidate_visible_matches=0,
                         negative_frames=0,baseline_negative_candidates=0,candidate_negative_candidates=0)
                for role in ('selection','check')}
    identities = {role:set() for role in observed}
    for entry in inventory:
        if not isinstance(entry,dict) or entry.get('role') not in observed:
            raise ValueError('adapter frame inventory role invalid')
        review = _object(_child(path.parent,entry.get('result'),root,128*1024))
        if (review.get('schema') != 'agps-bev-adapter-frame-review'
                or review.get('candidate_weights_sha256') != evidence['candidate_weights_sha256']
                or review.get('score_threshold') != .30 or review.get('role') != entry['role']
                or review.get('kind') not in ('operator_roi','image_negative')):
            raise ValueError('adapter frame review identity invalid')
        frame_source = review.get('source',{})
        keys = [frame_source.get(k)for k in ('image_sha256','cloud_sha256')]
        if any(not isinstance(v,str)or len(v)!=64 or any(c not in '0123456789abcdef'for c in v)for v in keys):
            raise ValueError('adapter frame source fingerprints missing')
        identity = tuple(keys)
        if identity in identities[entry['role']]:
            raise ValueError('adapter duplicated evaluation pair')
        identities[entry['role']].add(identity)
        m = observed[entry['role']]
        if review['kind']=='operator_roi':
            b,a = review.get('baseline',{}).get('visible_operator_match'),review.get('candidate',{}).get('visible_operator_match')
            if type(b)is not bool or type(a)is not bool:
                raise ValueError('adapter operator review invalid')
            m['operator_frames']+=1;m['baseline_visible_matches']+=b;m['candidate_visible_matches']+=a
        else:
            b,a = review.get('baseline',{}).get('visible_candidates'),review.get('candidate',{}).get('visible_candidates')
            if type(b)is not int or type(a)is not int or min(b,a)<0 or a>b:
                raise ValueError('adapter negative frame degraded or invalid')
            m['negative_frames']+=1;m['baseline_negative_candidates']+=b;m['candidate_negative_candidates']+=a
    # Same camera image OR same cloud across roles is not an independent pair.
    for index in (0,1):
        if {x[index]for x in identities['selection']} & {x[index]for x in identities['check']}:
            raise ValueError('adapter selection/check source overlap')
    if observed != dict(selection=selection,check=check):
        raise ValueError('adapter aggregate metrics differ from hashed frame reviews')
    fixtures = evidence.get('fixtures',[])
    if not isinstance(fixtures,list)or len(fixtures)!=5 or {f.get('frame')for f in fixtures}!=FIXTURES:
        raise ValueError('adapter source fixture inventory incomplete')
    for fixture in fixtures:
        review = _object(_child(path.parent,fixture.get('result'),root,128*1024))
        if (review.get('schema') != 'agps-bev-adapter-fixture-review' or review.get('frame')!=fixture['frame']
                or review.get('candidate_weights_sha256')!=evidence['candidate_weights_sha256']
                or review.get('passed') is not True):
            raise ValueError('adapter source fixture review invalid')
    if (selection['operator_frames'] < 8 or selection['negative_frames'] < 6
            or check['operator_frames'] < 4 or check['negative_frames'] < 6
            or selection['candidate_visible_matches'] < max(4, selection['baseline_visible_matches']+1)
            or check['candidate_visible_matches'] < max(3, check['baseline_visible_matches']+1)
            or any(m['candidate_negative_candidates'] > m['baseline_negative_candidates'] for m in (selection,check))):
        raise ValueError('adapter historical improvement gate failed')
    with zipfile.ZipFile(io.BytesIO(payload)) as archive:
        infos = archive.infolist()
        if len(infos) != 1 or infos[0].filename != 'pedestrian_weights.npy' or infos[0].file_size > 4*1024*1024:
            raise ValueError('adapter NPZ members or size invalid')
        with archive.open(infos[0]) as stream:
            version = np.lib.format.read_magic(stream)
            if version not in ((1,0),(2,0)):
                raise ValueError('adapter array version invalid')
            reader = np.lib.format.read_array_header_1_0 if version==(1,0) else np.lib.format.read_array_header_2_0
            shape, fortran, dtype = reader(stream)
            if (shape != source.shape or fortran or dtype != np.dtype('float32')
                    or infos[0].file_size-stream.tell() != source.nbytes):
                raise ValueError('adapter weight shape/dtype/layout invalid')
        with np.load(io.BytesIO(payload), allow_pickle=False) as arrays:
            weights = arrays['pedestrian_weights'].copy()
    if not np.isfinite(weights).all() or np.max(np.abs(weights),initial=0) > 100:
        raise ValueError('adapter weights nonfinite or unbounded')
    if np.array_equal(weights, source):
        raise ValueError('adapter must contain an actual learned change')
    metadata = dict(kind=manifest['method'], qa_status='experimental', scope='historical_2d_only',
                    application=manifest['application'],
                    manifest_sha256=hashlib.sha256(raw).hexdigest(),
                    weights_sha256=hashlib.sha256(payload).hexdigest(),
                    candidate_id=path.parent.name, profile=manifest['profile'],
                    change='Learned scores on original Pedestrian proposals; source boxes, headings, labels and other classes preserved',
                    selection=selection, check=check)
    return weights, metadata
