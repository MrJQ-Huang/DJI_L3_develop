"""Explicit admission of the measured front-camera CL trial, without ML imports."""
import hashlib
import json
from pathlib import Path

from calibration_system.bev.protocol import Unavailable

ROOT=Path(__file__).resolve().parents[2]
CL_SHA='e68c6c084d8971f4f879751b0ed3981f575c24ee3cf385a1e39197c26a9bb3ab'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def validate_cl_qualification(config):
    if not getattr(config,'cl_enabled',False) or not getattr(config,'cl_validation_manifest',None):
        raise Unavailable('unsupported_mode','bevfusion_cl_requires_real_multiview_adaptation_or_qualified_front_trial')
    path=Path(config.cl_validation_manifest)
    if not path.resolve().is_relative_to(ROOT/'data/bevfusion'):
        raise Unavailable('model_unavailable','CL_qualification_must_be_in_isolated_assets')
    try:
        report=json.loads(path.read_text())
        diagnostic=report.get('schema')=='agps-bevfusion-front-cl-diagnostic-admission-v1'
        if (report.get('schema')not in ('agps-bevfusion-front-cl-qualification-v1',
                                      'agps-bevfusion-front-cl-diagnostic-admission-v1')
                or report.get('completed')is not True
                or report.get('ground_truth_3d')is not False
                or report.get('qa_status')!='trial' or report.get('camera_views')!=['cam1']
                or report.get('image_policy')!=getattr(config,'cl_image_policy','width_bottom')
                or report.get('checkpoint_sha256')!=CL_SHA
                or report.get('display_threshold')!=.30
                or report.get('confidence_rescaling')is not False
                or report.get('geometry_profile_sha256')!=sha(config.geometry_profile)):
            raise ValueError('CL qualification policy/geometry mismatch')
        if diagnostic:
            if (report.get('diagnostic_trial_allowed')is not True
                    or report.get('posthoc_admission_decision')is not True
                    or report.get('machine_gates_passed')is not False
                    or report.get('accuracy_accepted')is not False
                    or report.get('historical_seen')is not True
                    or report.get('scope')!='cam1_front_single_view_diagnostic'
                    or report.get('backend_sha256')!=sha(ROOT/'calibration_system/bevfusion/backend.py')):
                raise ValueError('diagnostic admission must preserve failed upgrade and limited scope')
            if bool(report.get('static_geometry_cache_enabled',False))!=getattr(config,'cl_static_geometry_cache',False):
                raise ValueError('CL optimization differs from validated runtime')
            if getattr(config,'cl_static_geometry_cache',False) and report.get('static_geometry_sha256')!=sha(ROOT/'calibration_system/bevfusion/static_geometry.py'):
                raise ValueError('CL static geometry implementation changed')
        elif report.get('deployment_allowed')is not True or report.get('machine_gates_passed')is not True:
            raise ValueError('CL performance qualification failed')
        session=Path(config.calibration_session)
        if session.is_dir():session=session/'session.json'
        if report.get('calibration_session_sha256')!=sha(session):
            raise ValueError('CL qualification session changed')
        for item in report['evidence']:
            relative=Path(item['path'])
            evidence=(ROOT/relative).resolve()
            if relative.is_absolute()or not evidence.is_relative_to(ROOT/'data/bevfusion')or sha(evidence)!=item['sha256']:
                raise ValueError('CL qualification evidence changed')
        if not report.get('evidence') or report.get('image_input_sha256')!=sha(ROOT/'calibration_system/bevfusion/image_input.py'):
            raise ValueError('CL preprocessing proof changed')
        checks=report.get('checks',{})
        if (not isinstance(checks,dict)or not checks
                or not all(type(value)is bool and value for value in checks.values())
                or not checks.get('strict_checkpoint_and_camera_features_verified')):
            raise ValueError('CL image-feature proof missing')
        if diagnostic:
            original=report['original_comparison']
            if original not in report['evidence']:
                raise ValueError('diagnostic admission must bind original failed comparison')
            comparison=json.loads((ROOT/original['path']).read_text())
            expected=comparison.get('checks',{})
            if (comparison.get('schema')!='agps-bevfusion-cl-comparison-v1'
                    or comparison.get('completed')is not True
                    or comparison.get('machine_gates_passed')is not False
                    or comparison.get('sources_unchanged')is not True
                    or expected!=report.get('original_upgrade_checks')
                    or expected.get('matched_score_median_improved')is not False
                    or any(value is not True for key,value in expected.items()if key!='matched_score_median_improved')
                    or report.get('independent_visual_review')not in report['evidence']):
                raise ValueError('diagnostic decision cannot erase or waive unrelated failed checks')
            review=json.loads((ROOT/report['independent_visual_review']['path']).read_text())
            if (review.get('comparison_sha256')!=original['sha256']
                    or review.get('visual_review_completed')is not True
                    or review.get('accuracy_accepted')is not False
                    or review.get('score_gain_goal_met')is not False):
                raise ValueError('independent diagnostic review missing failed goal or scope')
    except (OSError,ValueError,KeyError,TypeError)as exc:
        raise Unavailable('model_unavailable','CL_qualification_invalid:'+str(exc))from exc
    return report
