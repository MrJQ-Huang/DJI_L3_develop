#!/usr/bin/env python3
"""Read-only person-first review agenda; unknown objects remain ignored."""
import argparse
from collections import Counter
from datetime import datetime, timezone
from html import escape
import importlib
import json
import math
from pathlib import Path
import sys
import tempfile
from urllib.parse import quote

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from scripts.annotation3d import prepare_training_review as original


def person_receipts(session):
    """Use the authoritative object-level importer once its API is available."""
    try:
        module = importlib.import_module('calibration_system.annotation3d.person_review')
    except ModuleNotFoundError as exc:
        if exc.name != 'calibration_system.annotation3d.person_review':
            raise
        return None, [], [], 'pending_collect_person_reviews_api'
    plan, valid, invalid = module.collect_person_reviews(session)
    return plan, valid, invalid, 'available'


def prepare(session, base_url, check_links=False):
    from calibration_system.annotation3d.dataset import sha
    session, base = original.prepare(session, base_url, check_links)
    base_url = original.loopback_url(base_url)
    items = base['tasks'] + base['neighbor_tasks']
    ledger = session / 'person_reviews.json'
    before_ledger = sha(ledger) if ledger.exists() else None
    edited = [session / 'annotations/edited' / t['scene'] / (t['frame_id'] + '.json') for t in items]
    edited_before = {str(p): sha(p) if p.exists() else None for p in edited}
    plan, valid, invalid, api_state = person_receipts(session)
    if plan is not None and (plan.get('schema') != 'agps-annotation3d-plan-v1' or plan.get('session') != session.name):
        raise ValueError('person review API returned another annotation plan')
    valid_by_frame = {}
    for row in valid:
        key = row['scene'], row['frame_id']
        label = session / 'annotations/edited' / row['scene'] / (row['frame_id'] + '.json')
        if key in {(t['scene'], t['frame_id']) for t in items} and row.get('labels_sha256') != edited_before[str(label)]:
            raise ValueError('person review importer label snapshot differs from current edited bytes')
        if key in valid_by_frame:
            raise ValueError('duplicate person-reviewed frame')
        identities, boxes = row['approved_object_ids'], row['person_boxes']
        if (not identities or not all(isinstance(value, str) and value for value in identities)
                or len(set(identities)) != len(identities)):
            raise ValueError('person review importer returned ambiguous object identities')
        if (len(boxes) != len(identities) or row.get('scope') != 'cam1_front_person_objects'
                or row.get('negative_supervision') is not False or row.get('exhaustive_within_scope') is not False
                or row.get('human_verified_person_objects') is not True
                or any(len(box) != 7 or any(type(v) not in (int, float) or not math.isfinite(v) for v in box)
                       or any(v <= 0 for v in box[3:6]) for box in boxes)):
            raise ValueError('person review importer must return finite positive-only metric boxes and scope')
        origins = row['approval_origins']
        if set(origins) != set(identities) or any(not value or set(value) - {'person_object_review', 'legacy_frame_review'} for value in origins.values()):
            raise ValueError('ambiguous person approval provenance')
        valid_by_frame[key] = dict(explicit=[key for key in identities if 'person_object_review' in origins[key]],
                                   legacy=[key for key in identities if 'legacy_frame_review' in origins[key]])
    if any(value['explicit'] for value in valid_by_frame.values()) and before_ledger is None:
        raise ValueError('person positives require independent person_reviews.json, never frame receipts')
    invalid_by_frame = {r['frame_id']: r.get('reason', 'invalid person review') for r in invalid if 'frame_id' in r}

    def convert(task):
        # Drop previous purposes/receipts/deletion-derived fields so none can
        # accidentally become person-positive supervision in the new workflow.
        keep = ('role', 'sourcepartition', 'scene', 'frame_id', 'sequence', 'timestamp', 'eligible', 'kind',
                'counted_toward_target', 'seen_historical', 'review_url', 'source_image_sha', 'source_cloud_sha256',
                'source_metadata', 'source_metadata_sha256', 'viewer_image_sha256', 'original_label_sha256',
                'queue_priority', 'queue_flags', 'metadata_exists', 'server_metadata_checked', 'neighbor_frame_ids')
        item = {k: task[k] for k in keep if k in task}
        approvals = valid_by_frame.get((task['scene'], task['frame_id']), dict(explicit=[], legacy=[]))
        people = sorted(set(approvals['explicit'] + approvals['legacy']))
        risks = ['真人身份、人体框位置/尺寸/朝向需人工核对；不自动判断站立或坐姿']
        flags = set(task['queue_flags'])
        if flags & {'box_bottom_far_from_ground_may_be_seated_or_incomplete', 'partial_observed_extent_only'}:
            risks.append('候选底面或观测范围可能不稳，需人工判定，不是姿态标签')
        if 'yaw_unknown' in flags or 'orientation_and_extent_unverified' in flags:
            risks.append('朝向未经验证；无法判定时跳过该对象')
        if 'not_a_model_3d_detection' in flags:
            risks.append('含图像/点云几何建议，分数为空，不代表原模型已经检出')
        purpose = ('训练真人正例复核' if task['role'] == 'training' else '已看过的历史对照真人正例复核')
        if task['kind'] == 'optional_neighbor':
            purpose = '可选普通邻帧参考（不计入8+4、不独立）：' + purpose
        purpose += '：只选中能确定为真人且框可靠的对象，点击“确认选中真人”；框不准先修，不能判断就跳过。椅子/其他未知对象忽略，不要求删除，不作为正例或负例。'
        item.update(purpose=purpose, supervision='person-positive', confirmed=bool(people),
            confirmed_person_object_ids=people, confirmed_person_count=len(people),
            confirmation_source=('person_object_review via collect_person_reviews' if approvals['explicit']
                                 else 'legacy_frame_review via collect_person_reviews' if approvals['legacy'] else None),
            confirmation_reason='source_bound_person_positive' if people else invalid_by_frame.get(task['frame_id'],
                'person review API pending' if api_state != 'available' else 'no valid object-level person review'),
            person_object_button_confirmed=bool(approvals['explicit']),
            new_object_review_ids=approvals['explicit'],
            legacy_frame_confirmed=task['confirmed'], raw_frame_checkbox_counts_as_person_positive=False,
            validated_legacy_person_object_ids=approvals['legacy'],
            thumbnail_url=base_url + '/data/' + quote(task['scene'], safe='') + '/camera/CAM01/' + quote(task['frame_id'], safe='') + '.png',
            thumbnail_kind='undistorted_CAM01_image_no_annotation_overlay', risk=risks,
            posture=None, posture_inferred=False, unknown_objects_policy='ignore',
            unreviewed_objects_are_positive=False, unreviewed_objects_are_negative=False,
            exhaustive_frame_review_required=False)
        return item

    tasks = [convert(t) for t in base['tasks']]
    neighbors = [convert(t) for t in base['neighbor_tasks']]
    original.check_roles(tasks + neighbors)
    if Counter(t['role'] for t in tasks) != Counter(training=8, historical_validation=4) or len(neighbors) != 23:
        raise ValueError('person-first agenda must preserve the fixed 8+4 identities and 23 neighbors')
    if before_ledger != (sha(ledger) if ledger.exists() else None) or edited_before != {str(p): sha(p) if p.exists() else None for p in edited}:
        raise ValueError('person ledger or edited labels changed during generation; rerun')
    coverage = {role: dict(target=target, confirmed_positive_frames=sum(t['confirmed'] for t in tasks if t['role'] == role),
                          new_object_button_confirmed_frames=sum(t['person_object_button_confirmed'] for t in tasks if t['role'] == role))
                for role, target in (('training', 8), ('historical_validation', 4))}
    report = dict(schema='agps-bevfusion-person-first-review-task-list-v1',
        generated_at=datetime.now(timezone.utc).isoformat(), session=base['session'], supervision='person-positive',
        person_review_scope='cam1_front_person_objects',
        person_review_button=dict(id='annotation-confirm-person', label='确认选中真人',
                                  requires_selected_box=True, endpoint='/review_person_objects'),
        tasks=tasks, neighbor_tasks=neighbors, coverage=coverage, person_review_api=api_state,
        person_reviews_sha256=before_ledger, invalid_person_reviews=invalid,
        legacy_frame_confirmed_count=base['confirmed_frames_in_session'],
        raw_frame_checkbox_counts_as_person_positive=False, validated_legacy_person_positives_allowed=True,
        validated_person_positive_frames_in_session=len(valid),
        validated_explicit_person_frames_in_session=sum(bool(value['explicit']) for value in valid_by_frame.values()),
        validated_legacy_person_frames_in_session=sum(bool(value['legacy']) for value in valid_by_frame.values()),
        selection_policy=base['selection_policy'], input_bindings=base['input_bindings'], script_sha256=sha(Path(__file__)),
        unknown_objects_policy='ignore', chair_negative_labels_required=False,
        posture_inferred=False, training_performed=False, labels_modified=False, human_review_actions_performed=False,
        readiness_assessed=False, task_count_is_not_accuracy_guarantee=True,
        instructions='在viewer只选中真人框，核对后点“确认选中真人”。若尚未出现该按钮请等待，不要用“本帧已复核”代替真人对象确认；不要把保留的椅子纳入完整frame确认。',
        limitations=base['limitations'][:4] + ['object-level person confirmations are independent of frame reviews',
            'unknown/unselected objects are ignored, never inferred negative or positive',
            'confirmation status is a source/hash-validated snapshot; regenerate after edits/reviews'])
    return session, report


def render(report):
    def text(value):
        return escape(str(value), quote=True)
    def table(items):
        rows = []
        for item in items:
            status = '真人正例已验证：' + ', '.join(item['confirmed_person_object_ids']) if item['confirmed'] else '待真人对象复核'
            legacy = ('有经API核对的历史真人正例（来源legacy_frame_review），不表示新的对象级点击。'
                      if item['validated_legacy_person_object_ids'] else '历史整帧确认不计入新对象确认。' if item['legacy_frame_confirmed'] else '')
            image = '<a target="_blank" rel="noopener" href="' + text(item['thumbnail_url']) + '"><img loading="lazy" decoding="async" width="320" height="200" src="' + text(item['thumbnail_url']) + '" alt="CAM01相机预览：' + text(item['frame_id']) + '"></a>'
            rows.append('<tr><td>' + image + '<br><small>相机预览未叠加框；请进入viewer核对点云。</small></td><td><a target="_blank" rel="noopener" href="' + text(item['review_url']) + '">' + text(item['frame_id']) + '</a><br>' + text(item['role']) + '<br>' + text(item['sourcepartition']) + '<p>' + text(status) + '<br>' + text(legacy) + '</p></td><td>' + text(item['purpose']) + '<ul>' + ''.join('<li>' + text(r) + '</li>' for r in item['risk']) + '</ul><small>原图 SHA256：<code>' + text(item['source_image_sha']) + '</code></small></td></tr>')
        return '<table><thead><tr><th>真人复核相机参考</th><th>打开viewer / 对象级状态</th><th>人工操作与风险</th></tr></thead><tbody>' + ''.join(rows) + '</tbody></table>'
    base_url = original.loopback_url(report['tasks'][0]['thumbnail_url'].split('/data/')[0])
    counts = '；'.join(role + ' 真人正例确认 ' + str(value['confirmed_positive_frames']) + '/' + str(value['target']) for role, value in report['coverage'].items())
    return ('<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">'
        '<meta http-equiv="Content-Security-Policy" content="default-src \'none\'; img-src ' + text(base_url) + '; style-src \'unsafe-inline\'; base-uri \'none\'">'
        '<title>真人优先 · 下一批对象复核</title><style>body{font:15px sans-serif;line-height:1.6;margin:24px;color:#182433}table{border-collapse:collapse;width:100%;margin:20px 0}td,th{border:1px solid #ccc;padding:10px;vertical-align:top;text-align:left}img{object-fit:contain;background:#17202a;max-width:100%;height:auto}code{overflow-wrap:anywhere}small{color:#586576}aside{padding:12px;background:#e6f2ff}a{color:#0757a8}</style>'
        '<h1>真人优先 · 对象级正例复核</h1><p>' + text(counts) + '</p><aside>' + text(report['instructions']) + '</aside>'
        '<p>未知椅子和其他未选对象全部忽略，不作为positive，也不作为negative。只打开、选框、保存均不会成为已确认真人。姿态只标风险，不自动推断站立/坐姿；不准或不能判断的框跳过。</p>'
        '<p>对象级API状态：' + text(report['person_review_api']) + '。时间快照：' + text(report['generated_at']) + '。API可保留严格校验过的历史真人正例（legacy_frame_review），来源单列，不伪装为新对象级点击。原frame checkbox本身不计数，复核或编辑后请重新生成。</p>'
        '<h2>固定8个训练＋4个已看过的历史对照任务</h2>' + table(report['tasks'])
        + '<details><summary>23个可选邻帧（不计入8+4、不继承确认）</summary>' + table(report['neighbor_tasks']) + '</details>'
        '<p>历史对照已经看过，同一片段与邻帧存在相关性。对象正例数量不证明精度提升或部署资格。本页面只提供链接和预览，不发送保存或确认请求。</p></html>')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session', type=Path, default=ROOT / 'data/annotation3d/sessions/lab_cam1_at128_20261110_01')
    parser.add_argument('--base-url', default='http://127.0.0.1:8765')
    parser.add_argument('--check-links', action='store_true', help='GET-only verification using the existing viewer metadata')
    args = parser.parse_args()
    session, report = prepare(args.session, args.base_url, args.check_links)
    qa = session / 'qa'
    if qa.is_symlink():
        raise ValueError('redirected qa output refused')
    qa.mkdir(exist_ok=True)
    for extension, content in {'json': json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + '\n', 'html': render(report)}.items():
        destination = qa / ('person-first-review.' + extension)
        if destination.is_symlink():
            raise ValueError('redirected agenda output refused')
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=qa, delete=False) as stream:
            temporary = Path(stream.name)
            stream.write(content)
        temporary.replace(destination)
    print(json.dumps(dict(output=str(qa.relative_to(ROOT) / 'person-first-review.{json,html}'),
        primary_tasks=len(report['tasks']), optional_neighbors=len(report['neighbor_tasks']), coverage=report['coverage'],
        person_review_api=report['person_review_api'], legacy_frame_confirmed=report['legacy_frame_confirmed_count'],
        labels_modified=False, training_performed=False), ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
