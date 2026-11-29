#!/usr/bin/env python3
"""Prepare a read-only review agenda, never labels, training data or approvals."""
import argparse
from collections import Counter
from datetime import datetime, timezone
from html import escape
import hashlib
import json
from pathlib import Path
import sys
from urllib.parse import urlencode, urlsplit
from urllib.request import urlopen

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

TRAIN = (2, 57, 115, 171, 228, 283, 338, 397)
VALIDATION = (531, 571, 652, 693)
PARTITIONS = {'training': 'historical_adjustment', 'historical_validation': 'historical_holdout'}
SCOPE = 'cam1_front_person_car'


def loopback_url(value):
    parsed = urlsplit(value)
    if (parsed.scheme != 'http' or parsed.hostname not in ('127.0.0.1', 'localhost')
            or parsed.username or parsed.password or parsed.path not in ('', '/')
            or parsed.query or parsed.fragment or not parsed.port):
        raise ValueError('base URL must be an explicit http://127.0.0.1:<port> or localhost origin')
    return value.rstrip('/')


def unique(items, key):
    result = {}
    for item in items:
        identity = key(item)
        if identity in result:
            raise ValueError('duplicate input identity: ' + str(identity))
        result[identity] = item
    return result


def check_roles(tasks):
    for task in tasks:
        if task['sourcepartition'] != PARTITIONS[task['role']]:
            raise ValueError('review role crosses historical partition')
    for field in ('frame_id', 'source_image_sha', 'source_cloud_sha256'):
        left = {t[field] for t in tasks if t['role'] == 'training'}
        right = {t[field] for t in tasks if t['role'] == 'historical_validation'}
        if left & right:
            raise ValueError('train/validation identity overlap: ' + field)


def prepare(session, base_url, check_links=False):
    # Existing importer is read-only and checks edited bytes, sealed sources and
    # explicit scope. Its CPU numpy dependency belongs to .venv-annotation3d.
    from calibration_system.annotation3d.dataset import WALKING, local, output_session, read, sha
    from calibration_system.annotation3d.reviewed import collect_reviewed

    session = output_session(session)
    base_url = loopback_url(base_url)
    inputs = [session / p for p in ('plan.json', 'review_queue.json', 'reviews.json', 'source_assets.json')]
    bindings = [dict(path=str(p.relative_to(ROOT)), sha256=sha(p)) for p in inputs]
    plan, valid, invalid = collect_reviewed(session)
    queue = read(session / 'review_queue.json')
    if (plan.get('schema') != 'agps-annotation3d-plan-v1' or plan.get('scope') != SCOPE
            or queue.get('schema') != 'agps-annotation3d-review-queue-v1'):
        raise ValueError('unexpected annotation plan/queue/scope')
    by_queue = unique(queue['frames'], lambda t: (t['scene'], t['frame_id']))
    by_frame = unique(plan['tasks'], lambda t: (t['scene'], t['frame_id']))
    walking = unique([t for t in plan['tasks'] if t['recording'] == WALKING], lambda t: t['sequence'])
    confirmed = {(t['scene'], t['frame_id']): t for t in valid}
    bad = {t['frame_id']: t['reason'] for t in invalid}
    assets_path = session / 'source_assets.json'
    seal = read(assets_path)
    if seal.get('source_plan_sha256') != sha(session / 'plan.json'):
        raise ValueError('source asset seal belongs to a different plan')
    file_hashes = {}
    def bound_asset(path):
        relative = str(path.relative_to(ROOT))
        if relative not in file_hashes:
            file_hashes[relative] = sha(path)
        if seal.get('files', {}).get(relative) != file_hashes[relative]:
            raise ValueError('export asset missing or differs from seal: ' + relative)
        return file_hashes[relative]

    def item(task, role, kind):
        scene, frame = task['scene'], task['frame_id']
        key = scene, frame
        if key not in by_frame or key not in by_queue or task['partition'] != PARTITIONS[role]:
            raise ValueError('requested review frame is not eligible in its original partition')
        metadata = local(task['recording']) / task['metadata']
        if sha(metadata) != task['metadata_sha256']:
            raise ValueError('source metadata differs: ' + frame)
        scene_root = session / 'viewer/data' / scene
        source = scene_root / 'label' / (frame + '.json')
        paths = [source, scene_root / 'lidar' / (frame + '.pcd'),
                 scene_root / 'camera/CAM01' / (frame + '.png'), scene_root / 'calib/camera/CAM01.json']
        hashes = [bound_asset(p) for p in paths]
        auto = read(source)
        receipt = confirmed.get(key)
        confirmation_reason = bad.get(frame, 'unreviewed')
        edited = None
        if receipt:
            raw = (session / 'annotations/edited' / scene / (frame + '.json')).read_bytes()
            if hashlib.sha256(raw).hexdigest() != receipt['review']['label_sha256']:
                receipt = None
                confirmation_reason = 'label changed while preparing task list; regenerate after review'
            else:
                edited = json.loads(raw)
        retained_ids = {b['obj_id'] for b in edited} if edited is not None else set()
        removed = [b['obj_id'] for b in auto if b['obj_type'] == 'Pedestrian' and b['obj_id'] not in retained_ids] if receipt else []
        flags = by_queue[key]['flags']
        instruction = '核对前视人员/车是否穷尽；修正人体框位置、尺寸、朝向；发现误框在椅子/背景上则删除；无法判断或框不准未修好就跳过，不确认。'
        purpose = ('训练候选复核' if role == 'training' else '已看过的历史对照复核') + '：' + instruction
        if task['sequence'] in (228, 338):
            purpose += ' 本帧含无3D置信度的图像/点云几何建议，不能当作原模型已检出。'
        result = dict(role=role, purpose=purpose, review_url=base_url + '/?' + urlencode(dict(scene=scene, frame=frame)),
            source_image_sha=task['image_sha256'], confirmed=receipt is not None, sourcepartition=task['partition'],
            scene=scene, frame_id=frame, sequence=task['sequence'], timestamp=task['timestamp'], eligible=True,
            kind=kind, counted_toward_target=kind == 'primary', scope=SCOPE, seen_historical=True,
            source_cloud_sha256=task['cloud_sha256'], source_metadata=str(metadata.relative_to(ROOT)),
            source_metadata_sha256=task['metadata_sha256'], viewer_image_sha256=hashes[2],
            original_label_sha256=hashes[0], queue_priority=by_queue[key]['priority'], queue_flags=flags,
            coarse_2d_roi_is_3d_gt=False, confirmation_reason='source_bound_human_review' if receipt else confirmation_reason,
            confirmed_person_count=sum(b['obj_type'] == 'Pedestrian' for b in edited) if receipt else None,
            confirmed_deleted_pedestrian_candidate_ids=removed,
            deleted_candidate_reason='类别/区域归因仍需数据包匹配；仅凭删除差异不能自动断言它是椅子。',
            metadata_exists=True, server_metadata_checked=False)
        if receipt:
            result['review'] = {k: receipt['review'][k] for k in ('reviewer', 'reviewed_at', 'label_sha256', 'exhaustive_within_scope')}
        return result

    tasks, neighbors = [], {}
    primary_sequences = set(TRAIN + VALIDATION)
    for role, sequences in (('training', TRAIN), ('historical_validation', VALIDATION)):
        for sequence in sequences:
            if sequence not in walking:
                raise ValueError('requested sequence is not eligible: ' + str(sequence))
            task = walking[sequence]
            entry = item(task, role, 'primary')
            entry['neighbor_frame_ids'] = []
            for direction in (-1, 1):
                choices = [t for seq, t in walking.items() if seq not in primary_sequences
                           and 0 < (seq - sequence) * direction <= 3 and t['partition'] == task['partition']]
                if choices:
                    context = min(choices, key=lambda t: abs(t['sequence'] - sequence))
                    identity = context['scene'], context['frame_id']
                    if identity not in neighbors:
                        neighbors[identity] = item(context, role, 'optional_neighbor')
                        neighbors[identity]['purpose'] = '普通邻帧参考（仅按相邻采样，不保证正常或独立）：' + neighbors[identity]['purpose']
                    entry['neighbor_frame_ids'].append(context['frame_id'])
            tasks.append(entry)
    all_items = tasks + list(neighbors.values())
    check_roles(all_items)
    if Counter(t['role'] for t in tasks) != Counter(training=8, historical_validation=4):
        raise ValueError('unexpected primary review budget')
    if check_links:
        for scene in sorted({t['scene'] for t in all_items}):
            with urlopen(base_url + '/scenemeta?' + urlencode(dict(scene=scene)), timeout=5) as response:
                meta = json.load(response)
            if meta.get('scene') != scene or 'CAM01' not in meta.get('camera', []):
                raise ValueError('review server scene identity/camera mismatch')
            for task in all_items:
                if task['scene'] == scene:
                    if task['frame_id'] not in meta['frames']:
                        raise ValueError('review link frame missing from server metadata')
                    task['server_metadata_checked'] = True
    coverage = {}
    for role in PARTITIONS:
        subset = [t for t in tasks if t['role'] == role]
        coverage[role] = dict(target=len(subset), confirmed=sum(t['confirmed'] for t in subset),
            confirmed_frames_with_person=sum(bool(t['confirmed_person_count']) for t in subset),
            confirmed_frames_with_deleted_pedestrian_candidate=sum(bool(t['confirmed_deleted_pedestrian_candidate_ids']) for t in subset),
            requirement='每集合需要人工确认的真人正例与椅子/背景误框删除负例；删除原因及proposal对应关系由reviewed数据包核对。')
    if bindings != [dict(path=str(p.relative_to(ROOT)), sha256=sha(p)) for p in inputs]:
        raise ValueError('plan/queue/ledger/seal changed during generation; rerun for a consistent snapshot')
    report = dict(schema='agps-bevfusion-training-review-task-list-v1', generated_at=datetime.now(timezone.utc).isoformat(),
        session=str(session.relative_to(ROOT)), scope=SCOPE, targets=dict(training=8, historical_validation=4),
        tasks=tasks, neighbor_tasks=list(neighbors.values()), coverage=coverage, invalid_reviews=invalid,
        confirmed_frames_in_session=len(valid), selection_policy='fixed user-requested ROI identities; nearest eligible same-partition neighbors within +/-3 sequence IDs; no candidate-fit scores',
        input_bindings=bindings,
        script_sha256=sha(Path(__file__)), labels_modified=False, human_review_actions_performed=False,
        training_performed=False, readiness_assessed=False, task_count_is_not_accuracy_guarantee=True,
        review_only_used_as_negative_gt=False,
        limitations=['historical_holdout has already been seen; not a new independent holdout',
                    'same walking clip/person; temporal correlation persists; neighbors are not independent samples',
                    'coarse image ROIs and auto proposals are not 3D GT',
                    'no Nov9 review_only frames used as negative ground truth',
                    'confirmed is a source/hash-validated snapshot; regenerate after edits/reviews'])
    return session, report


def render(report):
    def text(value):
        return escape(str(value), quote=True)
    def table(items):
        rows = []
        for task in items:
            status = '已确认（当前hash有效）' if task['confirmed'] else '待人工复核'
            rows.append('<tr><td>' + text(task['role']) + '<br>' + text(task['sourcepartition']) + '</td><td><a target="_blank" rel="noopener" href="' + text(task['review_url']) + '">' + text(task['frame_id']) + '</a><br>' + text(status) + '</td><td>' + text(task['purpose']) + '<br><small>queue priority ' + text(task['queue_priority']) + ' · ' + text(', '.join(task['queue_flags'])) + '</small></td><td><code>' + text(task['source_image_sha']) + '</code></td></tr>')
        return '<table><thead><tr><th>用途 / 原分区</th><th>打开当前帧 / 确认快照</th><th>人工操作</th><th>原始图像 SHA256</th></tr></thead><tbody>' + ''.join(rows) + '</tbody></table>'
    coverage = '；'.join(role + ': ' + str(value['confirmed']) + '/' + str(value['target']) + ' 已确认' for role, value in report['coverage'].items())
    return ('<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">'
        '<meta http-equiv="Content-Security-Policy" content="default-src \'none\'; style-src \'unsafe-inline\'; base-uri \'none\'">'
        '<title>BF-L 下一批人工复核任务</title><style>body{font:15px sans-serif;line-height:1.6;margin:24px;color:#182433}table{border-collapse:collapse;width:100%;margin:20px 0}td,th{border:1px solid #ccc;padding:10px;text-align:left;vertical-align:top}code{font-size:11px;overflow-wrap:anywhere}small{color:#586576}a{color:#0757a8}aside{padding:12px;background:#fff3d5}</style>'
        '<h1>BF-L 下一批人工复核任务</h1><p>' + text(coverage) + '</p>'
        '<aside>目标为8个训练复核帧＋4个已看过的历史对照帧，不是精度或部署达标保证。每集合需真人正例及椅子/背景误框删除负例。只打开页面不会确认；普通保存也不确认。不能判断、框不准未修好就跳过。邻帧仅供参考，不计入8＋4，不继承确认。</aside>'
        '<p>时间快照：' + text(report['generated_at']) + '。修改标签或完成人工复核后请重新运行生成脚本。所有原分区保留，历史holdout已被看过；Nov9 review_only不作为负GT。</p>'
        '<h2>固定核心任务</h2>' + table(report['tasks'])
        + '<details><summary>可选普通邻帧参考（' + str(len(report['neighbor_tasks'])) + '，均需独立人工确认）</summary>' + table(report['neighbor_tasks']) + '</details>'
        '<p>仅分类Pedestrian参数行/通道适配，几何分支冻结。当前单帧梯度诊断不构成正式fit或部署资格。此页面不提交保存或确认请求。</p></html>')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session', type=Path, default=ROOT / 'data/annotation3d/sessions/lab_cam1_at128_20261110_01')
    parser.add_argument('--base-url', default='http://127.0.0.1:8765')
    parser.add_argument('--check-links', action='store_true', help='Read server metadata and verify every linked frame; GET only')
    args = parser.parse_args()
    session, report = prepare(args.session, args.base_url, args.check_links)
    qa = session / 'qa'
    if qa.is_symlink():
        raise ValueError('redirected qa output refused')
    qa.mkdir(exist_ok=True)
    outputs = {'json': json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + '\n', 'html': render(report)}
    for extension, content in outputs.items():
        path = qa / ('training-review-task-list.' + extension)
        if path.is_symlink():
            raise ValueError('redirected task-list output refused')
        import tempfile
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=qa, delete=False) as stream:
            temporary = Path(stream.name)
            stream.write(content)
        temporary.replace(path)
    print(json.dumps(dict(output=str(qa.relative_to(ROOT) / 'training-review-task-list.{json,html}'),
        primary_tasks=len(report['tasks']), optional_neighbors=len(report['neighbor_tasks']), coverage=report['coverage'],
        server_links_checked=args.check_links, labels_modified=False, training_performed=False), ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
