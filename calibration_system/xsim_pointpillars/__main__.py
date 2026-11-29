"""Offline/reference/live entry points for the unchanged PointPillar model."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import time
from zoneinfo import ZoneInfo

import numpy as np

from .engine import Engine
from .inputs import CLASSES, prepare_xyz, rigid_transform, boxes_to_input, decode_wire

ROOT = Path(__file__).resolve().parents[2]
BASE = ROOT/'data/xsim_pointpillars'


def write_json(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False)+'\n')


def compare(prediction, path):
    from scipy.optimize import linear_sum_assignment
    with np.load(path, allow_pickle=False) as loaded:
        ref = {k:loaded[k] for k in loaded.files}
    matched, errors = 0, []
    for label in CLASSES:
        a = np.flatnonzero(prediction['pred_labels'] == label)
        b = np.flatnonzero(ref['pred_labels'] == label)
        if not len(a) or not len(b):
            continue
        cost = np.linalg.norm(prediction['pred_boxes'][a,None,:3]-ref['pred_boxes'][None,b,:3],axis=2)
        ai, bi = linear_sum_assignment(cost)
        for i,j in zip(a[ai], b[bi]):
            delta = prediction['pred_boxes'][i]-ref['pred_boxes'][j]
            errors.append([float(np.linalg.norm(delta[:3])), float(np.abs(delta[3:6]).max()),
                           float(abs((delta[6]+np.pi)%(2*np.pi)-np.pi)),
                           float(abs(prediction['pred_scores'][i]-ref['pred_scores'][j]))])
            matched += 1
    maxima = np.max(errors,axis=0).tolist() if errors else [0.]*4
    same_counts = len(prediction['pred_boxes']) == len(ref['pred_boxes']) == matched
    return dict(reference=str(path), reference_batch_size=4, deployed_batch_size=1,
        matched=matched, predicted=len(prediction['pred_boxes']), reference_count=len(ref['pred_boxes']),
        maximum_center_error_m=maxima[0], maximum_size_error_m=maxima[1],
        maximum_yaw_error_rad=maxima[2], maximum_score_error=maxima[3],
        tolerance=dict(center_m=.02, size_m=.02, yaw_rad=.01, score=.01),
        within_preliminary_tolerance=bool(same_counts and np.all(np.array(maxima)<=[.02,.02,.01,.01])),
        limitation='Existing server batch4 vs local batch1; not independent real-world detection accuracy')


def save_frame(engine, output, xyz, frame_id, metadata, transform, reference=None, html=False,
               raw_payload=None, render_frame=True):
    from .visualize import render
    folder = output/frame_id
    folder.mkdir(parents=True, exist_ok=False)
    begin = time.perf_counter()
    if reference is None:
        moved, points, counts = prepare_xyz(xyz, transform)
    else:
        # Reference XYZ is exactly the archived server input, already dataset-filtered.
        if xyz.dtype != np.float32 or xyz.ndim != 2 or xyz.shape[1] != 3 or not np.isfinite(xyz).all():
            raise ValueError('Malformed server reference XYZ')
        moved = points = np.ascontiguousarray(xyz)
        counts = dict(raw=len(xyz), final=len(xyz), reference_bypasses_additional_crop=True)
    prepared = time.perf_counter()
    pred, timing = engine.predict(points, frame_id)
    predicted_unix_ns = time.time_ns()
    centers, quaternion = boxes_to_input(pred['pred_boxes'], transform)
    np.save(folder/'raw_xyz.npy', xyz, allow_pickle=False)
    np.save(folder/'transformed_xyz.npy', moved, allow_pickle=False)
    np.save(folder/'model_xyz.npy', points, allow_pickle=False)
    np.savez(folder/'predictions.npz', **pred, input_centers=centers,
             input_orientation_xyzw=quaternion)
    if raw_payload is not None:
        (folder/'pointcloud2.data').write_bytes(raw_payload)
    timing['transform_and_crop_ms'] = (prepared-begin)*1000
    received = metadata.get('received_unix_ns')
    if received:
        timing['receive_to_prediction_ms'] = (predicted_unix_ns-received)/1e6
    result = dict(frame_id=frame_id, source=metadata, counts=counts, timings=timing,
        checkpoint_sha256=engine.identity['checkpoint_sha256'],
        config_sha256=engine.identity['config_sha256'],
        model_from_input=transform.tolist(), input_from_model=np.linalg.inv(transform).tolist(),
        unit='m', model_axes='X forward, Y left, Z up', precision='FP32',
        box_format='center_x,center_y,center_z,dx,dy,dz,yaw_rad',
        input_boxes_pose_format='centers and full xyzw quaternion; dimensions unchanged',
        class_counts={name:int(np.count_nonzero(pred['pred_labels']==k)) for k,name in CLASSES.items()},
        pred_boxes=pred['pred_boxes'].tolist(), pred_scores=pred['pred_scores'].tolist(),
        pred_labels=pred['pred_labels'].tolist())
    if reference is not None:
        result['comparison'] = compare(pred, reference)
    write_json(folder/'result.json', result)
    if render_frame:
        render(folder, points, pred, html=html)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['reference','offline','live'])
    parser.add_argument('--source', type=Path, default=BASE/'runtime/L4DR')
    parser.add_argument('--config', type=Path, default=BASE/'models/pointpillar_20_4_4.yaml')
    parser.add_argument('--checkpoint', type=Path, default=BASE/'models/job3999_epoch70.pth')
    parser.add_argument('--input', type=Path)
    parser.add_argument('--metadata', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--transform', type=Path, help='JSON model_from_input rigid metre matrix')
    parser.add_argument('--container', default='agps')
    parser.add_argument('--start-driver', action='store_true')
    parser.add_argument('--frames', type=int, default=20, help='Live frame limit; zero runs until Ctrl+C')
    parser.add_argument('--render-every', type=int, default=10,
                        help='Live display artifact interval; every processed frame still saves all XYZ/predictions')
    parser.add_argument('--confirm-sensor-frame', action='store_true',
                        help='Confirm 1.8m level installation and X-forward/Y-left axes')
    args = parser.parse_args()
    if args.frames < 0:
        parser.error('--frames must be nonnegative')
    if args.render_every < 1:
        parser.error('--render-every must be positive')
    if args.mode == 'offline' and args.input is None:
        parser.error('--input is required for offline mode')
    if args.mode != 'reference' and not args.confirm_sensor_frame and args.transform is None:
        parser.error('Confirm sensor frame or supply a verified model_from_input transform')
    transform = rigid_transform(json.loads(args.transform.read_text()) if args.transform else None)
    name = datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S_%f')
    output = args.output or BASE/'runs'/(name+'_'+args.mode)
    output.mkdir(parents=True, exist_ok=False)
    print('OUTPUT', output, flush=True)
    engine = Engine(args.source, args.config, args.checkpoint)
    write_json(output/'model_identity.json', engine.identity)
    records = []
    source = None
    status = 'completed'
    failure = None
    try:
        if args.mode == 'reference':
            inputs = BASE/'source_job3999_20261126/XSIM_PointPillars_deploy_source/reference_samples'
            for path in sorted(inputs.glob('*_xyz.npy')):
                key = path.name[:-8]
                metadata = json.loads(path.with_name(key+'_metadata.json').read_text())
                records.append(save_frame(engine, output, np.load(path, allow_pickle=False), key,
                    metadata, transform, path.with_name(key+'_predictions.npz'), html=True))
                print(key, json.dumps(records[-1]['comparison']), flush=True)
        elif args.mode == 'offline':
            metadata = json.loads(args.metadata.read_text()) if args.metadata else dict(input=str(args.input))
            metadata = metadata.get('source', metadata)
            records.append(save_frame(engine, output, np.load(args.input,allow_pickle=False), 'frame000001',
                                      metadata, transform, html=True))
            print(json.dumps(records[-1]['class_counts']), flush=True)
        else:
            from .live import LiveSource
            source = LiveSource(args.container, args.start_driver, output/'ros-source.log')
            previous = 0
            while args.frames == 0 or len(records) < args.frames:
                seq, metadata, payload = source.read(after=previous)
                read_begin = time.perf_counter()
                xyz = decode_wire(metadata, payload)
                metadata.update(source_sequence=seq, skipped_since_previous=max(0,seq-previous-1),
                                raw_decode_ms=(time.perf_counter()-read_begin)*1000)
                previous = seq
                result = save_frame(engine, output, xyz, f'frame{seq:08d}', metadata,
                                    transform, html=not records, raw_payload=payload,
                                    render_frame=len(records) % args.render_every == 0)
                records.append(result)
                print(json.dumps(dict(frame=seq, points=result['counts']['final'],
                     classes=result['class_counts'], timing=result['timings'])),flush=True)
    except KeyboardInterrupt:
        status = 'interrupted'
    except Exception as exc:
        status, failure = 'failed', str(exc)
        raise
    finally:
        if source is not None:
            source.close()
        summary = dict(mode=args.mode, status=status, error=failure, processed_frames=len(records),
                       processed_source_sequences=[r['source'].get('source_sequence') for r in records],
                       skipped_source_frames=sum(r['source'].get('skipped_since_previous',0) for r in records),
                       results=[str(output/r['frame_id']/'result.json') for r in records])
        summary['source_buffer_capacity'] = 1
        summary['visual_artifact_interval_processed_frames'] = args.render_every if source else 1
        if source is not None:
            summary['source_clouds_received'] = source.sequence
            summary['skipped_by_latest_frame_policy'] = source.sequence - len(records)
            summary['upstream_packet_loss_measured'] = False
            span = (source.last_received_monotonic-source.first_received_monotonic
                    if source.sequence > 1 else 0)
            summary['source_receive_rate_hz'] = (source.sequence-1)/span if span > 0 else None
        write_json(output/'summary.json', summary)
        if records:
            from .visualize import render
            last = output/records[-1]['frame_id']
            if not (last/'bev.png').exists():
                with np.load(last/'predictions.npz', allow_pickle=False) as d:
                    pred = {k:d[k] for k in ('pred_boxes','pred_scores','pred_labels')}
                render(last, np.load(last/'model_xyz.npy', allow_pickle=False), pred)
            items = [r['frame_id'] for r in records if (output/r['frame_id']/'bev.png').exists()]
            options = ''.join(f'<option value="{name}">{name}</option>' for name in items)
            html = '<!doctype html><meta charset="utf-8"><title>XSIM FP32 results</title>'
            html += '<style>body{font:16px sans-serif;margin:24px;background:#eef2f6}img{max-width:95vw;max-height:85vh}</style>'
            html += '<h2>XSIM PointPillars / FP32 / model coordinates</h2>'
            html += f'<p><a href="{records[0]["frame_id"]}/cloud_boxes.html">First-frame interactive 3D</a> · <a href="summary.json">Summary</a></p>'
            html += f'<select onchange="document.getElementById(\'view\').src=this.value+\'/bev.png\'">{options}</select><br>'
            html += f'<img id="view" src="{items[0]}/bev.png">'
            (output/'index.html').write_text(html)
    print('SAVED', output, flush=True)


if __name__ == '__main__':
    main()
