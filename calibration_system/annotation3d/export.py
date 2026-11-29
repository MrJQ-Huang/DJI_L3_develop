"""Readable prelabels and an isolated SUSTechPOINTS scene export."""
from collections import Counter
from dataclasses import replace
import json
from pathlib import Path
import shutil
import time
import uuid

import numpy as np

from .dataset import ROOT, read, write, sha, output_session, verify_plan, verify_sources
from .candidates import (proposal_objects, combine, camera_assistance, fit_image_regions,
                         pixel_bounds, box_iou_2d)


def pcd(path, points):
    a=np.ascontiguousarray(points,dtype='<f4')
    if a.ndim!=2 or a.shape[1]!=4 or not np.isfinite(a).all():raise ValueError('PCD requires finite Nx4')
    header=('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n'
            f'COUNT 1 1 1 1\nWIDTH {len(a)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(a)}\nDATA binary\n')
    Path(path).parent.mkdir(parents=True,exist_ok=True)
    with Path(path).open('wb')as f:f.write(header.encode());f.write(a.tobytes())


def psr(obj):
    x,y,z,dx,dy,dz,yaw=obj['box']
    score='无3D分数'if obj['score']is None else f'{obj["score"]:.2f}'
    return dict(psr=dict(position=dict(x=x,y=y,z=z+dz/2),scale=dict(x=dx,y=dy,z=dz),
                        rotation=dict(x=0.,y=0.,z=yaw)),
                obj_type=obj['class_name'],obj_id=str(obj['track_id']),
                obj_attr=f'待复核 | {obj["source"]} | {score}')


def box_support(box, points):
    x,y,z,dx,dy,dz,yaw=box
    relative=points[:,:3]-[x,y,z]
    c,s=np.cos(yaw),np.sin(yaw)
    px=relative[:,0]*c+relative[:,1]*s;py=-relative[:,0]*s+relative[:,1]*c
    return int(np.count_nonzero((abs(px)<=dx/2)&(abs(py)<=dy/2)&(relative[:,2]>=0)&(relative[:,2]<=dz)))


def review_priority(objects,detections,old_roi=None):
    """Geometry fits never count as recovery of a native detector miss."""
    flags=set(f for o in objects for f in o['review_flags'])
    native=[o for o in objects if o['score']is not None and o['class_name']=='Pedestrian']
    if any(d['class_name']=='Pedestrian'and not any(o.get('bbox_xyxy')and box_iou_2d(o['bbox_xyxy'],d['bbox_xyxy'])>.4 for o in native)for d in detections):
        flags.add('image_person_without_3d_model_match')
    if old_roi:
        flags.add('historical_operator_roi_available_not_3d_truth')
        if not any(o.get('bbox_xyxy')and box_iou_2d(o['bbox_xyxy'],old_roi['bbox_xyxy'])>.5 for o in native):
            flags.add('known_native_model_roi_miss_geometry_suggestion_not_recovery')
    priority=(10 if'known_native_model_roi_miss_geometry_suggestion_not_recovery'in flags else 0)+(5 if'image_person_without_3d_model_match'in flags else 0)+len(flags)
    return priority,sorted(flags)


def seal_predictions(session):
    """Copy completed offline runs out of transient online runtimes and hash-bind them."""
    session=output_session(session);plan=read(session/'plan.json');verify_plan(plan)
    for teacher,folder in [('bevfusion_l','bevfusion'),('custom_cl','bev')]:
        source=ROOT/f'data/{folder}/runtime/annotation3d-{plan["session"]}'
        run=read(source/'summary.json')
        if not run.get('completed')or run.get('errors')or len(run['records'])!=len(plan['tasks'])or run['plan_sha256']!=sha(session/'plan.json'):
            raise ValueError('teacher run is incomplete or does not match plan')
        destination=session/'predictions'/teacher;destination.mkdir(parents=True,exist_ok=True)
        manifest_file=destination/'run.json'
        if manifest_file.exists():
            manifest=read(manifest_file)
            if manifest['plan_sha256']!=sha(session/'plan.json'):raise ValueError('sealed run plan changed')
            for f,h in manifest['files'].items():
                if sha(destination/f)!=h:raise ValueError('sealed prediction changed')
            continue
        files={}
        for task in plan['tasks']:
            name=task['frame_id']+'.json';value=read(source/name)
            if value['plan_sha256']!=sha(session/'plan.json')or value['source_metadata_sha256']!=task['metadata_sha256']:
                raise ValueError('teacher frame binding differs before sealing')
            if (destination/name).exists():
                if sha(destination/name)!=sha(source/name):raise ValueError('incomplete copy differs')
            else:shutil.copyfile(source/name,destination/name)
            files[name]=sha(destination/name)
        write(manifest_file,dict(schema='agps-annotation3d-sealed-teacher-v1',teacher=teacher,
            plan_sha256=sha(session/'plan.json'),files=files,run=run,
            original_run_summary_sha256=sha(source/'summary.json'),ground_truth=False))


def read_teacher(task,plan,teacher,session):
    folder=session/'predictions'/teacher
    manifest=read(folder/'run.json')
    p=folder/(task['frame_id']+'.json')
    if manifest['plan_sha256']!=sha(session/'plan.json')or sha(p)!=manifest['files'][p.name]:
        raise ValueError('sealed teacher run or prediction changed')
    value=read(p)
    if (value['frame_id']!=task['frame_id']or value['source_metadata_sha256']!=task['metadata_sha256']
            or value['image_sha256']!=task['image_sha256']or value['cloud_sha256']!=task['cloud_sha256']
            or value['teacher']!=teacher or value['ground_truth']is not False
            or value['plan_sha256']!=manifest['plan_sha256']):
        raise ValueError('teacher prediction source mismatch')
    return value,p


def build_export(session):
    import cv2
    from calibration_system.bevfusion.config import BevFusionConfig
    from calibration_system.bevfusion.geometry import FusionGeometry
    from calibration_system.bev.adapters import Inputs
    from calibration_system.bev.backend import _undistort_frame
    from .tracking import associate_tracks
    session=output_session(session);plan=read(session/'plan.json');verify_plan(plan)
    if any((session/name).exists()for name in ('export.json','viewer','annotations/auto','review_queue.json')):
        raise FileExistsError('annotation export/assets already exist; never overwrite editable data')
    stage=session/('.export-stage-'+uuid.uuid4().hex);stage.mkdir()
    cfg=BevFusionConfig.from_file(ROOT/'deploy/bevfusion/configs/frontend.json');g=FusionGeometry(cfg)
    groups={};tasks={t['frame_id']:t for t in plan['tasks']};queue=[];records=[]
    rois=read(ROOT/'data/bev/verification/walking-analysis/manual-visual/coarse-person-rois.json')['frames']
    roi_by_sha={r['image_sha256']:r for r in rois}
    for i,task in enumerate(plan['tasks']):
        frame=Inputs(replace(cfg,recording_root=str(ROOT/task['recording'])),time.monotonic).recorded(task['metadata'])
        verify_sources(task);g.validate_inputs(frame.request,frame.metadata)
        primary,primary_path=read_teacher(task,plan,'bevfusion_l',session)
        secondary,secondary_path=read_teacher(task,plan,'custom_cl',session)
        yp=session/'predictions/yolo_image'/(task['frame_id']+'.json');image_pred=read(yp)
        if image_pred['image_sha256']!=task['image_sha256']or image_pred['source_metadata_sha256']!=task['metadata_sha256']:
            raise ValueError('image assistance source mismatch')
        detections=image_pred['detections']
        objects=proposal_objects(primary['prediction'],'bevfusion_l',g,threshold=plan['proposal_threshold'])
        T=g.T@np.linalg.inv(np.asarray(secondary['geometry']['T_model_from_lidar']))
        other=proposal_objects(secondary['prediction'],'custom_cl',g,T,plan['proposal_threshold'])
        objects=camera_assistance(combine(objects,other),detections)
        xyz=frame.xyz@g.T[:3,:3].T+g.T[:3,3]
        # Only a geometry suggestion when image evidence has no corresponding proposal.
        objects+=fit_image_regions(xyz,g,detections,objects)
        for obj in objects:
            obj['support_points']=box_support(obj['box'],xyz)
            if obj['support_points']<12:obj['review_flags'].append('sparse_measured_support')
            bottom_gap=obj['box'][2]-g.profile['ground_alignment']['ground_z_model_m']
            if abs(bottom_gap)>.3:obj['review_flags'].append('box_bottom_far_from_ground_may_be_seated_or_incomplete')
        item=dict(frame_id=task['frame_id'],timestamp=task['timestamp'],scene=task['scene'],
            partition=task['partition'],objects=objects,ground_truth=False,review_status='unreviewed',
            exhaustive_3d=False,scope=plan['scope'],source=task,
            evidence=dict(bevfusion=dict(path=str(primary_path.relative_to(ROOT)),sha256=sha(primary_path)),
                          custom=dict(path=str(secondary_path.relative_to(ROOT)),sha256=sha(secondary_path)),
                          image=dict(path=str(yp.relative_to(ROOT)),sha256=sha(yp))))
        groups.setdefault(task['scene'],[]).append(item)
        old_roi=roi_by_sha.get(task['image_sha256'])
        priority,flags=review_priority(objects,detections,old_roi)
        queue.append(dict(frame_id=task['frame_id'],scene=task['scene'],priority=priority,
                          flags=sorted(flags),objects=len(objects),review_status='unreviewed'))
        # All in-camera measured points, no display point decimation; original complete scan remains referenced.
        camera=xyz@g.camera_from_model[:3,:3].T+g.camera_from_model[:3,3]
        q=camera@g.camera.K.T;z=camera[:,2]
        u=q[:,0]/np.maximum(z,1e-8);v=q[:,1]/np.maximum(z,1e-8)
        mask=(z>.05)&(u>=0)&(u<g.camera.width)&(v>=0)&(v<g.camera.height)
        visible=np.column_stack((xyz[mask],frame.intensity[mask]))
        scene=stage/'viewer/data'/task['scene'];fid=task['frame_id']
        pcd(scene/'lidar'/(fid+'.pcd'),visible)
        image=_undistort_frame(frame.image_bgr,g)
        image_file=scene/'camera/CAM01'/(fid+'.png');image_file.parent.mkdir(parents=True,exist_ok=True)
        if not cv2.imwrite(str(image_file),image):raise OSError('viewer image export failed')
        write(scene/'calib/camera/CAM01.json',dict(extrinsic=g.camera_from_model.reshape(-1).tolist(),intrinsic=g.camera.K.reshape(-1).tolist()))
        write(scene/'desc.json',dict(description='CAM01前方人员/车 · 自动预标注待复核 · 非完整360°标注',
                                    partition=task['partition'],ground_truth=False))
        record=dict(frame_id=fid,scene=task['scene'],full_point_count=len(frame.xyz),
            viewer_point_count=len(visible),point_selection='all_in_camera_pinhole_FOV_no_point_decimation',
            viewer_image_preprocess='undistort_raw_to_same_K',viewer_image_sha256=sha(image_file),
            source_image_sha256=task['image_sha256'],source_cloud_sha256=task['cloud_sha256'])
        records.append(record)
        if i%40==0:print(f'exported raw views {i+1}/{len(plan["tasks"])}',flush=True)
    all_frames=[]
    for scene,frames in groups.items():
        linked=associate_tracks(frames)
        track_ids=sorted({o['track_id']for f in linked for o in f['objects']})
        ids={k:i+1 for i,k in enumerate(track_ids)}
        for f in linked:
            for obj in f['objects']:
                obj['temporal_track_id']=obj['track_id'];obj['track_id']=str(ids[obj['track_id']])
            labels=stage/'viewer/data'/scene/'label'/(f['frame_id']+'.json')
            if labels.exists():raise FileExistsError('refuse overwriting possibly edited labels')
            write(labels,[psr(o)for o in f['objects']])
            f['viewer_label_sha256']=sha(labels)
            write(stage/'annotations/auto'/(f['frame_id']+'.json'),f)
            all_frames.append(f)
    queue.sort(key=lambda q:(-q['priority'],q['scene'],q['frame_id']))
    write(stage/'review_queue.json',dict(schema='agps-annotation3d-review-queue-v1',frames=queue,
        all_require_human_review=True,automatic_approval=False))
    summary=dict(schema='agps-annotation3d-export-v1',completed=True,frames=len(all_frames),
        objects=sum(len(f['objects'])for f in all_frames),reviewed_frames=0,ground_truth_frames=0,
        counts_by_source=dict(Counter(o['source']for f in all_frames for o in f['objects'])),
        scene_counts=dict(Counter(f['scene']for f in all_frames)),scope=plan['scope'],
        model_score_kind='original_raw_scores_not_cross_model_calibrated',records=records,
        no_interpolation_created_before_review=True,source_plan_sha256=sha(session/'plan.json'))
    verify_plan(plan)
    # Publish complete assets only after inference/export succeeds. Leave a failed stage for inspection.
    for name in ('viewer','annotations/auto','review_queue.json'):
        destination=session/name
        if destination.exists():raise FileExistsError('export destination appeared during staging')
        destination.parent.mkdir(parents=True,exist_ok=True)
        (stage/name).rename(destination)
    summary['export_code_sha256']={str(p.relative_to(ROOT)):sha(p)for p in [Path(__file__),
        ROOT/'calibration_system/annotation3d/candidates.py',ROOT/'calibration_system/annotation3d/tracking.py']}
    write(session/'export.json',summary)
    return summary
