"""Honest proposal union and image-guided geometry suggestions, never truth."""
import copy
import math
import numpy as np


def corners(box):
    x, y, z, dx, dy, dz, yaw = box
    a = np.array([[sx*dx/2, sy*dy/2, sz*dz] for sz in (0, 1) for sy in (-1, 1) for sx in (-1, 1)])
    c, s = np.cos(yaw), np.sin(yaw)
    return a @ np.array([[c,-s,0],[s,c,0],[0,0,1]]).T + [x,y,z]


def transform_box(box, T):
    """Preserve metric size; reject roll/pitch that a yaw-only format cannot express."""
    box = np.asarray(box, float)
    T = np.asarray(T, float)
    if box.shape != (7,) or T.shape != (4,4) or not np.isfinite(box).all() or not np.isfinite(T).all() or np.any(box[3:6] <= 0):
        raise ValueError('invalid metric box transform')
    if (not np.allclose(T[3],[0,0,0,1],atol=1e-6)
            or not np.allclose(T[:3,:3].T@T[:3,:3],np.eye(3),atol=1e-6)
            or not np.isclose(np.linalg.det(T[:3,:3]),1,atol=1e-6)):
        raise ValueError('box transform must be rigid, right handed')
    if not np.allclose(T[:3,2], [0,0,1], atol=1e-4, rtol=0):
        raise ValueError('nonvertical_box_transform_needs_full_rotation_review')
    center = (T @ [box[0],box[1],box[2]+box[5]/2,1])[:3]
    axis = T[:3,:3] @ [np.cos(box[6]),np.sin(box[6]),0]
    return [float(center[0]),float(center[1]),float(center[2]-box[5]/2),
            *box[3:6].tolist(),float(np.arctan2(axis[1],axis[0]))]


def box_iou_2d(a, b):
    x0,y0,x1,y1 = max(a[0],b[0]),max(a[1],b[1]),min(a[2],b[2]),min(a[3],b[3])
    i = max(0,x1-x0)*max(0,y1-y0)
    return i/max(1e-8,(a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-i)


def pixel_bounds(box, geometry):
    from calibration_system.perception.fusion.projection import project_pixels
    cam = corners(box) @ geometry.camera_from_model[:3,:3].T + geometry.camera_from_model[:3,3]
    if np.any(cam[:,2] <= .05):
        return None
    uv = project_pixels(cam, geometry.camera.K, geometry.camera.D)
    if not np.isfinite(uv).all():
        return None
    return [float(uv[:,0].min()),float(uv[:,1].min()),float(uv[:,0].max()),float(uv[:,1].max())]


def proposal_objects(prediction, source, geometry, transform=None, threshold=.25):
    objects = []
    # Annotation must not inherit the online top-50 bridge truncation.
    if 'native_prediction' in prediction:
        native=prediction['native_prediction']
        mapped=[(i,box,score,label) for i,(box,score,label) in enumerate(zip(native['boxes'],native['scores'],native['labels']))
                if native['classes'][label] in ('pedestrian','car')]
        proposals=[(i,box[:7],score,0 if native['classes'][label]=='pedestrian' else 2)for i,box,score,label in mapped]
    else:
        proposals=[(i,box,score,label)for i,(box,score,label)in enumerate(zip(prediction['boxes'],prediction['scores'],prediction['labels']))]
    for index,box,score,label in proposals:
        if score < threshold or label not in (0,2):
            continue
        box = transform_box(box,transform) if transform is not None else list(box)
        uv = pixel_bounds(box,geometry)
        if uv is None or uv[2] <= 0 or uv[3] <= 0 or uv[0] >= geometry.camera.width or uv[1] >= geometry.camera.height:
            continue  # Original uncropped model predictions are retained separately.
        objects.append(dict(id=f'{source}_{index:03d}',class_name='Pedestrian' if label==0 else 'Car',
            box=box,score=float(score),score_kind='native_3d_model_score',source=source,
            proposal_index=index,review_status='unreviewed',ground_truth=False,
            bbox_xyxy=uv,review_flags=['orientation_and_extent_unverified'],evidence=[]))
    return objects


def combine(primary, secondary):
    """Preserve primary geometry and scores, attach agreement; never average scores."""
    result=copy.deepcopy(primary)
    used_primary=set()
    for other in secondary:
        matches=[]
        for i,obj in enumerate(result[:len(primary)]):
            if i in used_primary:continue
            if obj['class_name']!=other['class_name']:
                continue
            a,b=np.asarray(obj['box']),np.asarray(other['box'])
            distance=float(np.linalg.norm(a[:3]-b[:3]))
            if distance<.6 and box_iou_2d(obj['bbox_xyxy'],other['bbox_xyxy'])>.35:
                matches.append((distance,i))
        if matches:
            _,i=min(matches);used_primary.add(i);result[i]['evidence'].append(dict(kind='other_model_proposal',
                source=other['source'],box=other['box'],score=other['score'],score_kind=other['score_kind']))
        else:
            value=copy.deepcopy(other);value['review_flags'].append('models_disagree_or_single_teacher')
            result.append(value)
    return result


def camera_assistance(objects, detections):
    result=copy.deepcopy(objects)
    for obj in result:
        matches=[d for d in detections if d['class_name']==obj['class_name']
                 and box_iou_2d(obj['bbox_xyxy'],d['bbox_xyxy'])>.25]
        obj['image_support']=bool(matches)
        obj['image_matches']=matches
        if not matches:obj['review_flags'].append('no_image_support_not_proof_of_false_positive')
    return result


def fit_image_regions(points, geometry, detections, existing):
    """Unmatched image boxes yield explicitly unscored partial geometry suggestions."""
    from calibration_system.perception.fusion.projection import project_pixels
    from scipy.spatial import cKDTree
    points=np.asarray(points,float)
    cam=points @ geometry.camera_from_model[:3,:3].T + geometry.camera_from_model[:3,3]
    positive=cam[:,2]>.1
    pixels=np.full((len(points),2),np.nan)
    pixels[positive]=project_pixels(cam[positive],geometry.camera.K,geometry.camera.D)
    ground=geometry.profile['ground_alignment']['ground_z_model_m']
    result=[]
    for index,d in enumerate(detections):
        if d['class_name']!='Pedestrian' or any(o['class_name']=='Pedestrian'and box_iou_2d(o['bbox_xyxy'],d['bbox_xyxy'])>.4 for o in existing):
            continue
        x0,y0,x1,y1=d['bbox_xyxy'];w=x1-x0
        mask=(positive & (pixels[:,0]>=x0+.1*w)&(pixels[:,0]<=x1-.1*w)
              &(pixels[:,1]>=y0)&(pixels[:,1]<=y1)&(points[:,2]>ground+.15)&(points[:,2]<ground+2.6))
        selected=points[mask]
        if len(selected)<12:
            continue
        # Bounded connectivity, not accumulating moving subjects across frames.
        if len(selected)>12000:selected=selected[np.linspace(0,len(selected)-1,12000,dtype=int)]
        tree=cKDTree(selected);seen=set();clusters=[]
        for start in range(len(selected)):
            if start in seen:continue
            queue=[start];seen.add(start);group=[]
            while queue:
                at=queue.pop();group.append(at)
                for nxt in tree.query_ball_point(selected[at],.22):
                    if nxt not in seen:seen.add(nxt);queue.append(nxt)
            if len(group)>=12:clusters.append(selected[group])
        suggestions=[]
        for cluster in clusters:
            lo,hi=np.percentile(cluster,[2,98],axis=0);extent=hi-lo+.08
            if not(.12<=extent[0]<=1.5 and .12<=extent[1]<=1.5 and .4<=extent[2]<=2.5):continue
            center=(lo+hi)/2;box=[float(center[0]),float(center[1]),float(lo[2]-.04),*extent.tolist(),0.]
            suggestions.append((float(np.linalg.norm(center[:2])),box,len(cluster)))
        for rank,(_,box,count) in enumerate(sorted(suggestions)[:2]):
            result.append(dict(id=f'image_geometry_{index:03d}_{rank}',class_name='Pedestrian',box=box,
                score=None,score_kind='no_3d_model_score',source='image_guided_single_scan_geometry',
                image_confidence=float(d['confidence']),bbox_xyxy=pixel_bounds(box,geometry),
                observed_support_points=count,review_status='unreviewed',ground_truth=False,
                review_flags=['not_a_model_3d_detection','partial_observed_extent_only','yaw_unknown',
                              'background_or_chair_cluster_possible'],evidence=[d]))
    return result
