#!/usr/bin/env python3
"""Render a versioned image snapshot from saved 3D drafts, not live detections."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))


def projected_edges(label,E,K):
    import numpy as np
    p=label['psr'];pos=np.array([p['position'][k]for k in 'xyz'],float)
    size=np.array([p['scale'][k]for k in 'xyz'],float)
    x,y,z=[p['rotation'][k]for k in 'xyz']
    cx,sx,cy,sy,cz,sz=np.cos(x),np.sin(x),np.cos(y),np.sin(y),np.cos(z),np.sin(z)
    Rx=np.array([[1,0,0],[0,cx,-sx],[0,sx,cx]])
    Ry=np.array([[cy,0,sy],[0,1,0],[-sy,0,cy]])
    Rz=np.array([[cz,-sz,0],[sz,cz,0],[0,0,1]])
    # Same ZYX convention as the pinned SUSTechPOINTS PSR renderer.
    local=np.array([[a,b,c]for c in (-.5,.5)for b in (-.5,.5)for a in (-.5,.5)])*size
    points=(local@(Rz@Ry@Rx).T+pos)@E[:3,:3].T+E[:3,3]
    segments=[];visible=[]
    for i in range(8):
        for j in range(i+1,8):
            if (i^j)not in (1,2,4):continue
            a,b=points[i].copy(),points[j].copy()
            if a[2]<.05 and b[2]<.05:continue
            if a[2]<.05:a=a+(.05-a[2])/(b[2]-a[2])*(b-a)
            if b[2]<.05:b=b+(.05-b[2])/(a[2]-b[2])*(a-b)
            uv=np.array([a,b])@K.T;uv=uv[:,:2]/uv[:,2:]
            if not np.isfinite(uv).all():continue
            visible.extend(uv.tolist());segments.append(np.clip(uv,-1000000,1000000).astype(int))
    return segments,visible


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--session',type=Path,default=ROOT/'data/annotation3d/sessions/lab_cam1_at128_20261110_01')
    a=p.parse_args()
    import cv2
    import numpy as np
    from calibration_system.annotation3d.dataset import output_session,read,write,sha
    from calibration_system.annotation3d.reviewed import collect_reviewed
    s=output_session(a.session);plan,reviewed,_=collect_reviewed(s)
    receipts={r['frame_id']:r['review']for r in reviewed};assets=read(s/'source_assets.json')['files']
    parent=s/'images_with_boxes';parent.mkdir(exist_ok=True)
    version=1
    while (parent/f'{version:03d}').exists():version+=1
    out=parent/f'{version:03d}';out.mkdir()
    summary=dict(schema='agps-annotation3d-image-snapshot-v1',completed=False,
        kind='saved_3d_draft_projection_not_retrained_model',records=[],labels_modified=False)
    try:
        for task in plan['tasks']:
            scene=task['scene'];fid=task['frame_id'];root=s/'viewer/data'/scene
            image_path=root/'camera/CAM01'/(fid+'.png');calib=root/'calib/camera/CAM01.json'
            for source in (image_path,calib):
                if sha(source)!=assets[str(source.relative_to(ROOT))]:raise ValueError('sealed image/calibration changed')
            edited=s/'annotations/edited'/scene/(fid+'.json')
            label=edited if edited.exists()else root/'label'/(fid+'.json')
            raw=label.read_bytes();digest=hashlib.sha256(raw).hexdigest();labels=json.loads(raw)
            confirmed=fid in receipts and receipts[fid]['label_sha256']==digest
            image=cv2.imread(str(image_path));c=read(calib);E=np.array(c['extrinsic']).reshape(4,4);K=np.array(c['intrinsic']).reshape(3,3)
            if image is None:raise ValueError('exported image unreadable')
            h,w=image.shape[:2];color=(70,190,60)if confirmed else(0,180,255)
            for obj in labels:
                edges,points=projected_edges(obj,E,K)
                for edge in edges:
                    ok,q0,q1=cv2.clipLine((0,0,w,h),tuple(edge[0]),tuple(edge[1]))
                    if ok:cv2.line(image,q0,q1,color,2,cv2.LINE_AA)
                if points:
                    at=np.min(points,axis=0);x=int(np.clip(at[0],0,w-1));y=int(np.clip(at[1]-8,55,h-10))
                    cv2.putText(image,f'{obj["obj_type"]} #{obj["obj_id"]}',(x,y),cv2.FONT_HERSHEY_SIMPLEX,.65,color,2,cv2.LINE_AA)
            cv2.rectangle(image,(0,0),(w,42),(24,24,24),-1)
            text='HUMAN REVIEWED - CAM01 PERSON/CAR SCOPE'if confirmed else'UNREVIEWED 3D LABEL PROPOSALS - NOT GROUND TRUTH'
            cv2.putText(image,text,(14,28),cv2.FONT_HERSHEY_SIMPLEX,.68,color,2,cv2.LINE_AA)
            target=out/scene/(fid+'.jpg');target.parent.mkdir(parents=True,exist_ok=True)
            if not cv2.imwrite(str(target),image,[cv2.IMWRITE_JPEG_QUALITY,94]):raise OSError('image write failed')
            summary['records'].append(dict(frame_id=fid,scene=scene,path=str(target.relative_to(out)),
                label_source=str(label.relative_to(ROOT)),label_sha256=digest,boxes=len(labels),human_reviewed=confirmed,
                saved_label_changed_during_export=sha(label)!=digest,image_sha256=sha(target)))
        summary['completed']=True
    finally:write(out/'manifest.json',summary)
    print(json.dumps(dict(folder=str(out),images=len(summary['records']),completed=summary['completed']),ensure_ascii=False))


if __name__=='__main__':main()
