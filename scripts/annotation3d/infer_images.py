#!/usr/bin/env python3
"""Private offline YOLO assistance. Image confidence is never a 3D score."""
import argparse
import os
from pathlib import Path
import sys
import time

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--session',required=True,type=Path);a=p.parse_args()
    from calibration_system.annotation3d.dataset import read,write,verify_plan,verify_sources,sha,output_session
    from scripts.annotation3d.infer_3d import idle
    session=output_session(a.session);plan=read(session/'plan.json');verify_plan(plan)
    os.environ['YOLO_CONFIG_DIR']=str(ROOT/'data/annotation3d/runtime/yolo-settings')
    os.environ.setdefault('OMP_NUM_THREADS','2')
    import torch
    import numpy as np
    import cv2
    from ultralytics import YOLO
    torch.set_num_threads(2);cv2.setNumThreads(1)
    weights=ROOT/'data/perception/models/yolov8m.pt';before=sha(weights);model=YOLO(str(weights))
    out=session/'predictions/yolo_image';out.mkdir(parents=True,exist_ok=True);count=0
    try:
        for task in plan['tasks']:
            idle()
            destination=out/(task['frame_id']+'.json')
            if destination.exists():
                cached=read(destination)
                if cached.get('source_metadata_sha256')!=task['metadata_sha256'] or cached.get('image_sha256')!=task['image_sha256'] or cached.get('weight_sha256')!=before:
                    raise ValueError('cached image prediction binding mismatch')
                continue
            source=verify_sources(task);row=read(source);image_path=ROOT/task['recording']/row['image']['path']
            if sha(image_path)!=task['image_sha256']:raise ValueError('source image changed')
            raw=np.load(image_path,allow_pickle=False)if image_path.suffix=='.npy'else cv2.imread(str(image_path))
            if raw is None or raw.shape!=(row['request']['height'],row['request']['width'],3):raise ValueError('image geometry changed')
            result=model.predict(raw,classes=[0,2],conf=.25,imgsz=960,half=True,device=0,verbose=False,save=False)[0]
            detections=[dict(class_name='Pedestrian'if int(b.cls)==0 else'Car',confidence=float(b.conf),
                bbox_xyxy=b.xyxy[0].cpu().tolist(),source='yolov8m_image_only',ground_truth=False)for b in result.boxes]
            write(destination,dict(schema='agps-annotation3d-image-assistance-v1',frame_id=task['frame_id'],
                source_metadata_sha256=task['metadata_sha256'],image_sha256=task['image_sha256'],
                weight_sha256=before,ground_truth=False,detections=detections))
            count+=1
            if count%20==0:print('image assistance',count,flush=True)
    finally:
        assert sha(weights)==before
    verify_plan(plan);print('image assistance completed',count)


if __name__=='__main__':main()
