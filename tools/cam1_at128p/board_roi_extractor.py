#!/usr/bin/python3
"""Extract per-scene FAST-Calib board ROIs from static AT128P recordings.

This is the automatic plane/circle audit used for the verified cam1 session.
Review every ``planes.png`` before accepting the default ``plane1`` candidate.
Original images and rosbag files are opened read-only.
"""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
import json, sqlite3, argparse, math
from pathlib import Path
import cv2
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy.spatial import cKDTree
from scipy import ndimage
from scipy.optimize import least_squares
try:
    from .camera_identity import resolve_camera_identity
except ImportError:
    from camera_identity import resolve_camera_identity

ROOT=None
OUT=None
SCENES=[]
INTR=None
K=None
D=None
IDENTITY=None
HOLES=np.array([[-.25,-.2,0],[.25,-.2,0],[-.25,.2,0],[.25,.2,0]])
MARKERS={1:(-.55,-.35),2:(.55,-.35),3:(-.55,.35),4:(.55,.35)}
OFF=np.array([[-.1,-.1,0],[.1,-.1,0],[.1,.1,0],[-.1,.1,0]])

def configure(session, intrinsics, output=None, serial=None, allow_legacy_identity=False):
    global ROOT, OUT, SCENES, INTR, K, D, IDENTITY
    ROOT=Path(session).expanduser().resolve()
    OUT=(Path(output).expanduser().resolve() if output else ROOT/'calibration_results')
    INTR=Path(intrinsics).expanduser().resolve()
    SCENES=sorted(item for item in ROOT.glob('scene_*') if item.is_dir())
    if len(SCENES)<3:
        raise RuntimeError(f'{ROOT} 中至少需要 3 个 scene_* 目录')
    intr=json.loads(INTR.read_text(encoding='utf-8'))
    IDENTITY=resolve_camera_identity(SCENES,intr,serial,allow_legacy_identity)
    K=np.array(intr['K']);D=np.array(intr['D'])
    size=intr.get('image_size')
    if size is None and 'image_width' in intr and 'image_height' in intr:
        size=[intr['image_width'],intr['image_height']]
    if not size:
        raise RuntimeError('内参缺少图像分辨率，无法核验采集数据')
    for scene in SCENES:
        image=cv2.imread(str(scene/'image.png'))
        if image is None or list(size)!=[image.shape[1],image.shape[0]]:
            raise RuntimeError(f'{scene.name} 原图无法读取或分辨率与内参不一致')
    OUT.mkdir(parents=True,exist_ok=True)

def dump(path,data):
    path.write_text(json.dumps(data,indent=2,ensure_ascii=False))

def read_frame(scene,index):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2
    db=next((scene/'at128p').glob('*.db3'))
    with sqlite3.connect('file:'+str(db)+'?mode=ro',uri=True) as conn:
        rec=conn.execute('SELECT timestamp,data FROM messages ORDER BY timestamp LIMIT 1 OFFSET ?',(int(index),)).fetchone()
    msg=deserialize_message(rec[1],PointCloud2)
    assert msg.height==1 and not msg.is_bigendian
    offsets={f.name:f.offset for f in msg.fields}
    dtype=np.dtype({'names':['x','y','z','ring'],'formats':['<f4','<f4','<f4','<u2'],
       'offsets':[offsets[f] for f in ['x','y','z','ring']], 'itemsize':msg.point_step})
    data=np.frombuffer(msg.data,dtype=dtype,count=msg.width)
    xyz=np.column_stack([data[k] for k in ['x','y','z']])
    valid=np.isfinite(xyz).all(1)&(np.linalg.norm(xyz,axis=1)>.3)
    return xyz[valid],data['ring'][valid], {'host_ns':rec[0],'sensor_ns':msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,'frame_id':msg.header.frame_id}

def camera(scene):
    im=cv2.imread(str(scene/'image.png'))
    params = (cv2.aruco.DetectorParameters()
              if hasattr(cv2.aruco, "DetectorParameters")
              else cv2.aruco.DetectorParameters_create())
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250)
    # OpenCV 4.7 introduced ArucoDetector.  Ubuntu 22.04 ships OpenCV 4.5,
    # whose compatible API is the module-level detectMarkers function.
    if hasattr(cv2.aruco, "ArucoDetector"):
        corners, ids, _ = cv2.aruco.ArucoDetector(dictionary, params).detectMarkers(im)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(im, dictionary, parameters=params)
    if ids is None or sorted(ids.flatten().tolist())!=[1,2,3,4]:
        raise ValueError('Missing marker')
    obj=np.concatenate([OFF+[*MARKERS[int(i)],0] for i in ids.flatten()])
    image=np.concatenate(corners).reshape(-1,2).astype(float)
    ok,rv,tv=cv2.solvePnP(obj,image,K,D)
    assert ok
    rb=cv2.Rodrigues(rv)[0];tv=tv.flatten()
    errors=np.linalg.norm(cv2.projectPoints(obj,rv,tv,K,D)[0].reshape(-1,2)-image,axis=1)
    return dict(rvec=rv.flatten().tolist(),tvec=tv.tolist(),normal=rb[:,2].tolist(),
        holes_camera=(HOLES@rb.T+tv).tolist(),marker_rms_px=float(np.sqrt(np.mean(errors**2))),
        corners_px=image.tolist(),corners_board=obj.tolist())

def planes(xyz,number=7):
    p=xyz[(xyz[:,0]>.8)&(xyz[:,0]<7)&(abs(xyz[:,1])<5)&(xyz[:,2]>-.8)&(xyz[:,2]<2)]
    rng=np.random.default_rng(42)
    result=[]
    for _ in range(number):
        if len(p)<100:break
        sample=p[rng.choice(len(p),min(7000,len(p)),replace=False)]
        best=None;score=0
        for _ in range(650):
            a,b,c=sample[rng.choice(len(sample),3,False)]
            n=np.cross(b-a,c-a);s=np.linalg.norm(n)
            if s<1e-8:continue
            n/=s
            if abs(n[2])>.65:continue
            d=-n@a;count=np.count_nonzero(abs(sample@n+d)<.018)
            if count>score:best=(n,d);score=count
        if best is None:break
        n,d=best
        if n[0]>0:n=-n;d=-d
        mask=abs(p@n+d)<.035;q=p[mask];p=p[~mask]
        u=np.cross([0,0,1],n);u/=np.linalg.norm(u);v=np.cross(n,u)
        result.append(dict(n=n,d=d,u=u,v=v,xyz=q))
    return result

def audit():
    # Image geometry and independent dominant plane candidates, no prior extrinsic.
    cameras=[]
    rows=math.ceil(len(SCENES)/5)
    fig,axes=plt.subplots(rows,5,figsize=(20,4.5*rows),squeeze=False)
    for idx,(scene,ax) in enumerate(zip(SCENES,axes.flat)):
        dest=OUT/f'{idx+1:02d}';dest.mkdir(exist_ok=True)
        cam=camera(scene);cameras.append({'scene':scene.name,**cam})
        ax.imshow(cv2.cvtColor(cv2.imread(str(scene/'image.png')),cv2.COLOR_BGR2RGB));ax.axis('off')
        ax.set_title(f'{idx+1}: z={cam["tvec"][2]:.2f}m, marker RMS={cam["marker_rms_px"]:.2f}px')
        cloud,rings,meta=read_frame(scene,45)
        np.savez_compressed(dest/'frame.npz',xyz=cloud,ring=rings)
        dump(dest/'timestamps.json',meta)
        found=planes(cloud)
        pf,pax=plt.subplots(2,4,figsize=(16,8))
        for j,(plane,pa) in enumerate(zip(found,pax.flat)):
            np.savez_compressed(dest/f'plane{j}.npz',**plane)
            xy=np.column_stack([plane['xyz']@plane['u'],plane['xyz']@plane['v']])
            pa.scatter(xy[:,0],xy[:,1],s=.7);pa.axis('equal');pa.grid()
            pa.set_title(f'{j} points={len(xy)} d={plane["d"]:.2f}')
        pf.suptitle(scene.name);pf.tight_layout();pf.savefig(dest/'planes.png',dpi=110);plt.close(pf)
        print(idx+1,cam['tvec'],cam['marker_rms_px'],flush=True)
    for ax in axes.flat[len(SCENES):]:ax.axis('off')
    fig.tight_layout();fig.savefig(OUT/'camera_scenes.png',dpi=130);plt.close(fig)
    dump(OUT/'camera_poses.json',cameras)

def extract():
    reports=[]
    for idx,scene in enumerate(SCENES):
        dest=OUT/f'{idx+1:02d}'
        plane=np.load(dest/'plane1.npz');n=plane['n'];d=float(plane['d']);u=plane['u'];v=plane['v']
        # Identify dense board rectangle from the visually checked plane candidate.
        uv=np.column_stack((plane['xyz']@u,plane['xyz']@v))
        bins=np.arange(uv[:,0].min()-.05,uv[:,0].max()+.06,.01)
        hist,_=np.histogram(uv[:,0],bins=bins)
        counts=np.convolve(hist,np.ones(135),mode='same')
        center_u=bins[np.argmax(counts)]+.005
        near=uv[abs(uv[:,0]-center_u)<.72]
        top=np.percentile(near[:,1],98)
        coarse_center=np.array([center_u,top-.5])
        # Broad ROI, then fit the physical board plane and keep near-plane returns.
        indices=list(range(5,96,10))
        chunks=[];metas=[]
        for i in indices:
            points,rings,meta=read_frame(scene,i);metas.append(meta)
            uvp=np.column_stack((points@u,points@v))
            m=(abs(points@n+d)<.08)&(abs(uvp[:,0]-center_u)<.79)&(uvp[:,1]>top-1.05)&(uvp[:,1]<top+.08)
            chunks.append(points[m])
        cloud=np.concatenate(chunks);q=cloud
        for _ in range(4):
            mean=q.mean(0);_,_,vt=np.linalg.svd(q-mean,full_matrices=False)
            normal=vt[-1]
            if normal@n<0:normal=-normal
            q=cloud[abs((cloud-mean)@normal)<.025]
        n=normal;d=-float(n@mean)
        u=np.cross([0,0,1],n);u/=np.linalg.norm(u);v=np.cross(n,u)
        xy=np.column_stack((q@u,q@v))
        _,unique=np.unique(np.round(xy/.003).astype(int),axis=0,return_index=True)
        xy=xy[unique]
        # Bbox estimates only seed holes; no center-spacing constraint in fits.
        lo,hi=np.percentile(xy,[1,99],axis=0);bc=(lo+hi)/2
        seeds=bc+np.array([[-.25,.2],[.25,.2],[-.25,-.2],[.25,-.2]])
        tree=cKDTree(xy)
        edge=[]
        radius=.08
        for i,neighbors in enumerate(tree.query_ball_point(xy,radius)):
            delta=xy[neighbors]-xy[i];delta=delta[np.linalg.norm(delta,axis=1)>.001]
            if len(delta)<6:continue
            a=np.sort(np.arctan2(delta[:,1],delta[:,0]))
            if np.max(np.diff(np.r_[a,a[0]+2*np.pi]))>1.8:edge.append(i)
        boundary=xy[edge]
        circles=[]
        fig,ax=plt.subplots(figsize=(9,7));ax.scatter(xy[:,0],xy[:,1],s=.4,color='silver')
        ax.scatter(boundary[:,0],boundary[:,1],s=1,color='steelblue')
        for j,seed in enumerate(seeds):
            # Snap seed to nearby void center on a grid, independent of image geometry.
            gx,gy=np.meshgrid(np.arange(seed[0]-.09,seed[0]+.091,.006),np.arange(seed[1]-.09,seed[1]+.091,.006))
            grid=np.c_[gx.ravel(),gy.ravel()];dist=tree.query(grid)[0]
            seed=grid[np.argmax(dist)]
            radial=np.linalg.norm(boundary-seed,axis=1)
            candidates=boundary[(radial>.055)&(radial<.18)]
            def residual(x,p):return np.linalg.norm(p-x[:2],axis=1)-x[2]
            fit=least_squares(residual,[*seed,.12],args=(candidates,),loss='soft_l1',f_scale=.004,
                bounds=([seed[0]-.06,seed[1]-.06,.085],[seed[0]+.06,seed[1]+.06,.16]))
            keep=abs(residual(fit.x,candidates))<.012
            fit=least_squares(residual,fit.x,args=(candidates[keep],),loss='soft_l1',f_scale=.003,
                bounds=([seed[0]-.06,seed[1]-.06,.085],[seed[0]+.06,seed[1]+.06,.16]))
            c=fit.x[:2];rad=fit.x[2];c3=c[0]*u+c[1]*v-d*n
            rms=np.sqrt(np.mean(residual(fit.x,candidates[keep])**2))
            angles=np.arctan2((candidates[keep]-c)[:,1],(candidates[keep]-c)[:,0])
            coverage=len(np.unique(np.floor((angles+np.pi)/(2*np.pi)*12).astype(int)))
            circles.append({'center':c3.tolist(),'uv':c.tolist(),'radius':float(rad),'rms':float(rms),'points':int(keep.sum()),'bins_of_12':coverage})
            ax.add_patch(plt.Circle(c,rad,fill=False,color='red'));ax.plot(*c,'r+')
            ax.text(c[0],c[1],f'H{j+1} {rad*1000:.0f}mm');ax.scatter(candidates[keep,0],candidates[keep,1],s=3,c='orange')
        centers=np.array([c['center'] for c in circles])
        distances=[float(np.linalg.norm(centers[i]-centers[j])) for i,j in [(0,1),(2,3),(0,2),(1,3)]]
        # Per-frame plane drift is a partial static-scene diagnostic, not a motion guarantee.
        medians=[float(np.median(chunk@n+d)) for chunk in chunks]
        report={'scene':scene.name,'index':idx+1,'circles':circles,'distances_m':distances,
            'plane_n':n.tolist(),'plane_d':d,'plane_rms_m':float(np.sqrt(np.mean((q@n+d)**2))),
            'frame_plane_median_range_m':float(np.ptp(medians)),'frame_plane_medians_m':medians,
            'frames':indices,'timestamps':metas}
        reports.append(report);dump(dest/'holes.json',report)
        np.savez_compressed(dest/'board.npz',xyz=q,uv=xy,centers=centers,boundary=boundary,n=n,d=d,u=u,v=v)
        ax.axis('equal');ax.grid();ax.set_title(f'Scene {idx+1}, measured board and independent circle fits')
        fig.tight_layout();fig.savefig(dest/'holes.png',dpi=130);plt.close(fig)
        print(idx+1,'radii',np.round([c['radius'] for c in circles],3),'distances',np.round(distances,3),'plane drift',round(np.ptp(medians),4),flush=True)
    dump(OUT/'lidar_holes.json',reports)

def rigid(a,b):
    U,_,Vt=np.linalg.svd((a-a.mean(0)).T@(b-b.mean(0)))
    R=Vt.T@np.diag([1,1,np.linalg.det(Vt.T@U.T)])@U.T
    t=b.mean(0)-R@a.mean(0)
    return R,t

def solve():
    cams=json.loads((OUT/'camera_poses.json').read_text());lid=json.loads((OUT/'lidar_holes.json').read_text())
    # Split fixed before evaluating the extrinsic: 9/10 are held out.
    # Scene 6 fails independent hole-spacing QA (up to 90 mm deviation).
    train=[0,1,2,3,4,6,7];test=[8,9]
    L=np.array([[h['center'] for h in s['circles']] for s in lid]);C=np.array([s['holes_camera'] for s in cams])
    R,t=rigid(L[train].reshape(-1,3),C[train].reshape(-1,3))
    def fun(x):return ((L[train]@cv2.Rodrigues(x[:3])[0].T+x[3:])-C[train]).ravel()
    fit=least_squares(fun,np.r_[cv2.Rodrigues(R)[0].ravel(),t],loss='soft_l1',f_scale=.01)
    R=cv2.Rodrigues(fit.x[:3])[0];t=fit.x[3:]
    T=np.eye(4);T[:3,:3]=R;T[:3,3]=t
    metrics=[]
    for idx,(scene,cam,lp) in enumerate(zip(SCENES,cams,lid)):
        pred=L[idx]@R.T+t
        err=np.linalg.norm(pred-C[idx],axis=1)
        pixels=cv2.projectPoints(pred,np.zeros(3),np.zeros(3),K,D)[0].reshape(-1,2)
        target=cv2.projectPoints(C[idx],np.zeros(3),np.zeros(3),K,D)[0].reshape(-1,2)
        pe=np.linalg.norm(pixels-target,axis=1)
        r,t1=rigid(L[idx],C[idx])
        row={'scene':idx+1,'role':'train' if idx in train else 'validation' if idx in test else 'excluded_bad_hole_extraction',
           'rms_3d_m':float(np.sqrt(np.mean(err**2))),'rms_pixels':float(np.sqrt(np.mean(pe**2))),
           'max_pixels':float(pe.max()),'hole_errors_m':err.tolist(),'hole_errors_px':pe.tolist(),
           'single_scene_translation_m':t1.tolist(),'single_scene_rotation_delta_deg':float(np.rad2deg(np.linalg.norm(cv2.Rodrigues(r@R.T)[0])))}
        metrics.append(row)
        im=cv2.imread(str(scene/'image.png'))
        xyz=np.load(OUT/f'{idx+1:02d}'/'board.npz')['xyz'][::5]
        cp=xyz@R.T+t;px=cv2.projectPoints(cp,np.zeros(3),np.zeros(3),K,D)[0].reshape(-1,2)
        for p,z in zip(px,cp[:,2]):
            if z>0 and 0<=p[0]<1920 and 0<=p[1]<1200:cv2.circle(im,tuple(np.rint(p).astype(int)),1,(0,180,255),-1)
        for j,(a,b) in enumerate(zip(pixels,target)):
            cv2.drawMarker(im,tuple(np.rint(b).astype(int)),(0,255,0),cv2.MARKER_CROSS,18,2)
            cv2.circle(im,tuple(np.rint(a).astype(int)),7,(255,0,255),2)
            cv2.putText(im,f'H{j+1}',tuple(np.rint(b+[10,-10]).astype(int)),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,255,0),2)
        cv2.putText(im,f'Scene {idx+1} {row["role"]} RMS={row["rms_pixels"]:.2f}px',(25,35),cv2.FONT_HERSHEY_SIMPLEX,.8,(0,0,255),2)
        cv2.imwrite(str(OUT/f'{idx+1:02d}'/'projection.png'),im)
        print(row,flush=True)
    # Scene-level leave-one-out variation is a sensitivity check, not confidence interval.
    loo=[]
    for leave in train:
        sel=[s for s in train if s!=leave]
        r,tt=rigid(L[sel].reshape(-1,3),C[sel].reshape(-1,3))
        ee=np.linalg.norm(L[leave]@r.T+tt-C[leave],axis=1)
        loo.append({'left_out':leave+1,'held_out_rms_m':float(np.sqrt(np.mean(ee**2))),
          'translation_delta_m':float(np.linalg.norm(tt-t)),
          'rotation_delta_deg':float(np.rad2deg(np.linalg.norm(cv2.Rodrigues(r@R.T)[0])))})
    result={'status':'multi_scene_estimate_with_held_out_validation','method':'local ArUco PnP + independent LiDAR circle fits + robust 3D rigid alignment, not official FAST-Calib executable',
      'source_frame':'at128p_lidar',**IDENTITY,
      'equation':'p_camera = R @ p_lidar + t','translation_unit':'m',
      'T_camera_from_lidar':T.tolist(),'T_lidar_from_camera':np.linalg.inv(T).tolist(),
      'train_scenes':[i+1 for i in train],'validation_scenes':[i+1 for i in test],'excluded_scenes':[6],
      'metrics':metrics,'leave_one_scene_out':loo,'intrinsics_path':str(INTR),'K':K.tolist(),'D':D.tolist(),
      'limits':['Static-only calibration; timestamps not hardware synchronized','PnP-derived camera hole centers are model inferred, not independent observed circle centers','No final TF automatically published','Lidar hole radius and plane selection have systematic errors','Validation uses scenes 9/10, not optimized on these scenes']}
    basename=('extrinsic_cam1_at128p' if IDENTITY['camera_serial']=='DB2189859'
              else f"extrinsic_{IDENTITY['camera_serial']}_at128p")
    dump(OUT/f'{basename}.json',result)
    import yaml
    (OUT/f'{basename}.yaml').write_text(yaml.safe_dump(result,sort_keys=False,allow_unicode=True))
    print('T_camera_from_lidar',T,flush=True)

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage',choices=['audit','extract','all'],default='audit',nargs='?')
    parser.add_argument('--session',type=Path,required=True)
    parser.add_argument('--intrinsics',type=Path,required=True)
    parser.add_argument('--output',type=Path)
    parser.add_argument('--serial',help='预期相机序列号；必须匹配会话和内参元数据')
    parser.add_argument('--allow-legacy-identity',action='store_true',
                        help='仅配合显式 --serial 人工确认缺少身份的历史数据，不覆盖身份冲突')
    args=parser.parse_args()
    configure(args.session,args.intrinsics,args.output,args.serial,args.allow_legacy_identity)
    if args.stage=='all':
        audit();extract()
    else:
        {'audit':audit,'extract':extract}[args.stage]()
