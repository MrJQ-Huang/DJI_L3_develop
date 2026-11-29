"""Official BEVFusion weights in the independently managed Thor environment."""
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

from calibration_system.bev.protocol import BOX_FORMAT, CLASSES, Unavailable, validate_prediction

ROOT = Path(__file__).resolve().parents[2]
NATIVE_CLASSES = ['car','truck','construction_vehicle','bus','trailer','barrier',
                  'motorcycle','bicycle','pedestrian','traffic_cone']
LIDAR_SHA = '2628f933277774e194932815ea1a5d66a0bd9f69ebc8d9040e8c92760bb6652e'
FUSION_SHA = 'e68c6c084d8971f4f879751b0ed3981f575c24ee3cf385a1e39197c26a9bb3ab'


def sha(path):
    digest=hashlib.sha256()
    with Path(path).open('rb') as stream:
        for chunk in iter(lambda:stream.read(8*1024*1024),b''):digest.update(chunk)
    return digest.hexdigest()


def bridge_prediction(boxes, scores, labels):
    """Retain native 10-class outputs; bridge only honest person/car mappings."""
    boxes=np.asarray(boxes);scores=np.asarray(scores);labels=np.asarray(labels)
    if (boxes.ndim!=2 or boxes.shape[1] not in (7,9) or len(boxes)>1000
            or scores.shape!=(len(boxes),) or labels.shape!=(len(boxes),)
            or not np.isfinite(boxes).all() or not np.isfinite(scores).all()
            or np.any(boxes[:,3:6]<=0) or np.any((scores<0)|(scores>1))
            or not np.issubdtype(labels.dtype,np.integer) or np.any((labels<0)|(labels>=10))):
        raise ValueError('invalid_official_bevfusion_output')
    indices=[i for i in np.argsort(-scores,kind='stable') if labels[i] in (0,8)][:50]
    return validate_prediction(dict(classes=list(CLASSES),box_format=BOX_FORMAT,
        coordinate_frame='model_reference',boxes=boxes[indices,:7].tolist(),
        scores=scores[indices].tolist(),labels=[0 if labels[i]==8 else 2 for i in indices],
        native_prediction=dict(classes=NATIVE_CLASSES,box_format='x,y,z_bottom,dx,dy,dz,yaw[,vx,vy]',
            boxes=boxes.tolist(),scores=scores.tolist(),labels=labels.tolist()),
        class_mapping={'pedestrian':'Pedestrian','car':'Car'},
        unsupported_display_classes=NATIVE_CLASSES[1:8]+['traffic_cone']))


def convert_sparse_layout(model,state):
    """KRSC SpConv2 checkpoint -> MMCV RSCK storage; no kernel axis reversal."""
    from mmcv.ops.sparse_conv import SparseConvolution
    state=state.copy();converted=[]
    for name,module in model.named_modules():
        if not isinstance(module,SparseConvolution):continue
        key=name+'.weight';target=module.weight;value=state.get(key)
        if value is None:continue  # Strict load below reports the missing key.
        if value.shape==target.shape:continue
        if value.ndim!=5 or tuple(value.permute(1,2,3,4,0).shape)!=tuple(target.shape):
            raise ValueError('unsupported_sparse_weight_layout:'+key)
        state[key]=value.permute(1,2,3,4,0).contiguous()
        converted.append(dict(parameter=key,source_shape=list(value.shape),target_shape=list(target.shape),
            operation='permute(1,2,3,4,0)',value_count=value.numel()))
    return state,converted


class OfficialBackend:
    def __init__(self,config,mode='L',*,qualification_only=False):
        if mode not in ('L','CL'):
            raise Unavailable('unsupported_mode','bevfusion_mode_requires_L_or_CL')
        if mode=='CL' and not qualification_only:
            from .cl_validation import validate_cl_qualification
            validate_cl_qualification(config)
        self.model=None
        self._static_geometry=None
        self.source=Path(config.source_dir).resolve()
        if not self.source.is_relative_to(ROOT/'data/bevfusion'):
            raise ValueError('bevfusion_source_must_be_isolated')
        manifest_path=Path(config.model_manifest)
        manifest=json.loads(manifest_path.read_text())
        if manifest.get('schema')!='agps-official-bevfusion-model-v1':raise ValueError('invalid_model_manifest')
        artifact=manifest['models'][mode]
        expected_sha=LIDAR_SHA if mode=='L' else FUSION_SHA
        self.config_path=self.source/artifact['config']
        self.checkpoint=ROOT/artifact['checkpoint']['path']
        if (artifact['checkpoint']['sha256']!=expected_sha or sha(self.checkpoint)!=expected_sha
                or sha(self.config_path)!=artifact['config_sha256']):
            raise ValueError('official_bevfusion_model_identity_mismatch')
        for relative,digest in manifest['runtime_files'].items():
            if sha(self.source/relative)!=digest:raise ValueError('bevfusion_runtime_file_changed:'+relative)
        if str(self.source) not in sys.path:sys.path.insert(0,str(self.source))
        import torch
        from mmengine.config import Config
        from mmengine.registry import init_default_scope
        from mmengine.runner.checkpoint import load_state_dict
        import mmdet.models
        import mmdet3d.models
        import projects.BEVFusion.bevfusion
        from mmdet3d.registry import MODELS
        from mmdet3d.structures import LiDARInstance3DBoxes,Det3DDataSample
        self.torch=torch;self.sample_type=Det3DDataSample;self.box_type=LiDARInstance3DBoxes
        torch.backends.cuda.matmul.allow_tf32=False;torch.backends.cudnn.allow_tf32=False
        torch.backends.cudnn.benchmark=False
        init_default_scope('mmdet3d')
        definition=Config.fromfile(str(self.config_path))
        if definition.class_names!=NATIVE_CLASSES or definition.model.pts_voxel_encoder.num_features!=5:
            raise ValueError('official_class_or_point_feature_layout_changed')
        if mode=='CL':
            # The full official checkpoint includes every Swin parameter. Avoid
            # a second, unrelated pretrained download in the isolated runtime.
            definition.model.img_backbone.init_cfg=None
        self.model=MODELS.build(definition.model)
        checkpoint=torch.load(self.checkpoint,map_location='cpu',weights_only=False)
        state,conversion=convert_sparse_layout(self.model,checkpoint['state_dict'])
        load_state_dict(self.model,state,strict=True)
        self.model.to(config.device).eval().requires_grad_(False)
        self.mode=mode;self.device=config.device
        self.camera_policy=getattr(config,'cl_image_policy','width_bottom')
        self.coverage=dict(model='MMDetection3D BEVFusion v1.4.0',mode=mode,strict=True,
            checkpoint_sha256=expected_sha,manifest_sha256=sha(manifest_path),
            loaded_tensors=len(state),required_tensors=len(self.model.state_dict()),
            native_classes=NATIVE_CLASSES,sparse_backend='mmcv_sparse',sparse_layout_conversion=conversion,
            precision='fp32',tf32=False,point_features=['x','y','z','measured_intensity','time_lag_s'],
            live_temporal_scope='single_complete_scan_time_lag_zero_trial',
            source_training_temporal_scope='key_scan_plus_9_sweeps',qa_status='trial',
            camera_scope='real_cam1_single_view_transfer_trial' if mode=='CL' else 'not_used',
            training_camera_views=6 if mode=='CL' else 0,
            active_camera_views=1 if mode=='CL' else 0,
            camera_policy=self.camera_policy if mode=='CL' else None,
            qualification_only=qualification_only,
            static_geometry_cache=bool(self._static_geometry))

    def predict(self,points5,metadata=None,image=None,geometry=None):
        if self.model is None:raise RuntimeError('bevfusion_backend_closed')
        points=np.asarray(points5,dtype=np.float32)
        if points.ndim!=2 or points.shape[1]!=5 or not len(points) or not np.isfinite(points).all():
            raise ValueError('finite_nonempty_Nx5_points_required')
        if len(points)>2_000_000:raise ValueError('point_budget_exceeded')
        info=dict(metadata or {})
        inputs=dict(points=[self.torch.from_numpy(np.ascontiguousarray(points)).to(self.device)])
        camera_provenance=None
        if self.mode=='CL':
            if image is None or geometry is None:
                raise Unavailable('needs_input','real_cam1_image_and_geometry_required_for_CL')
            from .image_input import prepare_camera
            camera=prepare_camera(image,geometry,policy=self.camera_policy)
            image_array=np.ascontiguousarray(camera['image'])
            if image_array.shape!=(3,256,704) or not np.isfinite(image_array).all():
                raise ValueError('invalid_CL_camera_tensor')
            inputs['imgs']=self.torch.from_numpy(image_array).to(self.device)[None,None]
            info.update(camera['metadata']);camera_provenance=camera['provenance']
        sample=self.sample_type(metainfo=dict(box_type_3d=self.box_type,**info))
        with self.torch.inference_mode():
            result=self.model.predict(inputs,[sample])[0].pred_instances_3d
        prediction=bridge_prediction(result.bboxes_3d.tensor.detach().cpu().numpy(),
            result.scores_3d.detach().cpu().numpy(),result.labels_3d.detach().cpu().numpy())
        if camera_provenance is not None:
            prediction['provenance']=dict(camera=camera_provenance,mode='CL',image_features_used=True,
                active_camera_views=1,training_camera_views=6,qa_status='trial')
        if self._static_geometry is not None:
            self.coverage['static_geometry_cache_stats']=dict(self._static_geometry.stats,
                cache_bytes=self._static_geometry.cache_bytes)
        return prediction

    def predict_fixture(self):
        if self.mode=='CL':
            return self._predict_multiview_fixture()
        path=next((self.source/'demo/data/nuscenes').glob('*.bin'))
        points=np.fromfile(path,np.float32).reshape(-1,5).copy()
        # Native bin column 5 is the ring id; official MultiSweeps overwrites it.
        points[:,4]=0
        mask=np.all((points[:,:3]>=(-54,-54,-5))&(points[:,:3]<(54,54,3)),axis=1)
        return self.predict(points[mask])

    def _predict_multiview_fixture(self):
        """Real six-view upstream demo, always replay; never duplicated CAM01."""
        import pickle
        import cv2
        from .image_input import prepare_camera
        from types import SimpleNamespace
        folder=self.source/'demo/data/nuscenes'
        record=pickle.loads(next(folder.glob('*.pkl')).read_bytes())['data_list'][0]
        names=['CAM_FRONT','CAM_FRONT_RIGHT','CAM_FRONT_LEFT','CAM_BACK','CAM_BACK_LEFT','CAM_BACK_RIGHT']
        cameras=[]
        for name in names:
            entry=record['images'][name];raw=cv2.imread(str(folder/Path(entry['img_path']).name))
            if raw is None:raise ValueError('official_demo_camera_missing:'+name)
            g=SimpleNamespace(camera=SimpleNamespace(K=np.asarray(entry['cam2img']),D=np.zeros(5),
                    width=raw.shape[1],height=raw.shape[0],serial=name),
                camera_from_model=np.asarray(entry['lidar2cam']),authorize=lambda:None,
                provenance=lambda:dict(kind='official_nuscenes_fixture'))
            cameras.append(prepare_camera(raw,g,policy='official_bottom'))
        images=np.stack([c['image']for c in cameras]);meta=dict(box_type_3d=self.box_type)
        for key in ('lidar2img','cam2img','cam2lidar','img_aug_matrix'):
            meta[key]=[c['metadata'][key][0]for c in cameras]
        meta['lidar_aug_matrix']=np.eye(4,dtype=np.float32)
        points=np.fromfile(next(folder.glob('*.bin')),np.float32).reshape(-1,5).copy();points[:,4]=0
        points=points[np.all((points[:,:3]>=(-54,-54,-5))&(points[:,:3]<(54,54,3)),axis=1)]
        with self.torch.inference_mode():
            result=self.model.predict(dict(points=[self.torch.from_numpy(points).to(self.device)],
                imgs=self.torch.from_numpy(images).to(self.device)[None]),[self.sample_type(metainfo=meta)])[0].pred_instances_3d
        return bridge_prediction(result.bboxes_3d.tensor.cpu().numpy(),result.scores_3d.cpu().numpy(),result.labels_3d.cpu().numpy())

    def close(self):
        if getattr(self,'_static_geometry',None) is not None:
            self._static_geometry.close();self._static_geometry=None
        self.model=None
        if hasattr(self,'torch') and self.torch.cuda.is_available():self.torch.cuda.empty_cache()
