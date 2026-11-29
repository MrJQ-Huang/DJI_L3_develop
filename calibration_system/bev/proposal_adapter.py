"""Apply a learned Pedestrian classifier to original, identity-bound proposals.

The source detector retains its native proposal pool, NMS, decoded boxes,
directions and class labels. Only existing Pedestrian scores are recomputed
from frozen BEV features and independently fitted classifier rows. This cannot
recover objects absent from the source proposals, and is not 3D GT supervision.
"""
import math
import threading

import numpy as np


class PedestrianProposalAdapter:
    def __init__(self, head, weights, torch):
        if (head.num_classes!=3 or not head.use_sigmoid_cls or head.box_code_size!=7
                or not head.use_direction_classifier or head.prior_generator.num_levels!=1
                or tuple(head.conv_cls.kernel_size)!=(1,1)or head.conv_cls.groups!=1):
            raise ValueError('proposal adapter requires the original one-level three-class head')
        if tuple(weights.shape)!=tuple(head.conv_cls.weight[0::3].shape):
            raise ValueError('proposal adapter classifier shape mismatch')
        self.head,self.torch=head,torch
        self.weights=torch.as_tensor(np.ascontiguousarray(weights),device=head.conv_cls.weight.device,dtype=torch.float32)
        self.lock=threading.RLock()
        self.last_associations=[]

    def run(self,predict):
        """Capture exactly one native forward, always removing temporary hooks."""
        with self.lock:
            if self.head is None:raise RuntimeError('proposal adapter is closed')
            cache={};calls=[]
            def before(_module,args):
                calls.append(True);cache['features']=args[0].detach()
            def after(_module,_args,outputs):
                if len(outputs)!=3 or any(len(group)!=1 for group in outputs):
                    raise ValueError('proposal adapter requires one feature level')
                for key,group in zip(('full_cls_scores','bbox_preds','dir_cls_preds'),outputs):
                    cache[key]=group[0].detach()
            hooks=[self.head.conv_cls.register_forward_pre_hook(before),self.head.register_forward_hook(after)]
            try:
                baseline=predict()
            finally:
                for hook in hooks:hook.remove()
            if len(calls)!=1 or len(cache)!=4:
                raise ValueError('proposal adapter did not observe one exact source forward')
            return self.rescore(cache,baseline)

    def rescore(self,cache,baseline):
        """Also used by offline validation on hash-bound source feature caches."""
        with self.lock,self.torch.inference_mode():
            if self.head is None:raise RuntimeError('proposal adapter is closed')
            head,torch=self.head,self.torch
            device=head.conv_cls.weight.device
            scores=cache['full_cls_scores'].to(device)
            features=cache['features'].to(device)
            if scores.ndim!=4 or scores.shape[0]!=1 or features.ndim!=4 or features.shape[0]!=1:
                raise ValueError('proposal adapter requires a single front-camera sample')
            height,width=scores.shape[-2:];anchors_per_cell=scores.shape[1]//3
            if scores.shape[1]%3 or anchors_per_cell!=len(self.weights)or tuple(features.shape[-2:])!=(height,width):
                raise ValueError('proposal adapter feature/class layout mismatch')
            original=scores[0].permute(1,2,0).reshape(-1,3).sigmoid()
            count=len(original);nms_pre=head.test_cfg.get('nms_pre',-1)
            if type(nms_pre)is not int or not 1<=nms_pre<=4096:
                raise ValueError('proposal adapter pre-NMS budget unsupported')
            ids=original.max(dim=1)[0].topk(nms_pre)[1]if count>nms_pre else torch.arange(count,device=device)
            priors=head.get_anchors([(height,width)],[{}],device=device)[0][0]
            if (priors.ndim!=6 or tuple(priors.shape[:3])!=(1,height,width)
                    or priors.shape[3]*priors.shape[4]!=anchors_per_cell or priors.shape[-1]!=7):
                raise ValueError('proposal adapter anchor layout unsupported')
            priors=priors.reshape(-1,7)
            bbox=cache['bbox_preds'].to(device)[0].permute(1,2,0).reshape(-1,7)
            direction=cache['dir_cls_preds'].to(device)[0].permute(1,2,0).reshape(-1,2).argmax(-1)
            if len(priors)!=count or len(bbox)!=count or len(direction)!=count:
                raise ValueError('proposal adapter source-anchor counts differ')
            boxes=head.bbox_coder.decode(priors[ids],bbox[ids])
            rot=boxes[:,6]-head.dir_offset
            boxes[:,6]=rot-torch.floor(rot/math.pi+head.dir_limit_offset)*math.pi+head.dir_offset+math.pi*direction[ids].to(rot.dtype)
            adapted=torch.nn.functional.conv2d(features,self.weights,head.conv_cls.bias[0::3]).sigmoid()
            adapted=adapted[0].permute(1,2,0).reshape(-1)[ids].cpu().numpy()
            decoded=boxes.cpu().numpy();source=original[ids,0].cpu().numpy();flat_ids=ids.cpu().tolist()
            if not np.isfinite(decoded).all()or not np.isfinite(adapted).all():
                raise ValueError('proposal adapter produced nonfinite values')
            result=dict(baseline,scores=list(baseline['scores']))
            associations=[]
            for index,(box,score,label)in enumerate(zip(baseline['boxes'],baseline['scores'],baseline['labels'])):
                if label!=0:continue
                box=np.asarray(box,dtype=float)
                close=np.all(np.isclose(decoded[:,:6],box[:6],atol=.0002,rtol=.00002),axis=1)
                yaw=np.arctan2(np.sin(decoded[:,6]-box[6]),np.cos(decoded[:,6]-box[6]))
                close&=(np.abs(yaw)<=.0002)&np.isclose(source,score,atol=.00002,rtol=.0001)
                matches=np.flatnonzero(close)
                if not len(matches):raise ValueError('source Pedestrian proposal identity missing')
                if float(np.ptp(adapted[matches]))>.00002:
                    raise ValueError('source Pedestrian proposal identity ambiguous')
                chosen=int(matches[0]);new_score=float(adapted[chosen])
                result['scores'][index]=new_score
                associations.append(dict(box_index=index,flat_anchor_index=flat_ids[chosen],source_score=float(score),
                                         adapted_score=new_score,geometry_and_heading_preserved=True))
            self.last_associations=associations
            return result

    def close(self):
        with self.lock:
            self.head=self.weights=None
            self.last_associations=[]
