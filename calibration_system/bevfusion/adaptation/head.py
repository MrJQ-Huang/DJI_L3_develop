"""Frozen-model query features and an explicit pedestrian classifier-row update.

No original source/model files are modified. Default runtime never imports this.
Only the final decoder classifier row is adapted, not the proposal initializer,
regression, image branch, other classes, confidence threshold or point input.
"""
import hashlib
import json
from pathlib import Path

import numpy as np

PEDESTRIAN = 8


def array_sha(value):
    a=np.ascontiguousarray(value)
    digest=hashlib.sha256(json.dumps([a.dtype.str,list(a.shape)]).encode())
    digest.update(a.tobytes())
    return digest.hexdigest()


def model_hashes(model):
    return {name:array_sha(value.detach().cpu().numpy())for name,value in model.state_dict().items()}


def classifier(backend):
    torch=backend.torch;head=backend.model.bbox_head
    if backend.mode!='L' or head.num_classes!=10 or head.num_decoder_layers!=1 or head.test_cfg['nms_type']is not None:
        raise ValueError('adapter requires the pinned L ten-class single-decoder/no-NMS model')
    layer=list(head.prediction_heads[-1].heatmap.children())[-1]
    if not isinstance(layer,torch.nn.Conv1d)or layer.kernel_size!=(1,)or layer.bias is None or layer.out_channels!=10:
        raise ValueError('unsupported final classifier layout')
    path=next(name for name,module in backend.model.named_modules()if module is layer)
    return head,layer,path


class QueryTap:
    """Capture pre-score features and cloned native encodings before in-place decode."""
    def __init__(self,backend):
        self.backend=backend;self.head,self.layer,self.path=classifier(backend)
        self.values={};self.handles=[self.layer.register_forward_pre_hook(self._features),
                                    self.head.register_forward_hook(self._predictions)]

    def _features(self,module,args):
        if 'features'in self.values:raise ValueError('classifier executed more than once')
        self.values['features']=args[0].detach().float().cpu().numpy().copy()

    def _predictions(self,module,args,value):
        if len(value)!=1 or len(value[0])!=1:raise ValueError('unexpected native head return structure')
        encoded=value[0][0];n=self.head.num_proposals
        self.values['encoded']={k:v[...,-n:].detach().float().cpu().clone()for k,v in encoded.items()
                               if k in ('center','height','dim','rot','vel','heatmap','query_heatmap_score')}
        self.values['query_labels']=self.head.query_labels.detach().cpu().clone()

    def reset(self):self.values={}

    def finish(self,prediction):
        torch=self.backend.torch;v=self.values;encoded=v['encoded'];features=v['features']
        if features.ndim!=3 or features.shape[0]!=1 or features.shape[2]!=self.head.num_proposals:
            raise ValueError('invalid cached query features')
        one_hot=torch.nn.functional.one_hot(v['query_labels'],num_classes=10).permute(0,2,1)
        score=encoded['heatmap'].sigmoid()*encoded['query_heatmap_score']*one_hot
        decoded=self.head.bbox_coder.decode(score,encoded['rot'].clone(),encoded['dim'].clone(),
            encoded['center'].clone(),encoded['height'].clone(),encoded.get('vel'),filter=False)[0]
        boxes=decoded['bboxes'].numpy();scores=decoded['scores'].numpy();labels=decoded['labels'].numpy()
        # Native outputs may be range-filtered. Match actual box/class/score rather than assuming an index order.
        native=prediction['native_prediction'];native_to_query=[];used=set()
        for box,s,l in zip(native['boxes'],native['scores'],native['labels']):
            error=np.max(abs(boxes-np.asarray(box)),axis=1)
            matches=[int(i)for i in np.where((error<.002)&(labels==l)&(abs(scores-s)<.002))[0]if int(i)not in used]
            if not matches:raise ValueError('cached decode does not reproduce a native prediction')
            i=min(matches,key=lambda i:error[i]);used.add(i);native_to_query.append(i)
        X=features[0].T.copy();W=self.layer.weight.detach().cpu().numpy()[:,:,0].copy();b=self.layer.bias.detach().cpu().numpy().copy()
        logits=encoded['heatmap'][0].T.numpy().copy()
        if not np.allclose(X@W.T+b,logits,atol=2e-4,rtol=2e-4):
            raise ValueError('cached features do not reconstruct native classifier logits')
        return dict(features=X,boxes=boxes[:,:7],full_boxes=boxes,query_labels=v['query_labels'][0].numpy(),
            base_logits=logits[:,PEDESTRIAN],query_heatmap=encoded['query_heatmap_score'][0,PEDESTRIAN].numpy(),
            base_scores=scores,native_to_query=np.array(native_to_query,dtype=np.int64),
            weight=W[PEDESTRIAN],bias=np.array([b[PEDESTRIAN]],np.float32))

    def close(self):
        for h in self.handles:h.remove()
        self.handles=[]


def train_row(caches,*,steps=40,learning_rate=.001,distillation_weight=1.,l2_weight=.1,
              supervision='hard-negative'):
    """Fit native logits only on explicit 3D supervision; unknown queries stay ignored."""
    import torch
    if (not caches or not 1<=steps<=1000 or not 0<learning_rate<=.01
        or supervision not in ('hard-negative','person-positive')):
        raise ValueError('invalid bounded training request')
    original=np.asarray(caches[0]['weight'],np.float32);original_b=float(caches[0]['bias'][0])
    if any(not np.array_equal(c['weight'],original)or float(c['bias'][0])!=original_b for c in caches):
        raise ValueError('mixed source classifier parameters')
    X=torch.from_numpy(np.concatenate([c['features']for c in caches])).float()
    target=torch.from_numpy(np.concatenate([c['targets']for c in caches])).float()
    query_labels=torch.from_numpy(np.concatenate([c['query_labels']for c in caches]))
    base=torch.from_numpy(np.concatenate([c['base_logits']for c in caches])).float()
    selected=(target>=0)&(query_labels==PEDESTRIAN)
    positive=selected&(target==1);negative=selected&(target==0)
    if not positive.any():raise ValueError('reviewed positive native queries required')
    if supervision=='hard-negative' and not negative.any():
        raise ValueError('both reviewed positive and explicit hard-negative native queries required')
    if supervision=='person-positive' and negative.any():
        raise ValueError('person-positive supervision forbids negative targets')
    ignore=(target<0)&(query_labels==PEDESTRIAN)
    w=torch.nn.Parameter(torch.from_numpy(original.copy()));b=torch.nn.Parameter(torch.tensor(original_b))
    opt=torch.optim.Adam([w,b],lr=learning_rate)
    initial=w.detach().clone();trace=[]
    for step in range(steps):
        opt.zero_grad(set_to_none=True);z=X@w+b
        pos=torch.nn.functional.binary_cross_entropy_with_logits(z[positive],target[positive])
        neg=(torch.nn.functional.binary_cross_entropy_with_logits(z[negative],target[negative])
             if negative.any() else z.sum()*0)
        distill=(z[ignore]-base[ignore]).square().mean()if ignore.any()else z.sum()*0
        regularizer=(w-initial).square().mean()+(b-original_b).square()
        loss=pos+neg+distillation_weight*distill+l2_weight*regularizer
        if not torch.isfinite(loss):raise ValueError('nonfinite classifier loss')
        loss.backward();grad=torch.linalg.vector_norm(w.grad).item()
        if not np.isfinite(grad):raise ValueError('nonfinite gradient')
        torch.nn.utils.clip_grad_norm_([w,b],1.);opt.step()
        trace.append(dict(step=step,loss=float(loss.detach()),positive_loss=float(pos.detach()),
                          negative_loss=float(neg.detach()),distillation_loss=float(distill.detach()),gradient_norm=grad))
    return dict(weight=w.detach().numpy().copy(),bias=np.array([b.item()],np.float32),
                trace=trace,positive_queries=int(positive.sum()),negative_queries=int(negative.sum()),
                ignored_queries=int((target<0).sum()),supervised_other_class_queries=0,
                supervision=supervision,negative_supervision_used=bool(negative.any()))


def apply_row(backend,weight,bias):
    """Explicit offline candidate only. Never writes a weight or config file."""
    head,layer,path=classifier(backend);torch=backend.torch
    weight=np.asarray(weight,np.float32);bias=np.asarray(bias,np.float32)
    if weight.shape!=(layer.in_channels,)or bias.shape!=(1,)or not np.isfinite(weight).all()or not np.isfinite(bias).all():
        raise ValueError('invalid candidate classifier row')
    with torch.no_grad():
        layer.weight[PEDESTRIAN,:,0].copy_(torch.from_numpy(weight.copy()).to(layer.weight.device))
        layer.bias[PEDESTRIAN].copy_(torch.from_numpy(bias.copy()).to(layer.bias.device)[0])
    return path
