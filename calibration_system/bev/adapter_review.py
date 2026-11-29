"""Object-level source consistency for a changed classifier and native NMS.

This compares predictions, not ground truth. NMS may select a nearby original
decoded anchor after a classifier update; millimetre-wise array equality is not
an object association. Fixed tight spatial and heading gates remain required.
"""
import math

import numpy as np

PROTOCOL = dict(score=.30, weak_source_score=.10, pedestrian_iou3d=.80,
                pedestrian_center_m=.10, pedestrian_heading_rad=.20,
                unchanged_atol=.002, unchanged_rtol=.0002)


def iou3d(a, b):
    import cv2
    a,b=np.asarray(a,dtype=float),np.asarray(b,dtype=float)
    if a.shape!=(7,)or b.shape!=(7,)or not np.isfinite(a).all()or not np.isfinite(b).all()or min(*a[3:6],*b[3:6])<=0:
        raise ValueError('finite positive-size bottom-z boxes required')
    def polygon(x):
        dx,dy=x[3]/2,x[4]/2
        corners=np.array([[-dx,-dy],[dx,-dy],[dx,dy],[-dx,dy]])
        c,s=np.cos(x[6]),np.sin(x[6])
        return np.asarray(corners@np.array([[c,s],[-s,c]])+x[:2],np.float32)
    area=max(0.,float(cv2.intersectConvexConvex(polygon(a),polygon(b))[0]))
    height=max(0.,min(a[2]+a[5],b[2]+b[5])-max(a[2],b[2]))
    intersection=min(area*height,float(np.prod(a[3:6])),float(np.prod(b[3:6])))
    union=float(np.prod(a[3:6])+np.prod(b[3:6])-intersection)
    return intersection/union if union>0 else 0.


def _assign(old, new, compatible):
    edges={i:[j for j in new if compatible(i,j)]for i in old}
    assigned={}
    def visit(i,seen):
        for j in edges[i]:
            if j in seen:continue
            seen.add(j)
            if j not in assigned or visit(assigned[j],seen):
                assigned[j]=i;return True
        return False
    for i in old:visit(i,set())
    return {i:j for j,i in assigned.items()}


def review_source_predictions(baseline, candidate):
    p=PROTOCOL
    def ids(value,label,low=p['score'],high=math.inf):
        return [i for i,(s,l)in enumerate(zip(value['scores'],value['labels']))if l==label and low<=s<high]
    nonped=[];passed=True
    for label in (1,2):
        old,new=ids(baseline,label),ids(candidate,label)
        def same(i,j):
            return (np.allclose(baseline['boxes'][i],candidate['boxes'][j],atol=p['unchanged_atol'],rtol=p['unchanged_rtol'])
                    and np.isclose(baseline['scores'][i],candidate['scores'][j],atol=p['unchanged_atol'],rtol=p['unchanged_rtol']))
        matches=_assign(old,new,same)
        ok=len(old)==len(new)==len(matches)
        nonped.append(dict(label=label,passed=ok,baseline_count=len(old),candidate_count=len(new),matches=matches))
        passed=passed and ok
    def compatible(i,j):
        a,b=np.asarray(baseline['boxes'][i]),np.asarray(candidate['boxes'][j])
        yaw=abs(math.atan2(math.sin(a[6]-b[6]),math.cos(a[6]-b[6])))
        return (np.linalg.norm(a[:3]-b[:3])<=p['pedestrian_center_m'] and yaw<=p['pedestrian_heading_rad']
                and iou3d(a,b)>=p['pedestrian_iou3d'])
    old,new=ids(baseline,0),ids(candidate,0)
    matches=_assign(old,new,compatible)
    extra=[j for j in new if j not in matches.values()]
    weak=ids(baseline,0,p['weak_source_score'],p['score'])
    promoted=_assign(weak,extra,compatible)
    matched_rows=[]
    for i,j in matches.items():
        matched_rows.append(dict(baseline_index=i,candidate_index=j,iou3d=iou3d(baseline['boxes'][i],candidate['boxes'][j]),
                                 center_delta_m=float(np.linalg.norm(np.asarray(baseline['boxes'][i][:3])-candidate['boxes'][j][:3]))))
    promoted_rows=[dict(baseline_index=i,candidate_index=j,baseline_score=baseline['scores'][i],
                        candidate_score=candidate['scores'][j],iou3d=iou3d(baseline['boxes'][i],candidate['boxes'][j]),
                        requires_visual_review=True)for i,j in promoted.items()]
    missing=[i for i in old if i not in matches]
    disjoint=[j for j in extra if j not in promoted.values()]
    return dict(protocol=p,scope='source prediction consistency, not true 3D accuracy',
                passed=bool(passed and not missing and not disjoint),
                nonpedestrian=nonped,retained_pedestrians=matched_rows,promoted_pedestrians=promoted_rows,
                lost_pedestrian_indices=missing,disjoint_new_pedestrian_indices=disjoint)
