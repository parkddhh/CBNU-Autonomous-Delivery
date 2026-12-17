"""HDL32 cluster classification for visualization only."""
from pathlib import Path
import sys, math
import numpy as np
import cv2
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools/lidar_train'))
from train import detect, FEATURES, interpolate, VALID

CLASSES=['Cone','Pedestrian','Vehicle','Other']
COLORS=[(1.,.42,.0),(1.,.04,.04),(.06,.33,1.),(.64,.64,.64)]
FIELDS=FEATURES+['low_width','high_width','vertical_levels','median_intensity','max_intensity',
                 'top_fraction','vertical_span_above_floor','xy_span','upper_lower_ratio']

def descriptor(box,cloud):
    x,y,z=box['xyz']
    l,w,h=box['size']
    c,s=math.cos(box['yaw']),math.sin(box['yaw'])
    p=cloud[(abs(cloud[:,0]-x)<l+w+.18)&(abs(cloud[:,1]-y)<l+w+.18)&
            (abs(cloud[:,2]-z)<h*.5+.12)]
    dx,dy=p[:,0]-x,p[:,1]-y
    u,v=c*dx+s*dy,c*dy-s*dx
    take=(abs(u)<=l/2+.09)&(abs(v)<=w/2+.09)
    a,b=u[take],v[take]
    t=p[take,2]-z+h/2
    intensity=p[take,3]
    above=t>.11
    def width(mask):
        return math.hypot(np.ptp(a[mask]),np.ptp(b[mask])) if mask.sum()>1 else 0.
    lo=width(above&(t<h*.55))
    hi=width(t>=h*.55)
    return [max(l,w),min(l,w),h,math.log1p(box['points']),max(l,w)/max(.04,min(l,w)),
            l*w,np.ptp(t) if len(t) else 0,np.std(t) if len(t) else 0,np.std(b) if len(t) else 0,
            lo,hi,len(np.unique(np.floor(t[above]*12))),
            np.median(intensity[above]) if above.any() else 0,
            np.max(intensity[above]) if above.any() else 0,
            np.mean(t>h*.65) if len(t) else 0,np.ptp(t[above]) if above.any() else 0,
            width(above),hi/(lo+.05)]

def extract(cloud):
    boxes=detect(cloud[:,:3],extended=True)
    x=np.asarray([descriptor(b,cloud) for b in boxes],np.float32).reshape(-1,len(FIELDS))
    return boxes,np.nan_to_num(x)

def classify(model,x):
    if not len(x):return np.empty(0,int),np.empty(0)
    votes=model.getVotes(x,0)
    counts=votes[1:]
    return votes[0,counts.argmax(1)],counts.max(1)/counts.sum(1)
