"""Score independently tracked boxes against moving NPC truth after replay."""
import sys
import numpy as np
from tracking import Tracker,interpolate
from detect import detect
from collections import Counter
a=np.load(sys.argv[1])
truth=a['truth']
tf=list(zip(a['times'],a['base']))
mount=a['mount']
assert np.max(np.linalg.norm(mount[:,:3,3]-[2.389,.008,1.622],axis=1))<.02
tr=Tracker()
counts=Counter()
for t,p in zip(a['stamps'],a['points']):
    if not tf[0][0]<=t<=tf[-1][0]:continue
    pose=interpolate(tf,t)@mount[0]
    boxes=detect(p[:,:3],extended=True)
    tracks,stop=tr.update(t/1e9,pose,boxes)
    if not truth[0,0]<=t<=truth[-1,0]:continue
    xy=np.array([np.interp(t,truth[:,0],v) for v in truth[:,1:3].T])
    matches=[o for o in tr.items if np.linalg.norm(o.xyz[:2]-xy)<3 and abs(o.stamp-t/1e9)<.001]
    label=('moving' if any(o.moving for o in matches) else
           'vehicle' if any(o.kind=='vehicle?' for o in matches) else
           'uncertain' if any(o.uncertain for o in matches) else
           'other' if matches else 'missing')
    counts[label]+=1
    if stop:counts['stop']+=1
    print(round((t-truth[0,0])*1e-9,2),label,[(o.uid,o.kind,o.motion.label,round(o.motion.speed,2)) for o in matches],stop[:1])
print(counts, 'travel',np.linalg.norm(truth[-1,1:3]-truth[0,1:3]))
