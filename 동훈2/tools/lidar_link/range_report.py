from pathlib import Path
import numpy as np
from detect import detect,candidates
for f in sorted(Path('validation/lidar_link').glob('*.npz')):
    if not (f.stem.startswith('range') or f.stem in ['base','ref','cal']):continue
    d=np.load(f)
    w=d['world']
    targets=((d['target']-w[:3,3])@w[:3,:3])[:,:2]
    hits=[];false=[];counts=[];err=[]
    for p in d['xyz']:
        cones=[np.array(b['xyz'][:2]) for b in detect(p,extended=True) if b['kind']=='cone?']
        if len(targets):
            t=targets[0]
            ds=[np.linalg.norm(c-t) for c in cones]
            near=min(ds,default=np.inf)
            hits.append(int(near<.5))
            if near<.5:err.append(near)
            counts.append(sum(np.linalg.norm(candidates(p,27)[0][:,:2]-t,axis=1)<.5))
        false.append(len(cones)-(hits[-1] if hits else 0))
    print(f.stem, 'range',round(np.linalg.norm(targets),2),'hits',sum(hits),'/',len(false),
          'median points',np.median(counts) if counts else 0,'median error',round(np.median(err),3) if err else None,'other cones/frame',np.mean(false))
