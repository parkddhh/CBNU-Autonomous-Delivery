from pathlib import Path
import numpy as np
for f in sorted(Path('validation/lidar_link').glob('*.npz')):
    if '_' in f.stem:continue
    d=np.load(f)
    if not len(d['target']):continue
    w=d['world'];p=d['xyz'][0];target=((d['target']-w[:3,3])@w[:3,:3])[0]
    dist=np.linalg.norm(p[:,:2]-target[:2],axis=1)
    print(f.stem, np.round(target,2),round(np.linalg.norm(target[:2]),2),len(p[dist<.42]), np.round(p[dist<.42,2],2)[:25])
