"""Approximate stop attribution from recorded ego yaw, excluding roll and pitch."""
import json,sys,math
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'lidar_link'))
from tracking import Tracker
d=Path(sys.argv[1])
e=[json.loads(l) for l in open(d/'metrics.jsonl') if '"ego"' in l]
times=np.array([m['stamp']/1e9 for m in e])
tracker=Tracker()
for line in open(d/'boxes.jsonl'):
    m=json.loads(line)
    t=m['stamp']
    pose=np.eye(4)
    x,y,yaw=[np.interp(t,times,[r[k] for r in e]) for k in ('x','y','yaw')]
    c,s=math.cos(yaw),math.sin(yaw)
    pose[:2,:2]=[[c,-s],[s,c]]
    pose[:2,3]=[x,y]+pose[:2,:2]@[2.389,.008]
    _,stop=tracker.update(t,pose,m['boxes'])
    if 'unverified dynamic target' in stop:
        print(t,stop)
        for o in tracker.items:
            rel=pose[:2,:2].T@(o.xyz[:2]-pose[:2,3])
            if (o.moving or o.kind=='vehicle?') and abs(rel[1])<=7+o.size/2:
                print(o.uid,o.kind,o.moving,rel.round(2),o.origin[:2].round(2),o.xyz[:2].round(2),o.hits)
        break
