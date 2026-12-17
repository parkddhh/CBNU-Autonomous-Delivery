"""Replay saved detections, using actual measurement poses when available."""
import sys,json,math,collections
from pathlib import Path
import numpy as np
root=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(root/('validation/motion/old/tools/lidar_link' if '--old' in sys.argv else 'tools/lidar_link')))
from tracking import Tracker
d=Path(sys.argv[1])
e=[json.loads(l) for l in open(d/'metrics.jsonl') if '"ego"' in l]
times=np.array([m['stamp']/1e9 for m in e])
values=np.array([[m[k] for m in e] for k in ('x','y','yaw','z')])
values[2]=np.unwrap(values[2])
tracker=Tracker()
route=None
if '--route' in sys.argv:
    from motion import route_segments
    route=route_segments(np.array(json.loads(Path(sys.argv[sys.argv.index('--route')+1]).read_text())['points'])[:,:2])
poses={m['stamp']:m['pose'] for m in map(json.loads,open(d/'objects.jsonl')) if 'pose' in m}
if '--raw' in sys.argv:
    sys.path.insert(0,str(root/'tools/perception'))
    from detect import detect
    clouds=Path(sys.argv[sys.argv.index('--raw')+1])/'clouds'
    if not poses:raise ValueError('recorded TF required for raw replay')
stats=collections.Counter()
raw_count=0
pose_error=[]
ids=set()
for line in open(d/'boxes.jsonl'):
    m=json.loads(line)
    t=m['stamp']
    if poses:
        stamp=m.get('ns',round(t*1e9))
        if stamp not in poses:continue
        pose=np.array(poses[stamp])
        if '--raw' in sys.argv:
            points=np.fromfile(clouds/(str(stamp)+'.bin'),dtype='<f4').reshape(-1,4)
            assert points.shape==(69504,4)
            m['boxes']=detect(points[:,:3],extended=True)
            raw_count+=1
        if times[0]<=t<=times[-1]:
            body=pose[:3,3]-pose[:3,:3]@[2.389,.008,1.622]
            xy=[np.interp(t,times,row) for row in values[:2]]
            yaw=np.interp(t,times,values[2])
            dyaw=math.atan2(pose[1,0],pose[0,0])-yaw
            pose_error.append((math.dist(body[:2],xy),abs(math.degrees(math.remainder(dyaw,2*math.pi)))))
    else:
        pose=np.eye(4)
        x,y,yaw,z=[np.interp(t,times,row) for row in values]
        c,s=math.cos(yaw),math.sin(yaw)
        pose[:2,:2]=[[c,-s],[s,c]]
        pose[:3,3]=[x,y,z]+pose[:3,:3]@[2.389,.008,1.622]
    _,stop=tracker.update(t,pose,m['boxes'],route) if route is not None else tracker.update(t,pose,m['boxes'])
    stats.update(set(stop))
    if 1797266597.84<t<1797266598.51:
        for b in m['boxes']:
            if 9<b['xyz'][0]<12 and 7<b['xyz'][1]<9:
                p=pose[:3,:3]@b['xyz']+pose[:3,3]
                print(t,p[:2].round(3),np.round(b['size'],2),round(math.degrees(b['yaw']+yaw)%180,1),b['points'])
    for o in tracker.items:
        rel=pose[:2,:2].T@(o.xyz[:2]-pose[:2,3])
        if (o.moving or o.kind=='vehicle?' or getattr(o,'uncertain',False)) and abs(rel[1])<=7+o.size/2 and o.uid not in ids:
            print('risk',t,o.uid,o.kind,rel.round(2),o.height, getattr(getattr(o,'motion',None),'label',None))
            ids.add(o.uid)
if pose_error:print('raw',raw_count,'XY m, yaw deg p95/max',np.percentile(pose_error,[95,100],axis=0))
print(stats,len(ids))
