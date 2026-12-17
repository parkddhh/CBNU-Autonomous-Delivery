"""Offline proposal classifier. No ROS dependencies, commands or planner filtering."""
import json,sys,math
from pathlib import Path
import cv2
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'tools'/p) for p in ('perception','lidar_link')]
from detect import detect
from tracking import interpolate

VALID=ROOT/'validation'
NAMES=['background','cone','vehicle','pedestrian']
CONE_SESSIONS={'GORTlE','qUThG3','2TGf5n','oF545n','DxUvXr','2pdJRj'}
HOLDOUT={'qUThG3','2TGf5n','vyk8fpax','mnn4_o61','tkl8qo7q'}
FEATURES=['long','short','height','log_count','aspect','area','z_span','z_std','xy_minor_std']

def features(box,xyz):
    # No object name, world coordinates, track ID or simulator truth as inputs.
    x,y,z=box['xyz']
    l,w,h=box['size']
    c,s=math.cos(box['yaw']),math.sin(box['yaw'])
    near=xyz[(abs(xyz[:,0]-x)<l+w+.15)&(abs(xyz[:,1]-y)<l+w+.15)&
             (abs(xyz[:,2]-z)<h/2+.10)]
    dx,dy=near[:,0]-x,near[:,1]-y
    local=near[(abs(c*dx+s*dy)<l/2+.08)&(abs(c*dy-s*dx)<w/2+.08)]
    span=std=minor=0.
    if len(local)>=2:
        span=np.ptp(local[:,2])
        std=np.std(local[:,2])
        minor=np.std(c*local[:,1]-s*local[:,0])
    return [max(l,w),min(l,w),h,math.log1p(box['points']),max(l,w)/max(.04,min(l,w)),
            l*w,span,std,minor]

def frames():
    for log in sorted(VALID.glob('drive_trial/map.*/lidar.log')):
        name=Path(log.read_text().splitlines()[0]).name.removeprefix('live.')
        if name not in CONE_SESSIONS:continue
        d=VALID/'lidar_link'/('live.'+name)
        # These six recordings contain a single stationary simulator cone.
        with (d/'metrics.jsonl').open() as f:
            truth=next(json.loads(line)['cones'] for line in f if '"topic": "truth"' in line)
        if len(truth)!=1:raise ValueError(name)
        with (d/'objects.jsonl').open() as f:
            poses={m['stamp']:np.array(m['pose']) for m in map(json.loads,f) if 'pose' in m}
        files=[p for p in sorted((log.parent/'clouds').glob('*.bin')) if int(p.stem) in poses]
        for k in np.linspace(0,len(files)-1,min(20,len(files)),dtype=int):
            p=files[k]
            yield name,p.stem,np.fromfile(p,'<f4').reshape(-1,4)[:,:3],poses[int(p.stem)],1,np.array(truth[0])
    for p in sorted(VALID.glob('motion/npc.*/raw.npz')):
        with np.load(p) as a:
            name=p.parent.name.split('.')[-1]
            t,ix=np.unique(a['truth'][:,0],return_index=True)
            truth=a['truth'][ix]
            tf=list(zip(a['times'],a['base']))
            mount=a['mount'][0]
            for stamp,points in zip(a['stamps'],a['points']):
                if not (tf[0][0]<=stamp<=tf[-1][0] and t[0]<=stamp<=t[-1]):continue
                if min(abs(t-float(stamp)))>50e6:continue
                xy=np.array([np.interp(stamp,t,truth[:,k]) for k in (1,2)])
                yield name,str(stamp),points[:,:3],interpolate(tf,stamp)@mount,2,xy

def main(out):
    out.mkdir(parents=True,exist_ok=False)
    rows=[];counts={}
    for name,stamp,xyz,pose,label,xy in frames():
        counts.setdefault(name,[0,0])[0]+=1
        boxes=detect(xyz,extended=True)
        distances=[np.linalg.norm((pose@[*b['xyz'],1])[:2]-xy) for b in boxes]
        nearest=int(np.argmin(distances)) if boxes else -1
        for i,(b,d) in enumerate(zip(boxes,distances)):
            if i==nearest and d<(.5 if label==1 else 2.5):
                y=label
                counts[name][1]+=1
            elif d>(1.5 if label==1 else 4.):y=0
            else:continue
            rows.append((name,stamp,y,features(b,xyz)))
    x=np.array([r[-1] for r in rows],np.float32)
    y=np.array([r[2] for r in rows],np.int32)
    train=np.array([r[0] not in HOLDOUT for r in rows])
    n=np.bincount(y[train],minlength=3)
    if not np.all(n):raise ValueError(f'Insufficient training labels {n}')
    cv2.setRNGSeed(7)
    model=cv2.ml.RTrees_create()
    model.setMaxDepth(9);model.setMinSampleCount(3)
    model.setPriors((n.min()/n).astype(np.float32))
    model.setTermCriteria((cv2.TERM_CRITERIA_MAX_ITER,80,0.))
    if not model.train(x[train],cv2.ml.ROW_SAMPLE,y[train]):raise RuntimeError('training failed')
    pred=model.predict(x[~train])[1].ravel().astype(int)
    cm=np.zeros((3,3),int)
    np.add.at(cm,(y[~train],pred),1)
    model.save(str(out/'forest.xml'))
    report=dict(classes=NAMES[:3],features=FEATURES,train=n.tolist(),heldout=sorted(HOLDOUT),
        frames_and_matches=counts,rows_actual_columns_predicted=cm.tolist(),
        limits='Weak position labels. Same map and cone site. No pedestrian examples. Do not use as a safety filter.')
    (out/'report.json').write_text(json.dumps(report,indent=2))
    np.savez_compressed(out/'features.npz',x=x,y=y,train=train,session=[r[0] for r in rows],stamp=[r[1] for r in rows])
    print(counts,n,cm,sep='\n')

if __name__=='__main__':main(Path(sys.argv[1]))
