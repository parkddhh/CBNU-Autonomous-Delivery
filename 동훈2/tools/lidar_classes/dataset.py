"""Offline extraction. One row per reference, including missed proposals."""
import json,hashlib,time
from scipy.optimize import linear_sum_assignment
from core import *

def capture(folder):
    d=json.loads((folder/'sync.json').read_text())
    poses=[(s,np.array(b)@np.array(l)) for s,b,l in d['poses']]
    truth=sorted((s,o) for s,_,_,o in d['truth'] if s>0)
    stamps=np.array([s for s,_ in truth])
    for start,end,items,_ in d['manifest']:
        for s in d['scans'][start:end]:
            j=np.argmin(abs(stamps-s))
            if abs(stamps[j]-s)>50e6 or not poses[0][0]<=s<=poses[-1][0]:continue
            try:pose=interpolate(poses,s)
            except ValueError:continue
            refs=[]
            for _,model,r,_,pos in items:
                objs=[o for o in truth[j][1] if o[1]==model and math.dist(o[3:5],pos[:2])<1]
                if len(objs)!=1:raise ValueError((folder,s,model))
                o=objs[0]
                y={'pedestrian':1,'vehicle':2,'other':0}[o[0]]
                refs.append((model,r,y,o[3:5]))
            yield folder/f'{s}.bin',pose,refs

def legacy(tag):
    log=next(p for p in VALID.glob('drive_trial/map.*/lidar.log') if Path(p.open().readline().strip()).name=='live.'+tag)
    folder=VALID/'lidar_link'/('live.'+tag)
    poses={m['stamp']:np.array(m['pose']) for m in map(json.loads,(folder/'objects.jsonl').open()) if 'pose' in m}
    cones=next(json.loads(line)['cones'] for line in (folder/'metrics.jsonl').open() if '"topic": "truth"' in line)
    files=[p for p in sorted((log.parent/'clouds').glob('*.bin')) if int(p.stem) in poses]
    compare=tag in ['qUThG3','2TGf5n']
    for k in np.linspace(0,len(files)-1,20 if compare else (120 if tag=='C6mjHj' else 36),dtype=int):
        p=files[k]
        yield p,poses[int(p.stem)],cones

def build(out,folder):
    tag=folder.name
    dest=out/(tag+'.npz')
    if dest.exists():return
    old=not folder.is_dir()
    compare=tag in ['qUThG3','2TGf5n']
    rows=[];timings=[];hashes=[]
    for p,pose,refs in (legacy(tag) if old else capture(folder)):
        raw=p.read_bytes()
        hashes.append(hashlib.sha256(raw).hexdigest())
        cloud=np.frombuffer(raw,'<f4').reshape(-1,4)
        start=time.perf_counter()
        boxes,x=extract(cloud)
        timings.append((time.perf_counter()-start)*1000)
        centers=np.array([(pose@[*b['xyz'],1])[:2] for b in boxes]).reshape(-1,2)
        if old and not compare:
            for j,xy in enumerate(centers):
                if any(math.dist(xy,o)<5 for o in refs):continue
                r=math.hypot(*boxes[j]['xyz'][:2])
                rows.append((p.stem,'scene',r,3,True,xy,x[j]))
            continue
        if compare:
            refs=[('legacy',math.dist(pose[:2,3],o),0,o) for o in refs]
        distance=np.linalg.norm(np.array([v[3] for v in refs])[:,None,:]-centers[None,:,:],axis=2)
        allowed=distance<np.array([(.5,.65,2.5)[ref[2]] for ref in refs])[:,None]
        ii,jj=linear_sum_assignment(np.where(allowed,distance,1e5))
        match={i:j for i,j in zip(ii,jj) if allowed[i,j] and allowed[:,j].sum()==1}
        for i,(model,r,y,pos) in enumerate(refs):
            rows.append((p.stem,model,r,y,i in match,pos,x[match[i]] if i in match else np.zeros(len(FIELDS))))
    stamp,model,r,y,ok,xy,x=zip(*rows)
    np.savez_compressed(dest,stamp=stamp,model=model,r=r,y=y,ok=ok,xy=xy,x=np.float32(x),
                        ms=timings,hashes=hashes)
    print(tag,len(timings),len(rows),sum(ok),flush=True)

if __name__=='__main__':
    out=Path(sys.argv[1])
    out.mkdir(exist_ok=True,parents=True)
    for name in sys.argv[2:]:build(out,Path(name))
