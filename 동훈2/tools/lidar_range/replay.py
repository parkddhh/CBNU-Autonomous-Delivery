"""Offline only. Run with PYTHONPATH=tools/lidar_classes."""
from dataset import capture,legacy,VALID,detect,np,json,Path
from sparse import proposals
import hashlib,sys

def collect(tag,out):
    data=np.load(VALID/'class_features_01'/(tag+'.npz'))
    source=capture(VALID/tag) if '.' in tag else legacy(tag)
    rows=[]
    for i,(p,pose,refs) in enumerate(source):
        raw=p.read_bytes()
        assert hashlib.sha256(raw).hexdigest()==data['hashes'][i]
        cloud=np.frombuffer(raw,'<f4').reshape(-1,4)
        boxes=detect(cloud[:,:3],extended=True)
        for v in proposals(cloud,boxes):
            xy=(pose@[*v['xyz'],1])[:2]
            rows.append(dict(tag=tag,stamp=p.stem,xy=xy.tolist(),box=v))
    assert i+1==len(data['hashes'])
    print(tag,len(rows),flush=True)
    (out/(tag+'.json')).write_text(json.dumps(rows))

if __name__=='__main__':
    out=Path(sys.argv[1]);out.mkdir(parents=True,exist_ok=True)
    for p in sorted((VALID/'class_features_01').glob('*.npz')):
        if not (out/(p.stem+'.json')).exists():collect(p.stem,out)
