"""Train once on segregated captures. Legacy cone comparison is not a model holdout."""
from core import *
from scipy.spatial import cKDTree
import json,time

def failure():
    folder=VALID/'lidar_link/live.6bPEwI'
    ego=[v for v in map(json.loads,(folder/'metrics.jsonl').open()) if v['topic']=='ego']
    stamps=np.array([m['stamp'] for m in ego])
    target={m['stamp']:o[2:4] for m in map(json.loads,(folder/'objects.jsonl').open())
            for o in m['objects'] if o[0]==15 and math.dist(o[2:4],[19.2,26.9])<1.}
    seen=set()
    for m in map(json.loads,(folder/'boxes.jsonl').open()):
        s=round(m['stamp']*1000)*1000000
        if s not in target:continue
        e=ego[np.argmin(abs(stamps-s))]
        if abs(e['stamp']-s)>50000000:continue
        c,t=math.cos(e['yaw']),math.sin(e['yaw'])
        for b in m['boxes']:
            x,y,_=b['xyz'];x+=2.389;y+=.008
            if math.dist([e['x']+c*x-t*y,e['y']+t*x+c*y],target[s])>.75:continue
            l,w,h=b['size']
            key=(round(l,1),round(w,1),round(h,1))
            if key in seen:continue
            seen.add(key)
            yield [max(l,w),min(l,w),h,math.log1p(b['points']),max(l,w)/max(.04,min(l,w)),l*w]

def run(folder,out):
    sessions={'train':[],'test':[],'legacy':[]}
    names={};hashes={};features={};meta={}
    for p in sorted(folder.glob('*.npz')):
        tag=p.stem
        part=('legacy' if tag in ['qUThG3','2TGf5n'] else
              'test' if '_test.' in tag or tag=='C6mjHj' else 'train')
        sessions[part].append(tag)
        d=dict(np.load(p))
        names.setdefault(part,set()).update(set(d['model'])-{'scene'})
        hashes.setdefault(part,set()).update(d['hashes'])
        features.setdefault(part,[]).append(d)
    assert not (names['test']&names['train'] or hashes['train']&(hashes['test']|hashes['legacy']))
    def merge(k):
        return {field:np.concatenate([d[field] for d in features[k]]) for field in ['x','ok','y','r','xy']}
    tr,te,old=map(merge,['train','test','legacy'])
    # Keep test structures away from training objects, the old failure and the old cone.
    near=cKDTree(np.vstack([tr['xy'],[19.2,26.9],[54.75,62.58]])).query(te['xy'])[0]
    take=(te['y']!=3)|(near>8)
    te={k:v[take] for k,v in te.items()}
    x=tr['x'][tr['ok']];y=tr['y'][tr['ok']].astype(np.int32)
    reserved={v.tobytes() for dataset in (te,old) for v in dataset['x'][dataset['ok']]}
    unique=np.array([v.tobytes() not in reserved for v in x])
    removed=int((~unique).sum())
    x,y=x[unique],y[unique]
    f=list(failure())
    if f:
        # Only six geometry features survived in this log. Impute remaining columns
        # using training medians, never synthesize point clouds or validation rows.
        hard=np.tile(np.median(x,axis=0),(len(f),1))
        hard[:,:6]=f
        x=np.vstack([x,hard]);y=np.r_[y,np.full(len(f),3,np.int32)]
        sessions['train'].append('6bPEwI')
    counts=np.bincount(y,minlength=4)
    cv2.setRNGSeed(72)
    forest=cv2.ml.RTrees_create()
    forest.setMaxDepth(14);forest.setMinSampleCount(3)
    forest.setActiveVarCount(6)
    forest.setPriors((counts.min()/counts).astype(np.float32))
    forest.setTermCriteria((cv2.TERM_CRITERIA_MAX_ITER,220,0.))
    if not forest.train(x,cv2.ml.ROW_SAMPLE,y):raise RuntimeError("RTrees training failed")
    out.mkdir(exist_ok=False)
    forest.save(str(out/'forest.xml'))
    forest=cv2.ml.RTrees_load(str(out/'forest.xml'))
    pred=np.full(len(te['y']),4)
    pred[te['ok']]=classify(forest,te['x'][te['ok']])[0]
    cm=np.zeros((4,5),int)
    np.add.at(cm,(te['y'],pred),1)
    for i,label in enumerate(CLASSES):
        tp=int(cm[i,i])
        p=tp/max(1,int(cm[:,i].sum()))
        r=tp/max(1,int(cm[i].sum()))
        dist={}
        for low,high in [(0,7.5),(7.5,12.5),(12.5,17.5),(17.5,22.5),(22.5,27.5),(27.5,100)]:
            mask=(te['y']==i)&(te['r']>=low)&(te['r']<high)
            dist[str(low)]=[int((pred[mask]==i).sum()),int(te['ok'][mask].sum()),int(mask.sum())]
        meta[label]=dict(precision=p,recall=r,f1=2*p*r/max(p+r,1e-9),distance=dist)
    base=np.load(VALID/'lidar_model_01/features.npz')
    keep=(~base['train'])&(base['y']==1)
    assert sorted(base['stamp'][keep])==sorted(np.concatenate([d['stamp'] for d in features['legacy']]))
    baseline=cv2.ml.RTrees_load(str(VALID/'lidar_model_people_02/forest.xml'))
    previous=int((baseline.predict(base['x'][keep])[1]==3).sum())
    legacy=np.bincount(classify(forest,old['x'][old['ok']])[0],minlength=4)
    result=dict(classes=CLASSES,fields=FIELDS,train=counts.tolist(),sessions=sessions,
                models={k:sorted(v) for k,v in names.items()},failure_geometry=len(f),removed_shared_features=removed,
                legacy_old_pedestrian=previous,legacy_new=legacy.tolist(),
                actual_rows_prediction_columns_plus_missed=cm.tolist(),metrics=meta,
                distance_key='lower bound metres; [correct, matched, total]',
                limits='Other is weakly labelled per detected cluster only. Precision excludes unmatched proposals. Repeated stationary frames, same simulator map. Votes are uncalibrated.')
    (out/'report.json').write_text(json.dumps(result,indent=2))
    np.savez_compressed(out/'validation.npz',**te,pred=pred)
    print(counts,len(f),previous,legacy,cm,meta,sep='\n')

if __name__=='__main__':run(*map(Path,sys.argv[1:]))
