"""Match recorded pedestrian positions to measured clusters and fit a separate model."""
import argparse,json
from pathlib import Path
import cv2
import numpy as np
from scipy.optimize import linear_sum_assignment
from train import VALID,FEATURES,NAMES,detect,features,interpolate

def examples(folder, audit=None):
    data=json.loads((folder/'sync.json').read_text())
    truth=sorted((s,objects) for s,_,_,objects in data['truth'] if s>0 and objects)
    if not any(o[0]=='pedestrian' for _,objects in truth for o in objects):
        raise SystemExit(f'{folder}: pedestrian_list 비어 있음. 모델 변경 없음.')
    stamps=np.asarray([s for s,_ in truth],np.int64)
    tf=[]
    for stamp,b,l in data['poses']:
        mount=np.array(l)
        if np.linalg.norm(mount[:3,3]-[2.389,.008,1.622])>.02:
            raise SystemExit('LiDAR mount mismatch')
        if not tf or stamp>tf[-1][0]:tf.append((stamp,np.array(b)@mount))
    if not tf:raise SystemExit('No TF data')
    for stamp in data['scans']:
        if not tf[0][0]<=stamp<=tf[-1][0]:continue
        j=np.argmin(abs(stamps-stamp))
        if abs(int(stamps[j])-stamp)>50_000_000:continue
        try:pose=interpolate(tf,stamp)
        except ValueError:continue
        people=[o for o in truth[j][1] if o[0]=='pedestrian']
        if not people:continue
        xyz=np.fromfile(folder/f'{stamp}.bin','<f4').reshape(-1,4)[:,:3]
        boxes=detect(xyz,extended=True)
        if audit is not None:
            for person in people:
                distance=np.linalg.norm(np.asarray(person[3:5])-pose[:2,3])
                audit['refs'][stamp,person[2]]=5*round(distance/5)
        if not boxes:continue
        centers=np.array([(pose@[*b['xyz'],1])[:3] for b in boxes])
        refs=np.array([p[3:6] for p in people])
        cost=np.linalg.norm(centers[None,:,:2]-refs[:,None,:2],axis=2)
        valid=(cost<.65)&(np.abs(centers[None,:,2]-refs[:,None,2])<2.)
        if audit is not None:
            audit['far'].extend(features(boxes[k],xyz) for k in np.where(cost.min(axis=0)>1.2)[0])
        ii,jj=linear_sum_assignment(np.where(valid,cost,1e5))
        for i,k in zip(ii,jj):
            if not valid[i,k] or valid[:,k].sum()!=1:continue
            other=[o for o in truth[j][1] if o[0]!='pedestrian']
            if any(np.linalg.norm(centers[k,:2]-o[3:5])<.7+np.hypot(*o[6:8])/2 for o in other):continue
            yield stamp,people[i][2],features(boxes[k],xyz)

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('capture',type=Path)
    parser.add_argument('--holdout',type=Path)
    parser.add_argument('--extra',type=Path,action='append',default=[])
    parser.add_argument('--extra-test',type=Path,action='append',default=[])
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    if args.holdout and args.capture.resolve()==args.holdout.resolve():
        raise SystemExit('Use a separate capture for validation')
    training=[args.capture,*args.extra]
    testing=([args.holdout] if args.holdout else [])+args.extra_test
    if len({p.resolve() for p in training+testing})!=len(training+testing):
        raise SystemExit('Duplicate capture')
    def models(paths):
        return sorted({a[1] for path in paths for _,_,batch,_ in
                       json.loads((path/'sync.json').read_text()).get('manifest',[]) for a in batch})
    if set(models(training))&set(models(testing)):raise SystemExit('Overlapping pedestrian models')
    rows=[row for folder in training for row in examples(folder)]
    if len(rows)<10:raise SystemExit(f'보행자 일치 표본 {len(rows)}개. 학습 보류.')
    audit=dict(refs={},far=[])
    test=[row for folder in testing for row in examples(folder,audit)]
    base=np.load(VALID/'lidar_model_01/features.npz')
    train=base['train']
    x=np.vstack([base['x'][train],np.asarray([v for _,_,v in rows],np.float32)])
    y=np.r_[base['y'][train],np.full(len(rows),3,np.int32)]
    count=np.bincount(y,minlength=4)
    cv2.setRNGSeed(7)
    model=cv2.ml.RTrees_create()
    model.setMaxDepth(9);model.setMinSampleCount(3)
    model.setPriors((count.min()/count).astype(np.float32))
    model.setTermCriteria((cv2.TERM_CRITERIA_MAX_ITER,80,0.))
    if not model.train(x,cv2.ml.ROW_SAMPLE,y):raise RuntimeError('training failed')
    xt=base['x'][~train];yt=base['y'][~train]
    if test:
        xt=np.vstack([xt,np.asarray([v for _,_,v in test],np.float32)])
        yt=np.r_[yt,np.full(len(test),3,np.int32)]
    pred=model.predict(xt)[1].ravel().astype(int)
    cm=np.zeros((4,4),int)
    np.add.at(cm,(yt,pred),1)
    report=dict(classes=NAMES,features=FEATURES,train=count.tolist(),
                pedestrian_ids=len({i for _,i,_ in rows}),pedestrian_test=len(test),
                rows_actual_columns_predicted=cm.tolist(),source=str(args.capture),
                holdout=str(args.holdout) if args.holdout else None,
                limits='Position labels on matched clusters only. Not a driving safety filter.')
    if testing:
        report.update(training_folders=list(map(str,training)),test_folders=list(map(str,testing)),
                      train_models=models(training),test_models=models(testing))
        by_range={}
        matched={(s,i):v for (s,i,_),v in zip(test,pred[len(base['y'][~train]):])}
        for key,r in audit['refs'].items():
            row=by_range.setdefault(r,dict(labels=0,matched=0,recognized=0))
            row['labels']+=1
            row['matched']+=int(key in matched)
            row['recognized']+=int(matched.get(key)==3)
        far=audit['far']
        report.update(distance_m=by_range,other_clusters=len(far),
                      other_predicted_person=int((model.predict(np.asarray(far,np.float32))[1]==3).sum()) if far else 0)
    args.output.mkdir(parents=True,exist_ok=False)
    model.save(str(args.output/'forest.xml'))
    (args.output/'report.json').write_text(json.dumps(report,indent=2))
    np.savez_compressed(args.output/'pedestrians.npz',stamp=[s for s,_,_ in rows],
                        ids=[i for _,i,_ in rows],x=[v for _,_,v in rows])
    print(report)

if __name__=='__main__':main()
