"""Inspect a saved MORAI scan without ROS or vehicle control."""
from pathlib import Path
import argparse
import json
import cv2
import numpy as np
from train import ROOT,detect,features,FEATURES

def inspect():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('scan',type=Path)
    cli.add_argument('--model',type=Path,default=ROOT/'validation/lidar_model_01')
    args=cli.parse_args()
    info=json.loads((args.model/'report.json').read_text())
    if info['features']!=FEATURES:raise ValueError('Feature version mismatch')
    model=cv2.ml.RTrees_load(str(args.model/'forest.xml'))
    raw=(np.load(args.scan,allow_pickle=False) if args.scan.suffix=='.npy'
         else np.fromfile(args.scan,'<f4').reshape(-1,4))
    if raw.ndim!=2 or raw.shape[1] not in (3,4):raise ValueError('Expected XYZ or XYZI')
    xyz=raw[:,:3]
    boxes=detect(xyz,extended=True)
    if not boxes:
        print('No cluster proposals')
        return
    x=np.asarray([features(b,xyz) for b in boxes],np.float32)
    for b,y in zip(boxes,model.predict(x)[1].ravel()):
        print(info['classes'][int(y)],'xyz_m',np.round(b['xyz'],2),'points',b['points'])

if __name__=='__main__':inspect()
