"""Static MORAI cone trial: map cells, independent of labels and track IDs."""
from dataclasses import dataclass
import math
import numpy as np

CELL = .4
PAD = .4  # per side, includes the 8 cm sampling grid
HOLD = 2.


@dataclass
class Cell:
    z: float
    last: float
    clear: int = 0


def ground_support(mask, near, far):
    lo=max(0,math.floor(near*2))
    hi=min(32,math.ceil(far*2))
    return hi>lo and bool(mask & (((1 << hi)-1) ^ ((1 << lo)-1)))


class Occupancy:
    def __init__(self):
        self.cells={}
        self.stamp=None
        self.position=None
        self.streak=0
        self.lost=None

    def scan_speed(self, stamp, position):
        if self.stamp is None:
            return 0.
        return math.dist(position[:2], self.position[:2]) / (stamp - self.stamp)

    def update(self,stamp,pose,evidence,lost):
        if not isinstance(evidence,dict) or not np.isfinite(pose).all():
            raise ValueError('Missing occupancy evidence or transform')
        ground=evidence.get('ground')
        if not isinstance(ground,list) or len(ground)!=60 or not all(
                isinstance(m,int) and 0<=m<2**32 for m in ground):
            raise ValueError('Missing ground coverage')
        columns=np.asarray(evidence.get('columns'),dtype=float)
        if columns.shape==(0,):columns=columns.reshape(0,3)
        if columns.ndim!=2 or columns.shape[1]!=3 or not np.isfinite(columns).all():
            raise ValueError('Invalid occupied columns')
        pos=pose[:3,3]
        dt=0. if self.stamp is None else stamp-self.stamp
        if self.stamp is not None and dt<=0:
            raise ValueError('Non-increasing scan time')
        speed=self.scan_speed(stamp,pos)
        continuous=0<dt<.25 and lost==self.lost
        self.streak=self.streak+1 if continuous else 1
        self.position=pos.copy()
        self.stamp,self.lost=stamp,lost
        stop=[]
        if self.streak<3:stop.append('waiting for continuous scans')
        if speed>20/3.6+1:stop.append('pose discontinuity')
        # Keep the existing 0.7 s reaction and 0.8 m/s² braking model.
        reserve=.7*speed+speed**2/1.6
        # Check the forward fan for gaps in the near-road scan rings.
        # No inference of free space behind an occluder from empty boxes.
        horizon=max(4.,1.15+reserve+.5)
        for sector in range(19,41):
            cosine=math.cos(math.radians((sector+.5)*3-90))
            if not ground_support(ground[sector],3.,horizon/cosine+1.):
                stop.append('unobserved forward sector')
                break

        xyz=columns@pose[:3,:3].T+pos
        keys=np.floor(xyz[:,:2]/CELL).astype(np.int64)
        if len(keys):
            unique,indices=np.unique(keys,axis=0,return_index=True)
            for key,i in zip(unique,indices):
                self.cells[tuple(key)]=Cell(float(xyz[i,2]),stamp)

        rows={}
        for key,cell in list(self.cells.items()):
            i,j=map(int,key)
            center=np.array([(i+.5)*CELL,(j+.5)*CELL,cell.z])
            x,y,_=pose[:3,:3].T@(center-pos)
            if math.hypot(x,y)>45 or x < -10:
                del self.cells[key]
                continue
            if cell.last!=stamp:
                # A missing return is not negative evidence. Require direct
                # road support at this range and beyond for three scans.
                r=math.hypot(x,y)
                sector=int((math.degrees(math.atan2(y,x))+90)//3)
                seen=(x>0 and 0<=sector<60 and 3.3<r<14 and
                      ground_support(ground[sector],r-.25,r+.25) and
                      ground_support(ground[sector],r+.5,r+2.))
                cell.clear=cell.clear+1 if continuous and seen else 0
                if stamp-cell.last>HOLD and cell.clear>=3:
                    del self.cells[key]
                    continue
            if abs(y)>12 or x>32:continue
            extent=(CELL/2+PAD)*(abs(pose[0,0])+abs(pose[1,0]))
            if x>0 and abs(y)<1.19+extent and x-1.15-extent<reserve:
                if 'inside braking reserve' not in stop:stop.append('inside braking reserve')
            rows.setdefault(j,[]).append((i,cell.z))

        # Only join contiguous cells. Never bridge an empty gap or fill
        # an entire enclosing rectangle around a curved roadside surface.
        boxes=[]
        for j,row in sorted(rows.items()):
            row.sort()
            start=0
            for k in range(1,len(row)+1):
                if k<len(row) and row[k][0]==row[k-1][0]+1 and abs(row[k][1]-row[start][1])<.5:
                    continue
                left,right=row[start][0],row[k-1][0]
                z=max(v for _,v in row[start:k])
                boxes.append(((left+right+1)*CELL/2,(j+.5)*CELL,z,
                              (right-left+1)*CELL+2*PAD,CELL+2*PAD))
                start=k
        return boxes,stop
