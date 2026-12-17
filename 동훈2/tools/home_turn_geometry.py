"""Tangent-continuous circular/straight paths with a fixed minimum turn radius."""
import math
import numpy as np


def normal(v):
    return np.array([-v[1], v[0]])


def arc(center, start, end, sign, radius, step=.10):
    a = math.atan2(*(start-center)[::-1])
    b = math.atan2(*(end-center)[::-1])
    angle = (sign*(b-a)) % (2*math.pi)
    if angle > 2*math.pi-1e-7:
        angle = 0.
    ts = a+sign*np.linspace(0, angle, max(2, math.ceil(angle*radius/step)+1))
    return center+radius*np.column_stack([np.cos(ts),np.sin(ts)])


def bounded_turn(a, b, junction_center, envelope):
    p,q = np.array(a['point'][:2]),np.array(b['point'][:2])
    u,v = np.array(a['tangent']),np.array(b['tangent'])
    candidates=[]
    for radius in [6.5,7.,8.,9.,10.]:
        for s0 in [-1,1]:
            c0=p+s0*radius*normal(u)
            for s1 in [-1,1]:
                c1=q+s1*radius*normal(v)
                delta=c1-c0;d=np.linalg.norm(delta)
                if d < 1e-8:
                    continue
                ratio=(s0-s1)*radius/d
                if abs(ratio)<=1:
                    alpha=math.asin(ratio)
                    for offset in [alpha,math.pi-alpha]:
                        theta=math.atan2(delta[1],delta[0])+offset
                        direction=np.array([math.cos(theta),math.sin(theta)])
                        x=c0-s0*radius*normal(direction)
                        y=c1-s1*radius*normal(direction)
                        if (y-x)@direction < -1e-8:
                            continue
                        straight=np.linspace(x,y,max(2,math.ceil(np.linalg.norm(y-x)/.1)+1))
                        pts=np.vstack([arc(c0,p,x,s0,radius),straight[1:],arc(c1,y,q,s1,radius)[1:]])
                        candidates.append((pts,radius,'CSC'))
                if s0==s1 and d<=4*radius:
                    midpoint=(c0+c1)/2
                    height=math.sqrt(max(0.,(2*radius)**2-(d/2)**2))
                    for side in [-1,1]:
                        cm=midpoint+side*height*normal(delta/d)
                        x,y=(c0+cm)/2,(c1+cm)/2
                        pts=np.vstack([arc(c0,p,x,s0,radius),arc(cm,x,y,-s0,radius)[1:],arc(c1,y,q,s0,radius)[1:]])
                        candidates.append((pts,radius,'CCC'))
    accepted=[]
    for pts,radius,kind in candidates:
        if np.linalg.norm(pts-junction_center,axis=1).max()>envelope+.02:
            continue
        lengths=np.linalg.norm(np.diff(pts,axis=0),axis=1)
        if lengths.sum()>envelope*4:
            continue
        # Ignore coincident joins. Endpoint directions must match the roads.
        pts=pts[np.r_[True,lengths>1e-8]]
        if (pts[1]-pts[0])@u <= 0 or (pts[-1]-pts[-2])@v <= 0:
            continue
        accepted.append((float(lengths.sum()),pts,radius,kind))
    if not accepted:
        raise ValueError(f'No bounded turn for {a["road"]} -> {b["road"]}')
    _,pts,radius,kind=min(accepted,key=lambda item:item[0])
    z=np.linspace(a['point'][2],b['point'][2],len(pts))
    result=[[float(x),float(y),float(z0)] for (x,y),z0 in zip(pts,z)]
    result[0],result[-1]=a['point'],b['point']
    return result,1/radius,{'method':kind,'radius_m':radius}
