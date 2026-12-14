"""Camera asphalt edges confirmed by LiDAR step changes; straight-road fallback.

A bounded near-field continuation is explicitly modelled with growing uncertainty.
It is rejected on poor visual fit, unconfirmed edges, or curvature. No fixed width.
"""
import cv2
import numpy as np
from sensor_road_geometry import project_pixels,transform_points,ObservedArea,raised_points,lidar_obstacles


def visual_edges(frame,K,D,T_base_optical,plane):
    h,w=frame.shape[:2];lab=cv2.cvtColor(frame,cv2.COLOR_BGR2LAB).astype(float)
    seed=lab[int(h*.66):int(h*.79),int(w*.46):int(w*.54)].reshape(-1,3)
    seed=seed[(seed[:,0]>30)&(seed[:,0]<160)&(seed[:,1]>115)&(seed[:,1]<145)&(seed[:,2]>115)&(seed[:,2]<160)]
    if len(seed)<30:raise ValueError('Camera asphalt seed unavailable')
    color=np.median(seed,axis=0)
    mask=((abs(lab[:,:,0]-color[0])<45)&(np.linalg.norm(lab[:,:,1:]-color[1:],axis=2)<10)).astype('uint8')
    mask=cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((1,41),np.uint8))
    pixels={'left':[],'right':[]}
    cx=int(K[0,2])
    for y in range(int(h*.50),int(h*.83),2):
        row=mask[y];choices=np.flatnonzero(row[max(0,cx-25):min(w,cx+26)])+max(0,cx-25)
        if not len(choices):continue
        center=int(choices[np.argmin(abs(choices-cx))]);lo=hi=center
        while lo>0 and row[lo-1]:lo-=1
        while hi<w-1 and row[hi+1]:hi+=1
        if hi-lo<35:continue
        if lo>3:pixels['left'].append([lo,y])
        if hi<w-4:pixels['right'].append([hi,y])
    result={}
    for side,uv in pixels.items():
        if len(uv)<8:raise ValueError('Camera outer road edge missing: '+side)
        points=project_pixels(uv,K,D,T_base_optical,plane)
        points=points[(points[:,0]>3)&(points[:,0]<40)]
        if len(points)<8:raise ValueError('Road edge metric projection unsupported')
        rng=np.random.default_rng(0);best=None
        for _ in range(100):
            pair=points[rng.choice(len(points),2,replace=False)]
            if abs(pair[1,0]-pair[0,0])<3:continue
            a=(pair[1,1]-pair[0,1])/(pair[1,0]-pair[0,0]);b=pair[0,1]-a*pair[0,0]
            inside=abs(points[:,1]-a*points[:,0]-b)<.22
            if best is None or inside.sum()>best.sum():best=inside
        if best is None or best.mean()<.75:raise ValueError(f'Road edge not a supported straight segment: {side}, fraction={0 if best is None else best.mean():.2f}, points={np.round(points[::5,:2],2).tolist()}')
        support=points[best]
        if np.ptp(support[:,0])<8:raise ValueError('Road edge observed span too short')
        a,b=np.polyfit(support[:,0],support[:,1],1)
        residual=float(np.sqrt(np.mean((support[:,1]-a*support[:,0]-b)**2)))
        if abs(a)>.18 or residual>.18:raise ValueError('Road edge curvature/orientation exceeds fallback model')
        result[side]=dict(a=float(a),b=float(b),residual=residual,min_x=float(support[:,0].min()),max_x=float(support[:,0].max()),points=support)
    return result,mask


def confirm_step(points,plane,edge,side):
    heights=points@plane[0]+plane[1];sign=1 if side=='left' else -1
    confirmed=[]
    for x in np.arange(4.,33.,1.5):
        near=abs(points[:,0]-x)<1.
        local_height=heights[near]
        local_distance=sign*(points[near,1]-edge['a']*points[near,0]-edge['b'])
        best=None
        for delta in np.arange(-.85,.851,.05):
            distance=local_distance-sign*delta
            inside=local_height[(distance<-.08)&(distance>-.55)]
            outside=local_height[(distance>.08)&(distance<.55)]
            if len(inside)<3 or len(outside)<3:continue
            step=float(np.median(outside)-np.median(inside))
            if not .035<step<.28:continue
            score=step-.03*abs(delta)
            if best is None or score>best[0]:best=(score,edge['a']*x+edge['b']+delta,step)
        if best is not None:confirmed.append((float(x),float(best[1]),best[2]))
    if len(confirmed)<4 or np.ptp(np.array(confirmed)[:,0])<6.:
        raise ValueError('Camera edge lacks LiDAR step confirmation: '+side)
    values=np.array(confirmed);rng=np.random.default_rng(0);best=None
    for _ in range(80):
        pair=values[rng.choice(len(values),2,replace=False)]
        if abs(pair[1,0]-pair[0,0])<3:continue
        a=(pair[1,1]-pair[0,1])/(pair[1,0]-pair[0,0]);b=pair[0,1]-a*pair[0,0]
        good=abs(values[:,1]-a*values[:,0]-b)<.2
        if best is None or good.sum()>best.sum():best=good
    support=values[best]
    if len(support)<4 or np.ptp(support[:,0])<6:raise ValueError('LiDAR boundary fit unsupported')
    a,b=np.polyfit(support[:,0],support[:,1],1)
    if abs(a)>.15:raise ValueError('LiDAR road edge not a supported straight segment')
    edge.update(min_x=min(edge['min_x'],float(support[:,0].min())),a=float(a),b=float(b),step_residual=float(np.sqrt(np.mean((support[:,1]-a*support[:,0]-b)**2))))
    return support.tolist()


def camera_supported_corridor(frame,points,T_optical_base,K,D,plane,T_map_base,cfg):
    edges,mask=visual_edges(frame,K,D,np.linalg.inv(T_optical_base),plane)
    checks={side:confirm_step(points,plane,edge,side) for side,edge in edges.items()}
    first=max(e['min_x'] for e in edges.values());end=min(cfg.front_m,min(e['max_x'] for e in edges.values()))
    if first+cfg.rear_m>12. or end<cfg.minimum_forward_m:raise ValueError('Road model near-field continuation/forward span unsupported')
    measured_end=end
    # Bounded forward continuation must still project onto observed asphalt.
    # It is an estimated straight-road segment, never a default fixed width.
    for xx in np.arange(end+.5,min(cfg.front_m,end+8.)+.001,.5):
        lo=edges['right']['a']*xx+edges['right']['b']+.4
        hi=edges['left']['a']*xx+edges['left']['b']-.4
        yy=np.linspace(lo,hi,11);zz=-(plane[0][0]*xx+plane[0][1]*yy+plane[1])/plane[0][2]
        base=np.column_stack((yy*0+xx,yy,zz));optical=transform_points(base,T_optical_base)
        if np.any(optical[:,2]<=0):break
        uv=cv2.projectPoints(optical,np.zeros(3),np.zeros(3),K,D)[0][:,0,:]
        pixel=np.rint(uv).astype(int);good=(pixel[:,0]>=0)&(pixel[:,0]<mask.shape[1])&(pixel[:,1]>=0)&(pixel[:,1]<mask.shape[0])
        if not good.all() or mask[pixel[:,1],pixel[:,0]].mean()<.8:break
        end=float(xx)
    x=np.arange(-cfg.rear_m,end+.001,.5);bounds={}
    for side,e in edges.items():
        uncertainty=cfg.uncertainty_m+e.get('step_residual',e['residual'])+.02*(np.maximum(0,e['min_x']-x)+np.maximum(0,x-measured_end))
        y=e['a']*x+e['b']+(-uncertainty if side=='left' else uncertainty)
        z=-(plane[0][0]*x+plane[0][1]*y+plane[1])/plane[0][2]
        bounds[side]=np.column_stack((x,y,z))
    width=bounds['left'][:,1]-bounds['right'][:,1]
    if width.min()<2.9 or width.max()>12. or np.ptp(width)>1.2:raise ValueError('Measured road model width inconsistent')
    polygon=transform_points(np.vstack((bounds['right'],bounds['left'][::-1])),T_map_base)[:,:2].tolist()
    occupied=transform_points(raised_points(points,plane),T_map_base)[:,:2]
    area=ObservedArea(polygon,occupied,'camera asphalt edges + confirmed LiDAR step, bounded near-field model')
    metrics=dict(road_model='camera_edges_lidar_steps',min_width_m=float(width.min()),max_width_m=float(width.max()),front_m=float(x[-1]),
                 inferred_nearfield_m=float(first+cfg.rear_m),inferred_forward_m=float(end-measured_end),edge_step_checks={k:len(v) for k,v in checks.items()})
    return area,lidar_obstacles(points,T_map_base,plane),metrics
