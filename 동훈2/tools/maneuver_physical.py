"""Fit a bicycle-body trajectory to GPS click points, including antenna offset."""
import math
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import least_squares
from maneuver_geometry import CURVATURE_LIMIT,line_distance

def fit_physical(draft,entry_heading,exit_heading):
    raw=[np.asarray(s['points'],dtype=float) for s in draft['segments']]
    sign=[1,-1,1];f=.942
    angle=lambda v:math.atan2(v[1],v[0])
    mean=lambda a,b:math.atan2(math.sin(a)+math.sin(b),math.cos(a)+math.cos(b))
    h1=mean(angle(raw[0][-1]-raw[0][-2]),angle(raw[1][1]-raw[1][0])+math.pi)
    h2=mean(angle(raw[1][-1]-raw[1][-2])+math.pi,angle(raw[2][1]-raw[2][0]))
    ss=[np.r_[0.,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))] for p in raw]
    ts=[np.linspace(0,s[-1],181) for s in ss]
    center=[]
    for i,p in enumerate(raw):
        headings=[]
        for j in range(len(p)):
            a=max(0,j-1);b=min(len(p)-1,j+1)
            headings.append(angle(p[b]-p[a])+(math.pi if sign[i]<0 else 0.))
        center.append(p-f*np.column_stack([np.cos(headings),np.sin(headings)]))
    n=sum((len(p)-2)*2 for p in raw)
    initial=np.r_[np.zeros(n),h1,h2,np.ones(6)]
    lower=np.r_[np.full(n,-.8),h1-math.pi/3,h2-math.pi/3,np.full(6,.3)]
    upper=np.r_[np.full(n,.8),h1+math.pi/3,h2+math.pi/3,np.full(6,2.)]
    def curves(x):
        heads=[(entry_heading,x[n]),(x[n],x[n+1]),(x[n+1],exit_heading)]
        out=[];offset=0
        for i,p in enumerate(center):
            p=p.copy();count=(len(p)-2)*2
            if count:p[1:-1]+=x[offset:offset+count].reshape(-1,2)
            offset+=count
            for j,h in [(0,heads[i][0]),(-1,heads[i][1])]:p[j]=raw[i][j]-f*np.array([math.cos(h),math.sin(h)])
            ends=[x[n+2+i*2+j]*sign[i]*np.array([math.cos(h),math.sin(h)]) for j,h in enumerate(heads[i])]
            out.append(CubicSpline(ss[i],p,bc_type=((1,ends[0]),(1,ends[1]))))
        return out
    def evaluate(c,t,i):
        u=c(t,1);v=c(t,2);norm=np.linalg.norm(u,axis=1)
        body=sign[i]*u/np.maximum(norm[:,None],1e-7)
        gps=c(t)+f*body
        k=np.abs(u[:,0]*v[:,1]-u[:,1]*v[:,0])/np.maximum(norm,1e-5)**3
        return gps,k,norm,body
    def residual(x):
        res=[]
        for i,c in enumerate(curves(x)):
            gps,k,norm,_=evaluate(c,ts[i],i)
            res.extend(np.maximum(0.,k/CURVATURE_LIMIT-.94)*100)
            res.extend(np.maximum(0.,.2-norm)*30)
            res.extend(np.maximum(0.,line_distance(gps,raw[i])-.55)*100)
            knot_gps,_,_,_=evaluate(c,ss[i],i)
            res.extend(np.maximum(0.,np.linalg.norm(knot_gps-raw[i],axis=1)-.55)*100)
        res.extend(x[:n]*.01)
        return np.asarray(res)
    solution=least_squares(residual,initial,bounds=(lower,upper),max_nfev=600,ftol=1e-7,xtol=1e-7,gtol=1e-7)
    output=[]
    for i,c in enumerate(curves(solution.x)):
        t=np.unique(np.r_[ss[i],np.linspace(0,ss[i][-1],1201)])
        gps,k,norm,body=evaluate(c,t,i)
        deviation=float(line_distance(gps,raw[i]).max())
        knot_gps,_,_,_=evaluate(c,ss[i],i);shift=float(np.linalg.norm(knot_gps-raw[i],axis=1).max())
        output.append(dict(gps=gps.tolist(),center=c(t).tolist(),headings=np.arctan2(body[:,1],body[:,0]).tolist(),
                           max_curvature=float(k.max()),max_deviation=deviation,max_shift=shift,min_derivative=float(norm.min())))
    return output

def prepare_physical(draft,links,source):
    import hashlib
    from pathlib import Path
    from mgeo_routing import nearest_road
    from home_return_connections import fingerprint
    if (draft.get('kind')!='manual_forward_reverse_maneuver_draft' or draft.get('frame_id')!='map' or
            draft.get('map_sha256')!=fingerprint(links)):
        raise ValueError('Maneuver draft/map mismatch')
    segments=draft.get('segments',[])
    if [s.get('direction') for s in segments]!=['forward','reverse','forward']:raise ValueError('Three signed legs required')
    for s in segments:
        p=np.asarray(s['points'],dtype=float)
        if p.ndim!=2 or p.shape[1]!=2 or len(p)<2 or not np.isfinite(p).all() or np.linalg.norm(np.diff(p,axis=0),axis=1).min()<.15:
            raise ValueError('Invalid maneuver points')
    if any(math.dist(segments[i]['points'][-1],segments[i+1]['points'][0])>1e-6 for i in range(2)):raise ValueError('Disconnected cusp points')
    entry=nearest_road(links,*segments[0]['points'][0]);exit=nearest_road(links,*segments[-1]['points'][-1])
    if max(entry['distance_m'],exit['distance_m'])>.5:raise ValueError('Maneuver join exceeds .5m')
    rows=fit_physical(draft,entry['road_heading'],exit['road_heading']);road={l['idx']:l for l in links}
    def z(m):
        a,b=road[m['link_id']]['points'][m['segment_index']:m['segment_index']+2]
        return a[2]+m['fraction']*(b[2]-a[2])
    z0,z1=z(entry),z(exit);lengths=[sum(math.dist(a,b) for a,b in zip(r['gps'],r['gps'][1:])) for r in rows];total=sum(lengths)
    out=[];offset=0.
    for i,(row,original) in enumerate(zip(rows,segments)):
        if row['max_curvature']>CURVATURE_LIMIT or max(row['max_deviation'],row['max_shift'])>.6 or row['min_derivative']<.1:
            raise ValueError('Physical signed path cannot fit the clicked corridor within limits')
        heights=np.linspace(z0+(z1-z0)*offset/total,z0+(z1-z0)*(offset+lengths[i])/total,len(row['gps']));offset+=lengths[i]
        out.append(dict(direction=original['direction'],gear='R' if i==1 else 'D',
            points=[[a,b,float(h)] for (a,b),h in zip(row['gps'],heights)],
            center_points=[[a,b,float(h)] for (a,b),h in zip(row['center'],heights)],
            body_heading_rad=row['headings'],requested_points=original['points'],
            max_curvature=row['max_curvature'],max_click_deviation_m=row['max_deviation'],
            max_knot_shift_m=row['max_shift'],length_m=lengths[i],stop_after=i<2,
            suggested_speed_kmh=2. if i==1 else 3.))
    return dict(version=1,kind='direction_aware_maneuver_map_preview',frame_id='map',
        executable=True,execution_supported=True,status='physical_geometry_checked',
        geometry_method='bicycle_center_cubic_with_GPS_offset',gps_forward_m=.942,
        map_sha256=fingerprint(links),source_file=str(Path(source).resolve()),
        source_sha256=hashlib.sha256(Path(source).read_bytes()).hexdigest(),source_match=entry,target_match=exit,
        curvature_limit=CURVATURE_LIMIT,max_click_deviation_limit_m=.6,collision_verified=False,segments=out)
