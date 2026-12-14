"""Build a direction-aware map preview. This is not a drivable NavPath."""
import hashlib
import json
import math
from pathlib import Path
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import least_squares
from home_return_connections import fingerprint
from mgeo_routing import nearest_road

STEER_LIMIT=math.radians(36.25)
CURVATURE_LIMIT=math.tan(STEER_LIMIT)/2.7
MAX_DEVIATION=.6

def line_distance(xy,knots):
    a=knots[:-1];v=np.diff(knots,axis=0)
    fraction=np.clip(np.sum((xy[:,None,:]-a)*v,axis=2)/np.sum(v*v,axis=1),0.,1.)
    return np.linalg.norm(xy[:,None,:]-(a+fraction[:,:,None]*v),axis=2).min(axis=1)

def prepare(draft,links,source_path,initial_guess=None):
    if draft.get('kind')!='manual_forward_reverse_maneuver_draft' or draft.get('frame_id')!='map':
        raise ValueError('전진·후진 초안이 아닙니다.')
    if draft.get('map_sha256')!=fingerprint(links):raise ValueError('초안과 현재 지도가 다릅니다.')
    segments=draft.get('segments',[])
    if [s.get('direction') for s in segments]!=['forward','reverse','forward']:
        raise ValueError('전진-후진-전진 세 구간이 필요합니다.')
    requested=[np.asarray(s['points'],dtype=float) for s in segments]
    for p in requested:
        if p.ndim!=2 or p.shape[1]!=2 or len(p)<2 or not np.isfinite(p).all():raise ValueError('구간마다 두 점 이상의 유효한 좌표가 필요합니다.')
        if np.linalg.norm(np.diff(p,axis=0),axis=1).min()<.15:raise ValueError('너무 가까운 중복점이 있습니다.')
    if any(np.linalg.norm(requested[i][-1]-requested[i+1][0])>1e-6 for i in range(2)):
        raise ValueError('기어 전환 구간의 끝점과 시작점이 다릅니다.')
    pts=[p.copy() for p in requested]
    entry=nearest_road(links,*pts[0][0]);exit=nearest_road(links,*pts[2][-1])
    if max(entry['distance_m'],exit['distance_m'])>.5:raise ValueError('진입/합류점이 본선에서 50cm 이상 떨어졌습니다.')
    # Keep the operator's endpoints; the join offsets are explicit metadata.
    # This artifact is a preview, not an edge in the forward-only route graph.
    angle=lambda v:math.atan2(v[1],v[0])
    mean=lambda a,b:math.atan2(math.sin(a)+math.sin(b),math.cos(a)+math.cos(b))
    h1=mean(angle(pts[0][-1]-pts[0][-2]),angle(pts[1][1]-pts[1][0])+math.pi)
    h2=mean(angle(pts[1][-1]-pts[1][-2])+math.pi,angle(pts[2][1]-pts[2][0]))
    stations=[np.r_[0.,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))] for p in pts]
    samples=[np.linspace(0.,s[-1],241) for s in stations]
    count=sum((len(p)-2)*2 for p in pts)
    initial=np.r_[np.zeros(count),h1,h2,np.ones(6)]
    lower=np.r_[np.full(count,-.6),h1-math.pi/3,h2-math.pi/3,np.full(6,.3)]
    upper=np.r_[np.full(count,.6),h1+math.pi/3,h2+math.pi/3,np.full(6,2.)]
    def curves(x):
        result=[];offset=0
        headings=[(entry['road_heading'],x[count]),(x[count]+math.pi,x[count+1]+math.pi),(x[count+1],exit['road_heading'])]
        for i,original in enumerate(pts):
            p=original.copy();n=(len(p)-2)*2
            if n:p[1:-1]+=x[offset:offset+n].reshape(-1,2)
            offset+=n
            ends=[x[count+2+2*i+j]*np.array([math.cos(h),math.sin(h)]) for j,h in enumerate(headings[i])]
            result.append((p,CubicSpline(stations[i],p,bc_type=((1,ends[0]),(1,ends[1])))))
        return result
    def residual(x):
        result=[];fitted=curves(x)
        for i,(p,c) in enumerate(fitted):
            u=c(samples[i],1);v=c(samples[i],2);speed=np.linalg.norm(u,axis=1)
            k=np.abs(u[:,0]*v[:,1]-u[:,1]*v[:,0])/np.maximum(speed,1e-5)**3
            result.extend(np.maximum(0.,k/CURVATURE_LIMIT-.90)*100)
            result.extend(np.maximum(0.,.2-speed)*20)
            result.extend(np.maximum(0.,line_distance(c(samples[i]),requested[i])-.55)*100)
            result.extend(np.maximum(0.,np.linalg.norm(p-requested[i],axis=1)-.55)*100)
        result.extend(x[:count]*.015)
        return np.asarray(result)
    if initial_guess is None:
        fit=least_squares(residual,initial,bounds=(lower,upper),max_nfev=400,ftol=1e-7,xtol=1e-7,gtol=1e-7)
        parameters=fit.x
    else:
        parameters=np.asarray(initial_guess,dtype=float)
        if parameters.shape!=initial.shape or not np.isfinite(parameters).all() or np.any(parameters<lower) or np.any(parameters>upper):
            raise ValueError('곡선 계수 초안이 현재 구간과 맞지 않습니다.')
    # Every result, including a resumed fit, passes the same dense checks below.
    road_by_id={r['idx']:r for r in links}
    def height(match):
        a,b=road_by_id[match['link_id']]['points'][match['segment_index']:match['segment_index']+2]
        return a[2]+match['fraction']*(b[2]-a[2])
    z0,z1=height(entry),height(exit);total=sum(s[-1] for s in stations);offset=0.;prepared=[]
    for i,(knots,c) in enumerate(curves(parameters)):
        t=np.unique(np.r_[stations[i],np.linspace(0.,stations[i][-1],max(1001,math.ceil(stations[i][-1]/.04)+1))])
        xy=c(t);u=c(t,1);v=c(t,2);speed=np.linalg.norm(u,axis=1)
        k=np.abs(u[:,0]*v[:,1]-u[:,1]*v[:,0])/np.maximum(speed,1e-9)**3
        deviation=float(line_distance(xy,requested[i]).max());shift=float(np.linalg.norm(knots-requested[i],axis=1).max())
        if speed.min()<.1 or k.max()>CURVATURE_LIMIT or max(deviation,shift)>MAX_DEVIATION+1e-6:
            raise ValueError(f'구간{i+1} 곡선 검증 실패: 곡률{k.max():.3f}/{CURVATURE_LIMIT:.3f}, 클릭선 차이{max(deviation,shift):.3f}m')
        sign=-1 if i==1 else 1
        body=np.arctan2(sign*u[:,1],sign*u[:,0])
        z=z0+(z1-z0)*(offset+t)/total;offset+=stations[i][-1]
        prepared.append(dict(direction=segments[i]['direction'],gear='R' if i==1 else 'D',
            points=np.column_stack([xy,z]).tolist(),body_heading_rad=body.tolist(),
            requested_points=requested[i].tolist(),fitted_knots=knots.tolist(),
            length_m=float(np.linalg.norm(np.diff(xy,axis=0),axis=1).sum()),
            max_curvature=float(k.max()),max_click_deviation_m=deviation,max_knot_shift_m=shift,
            stop_after=i<2,suggested_speed_kmh=2. if i==1 else 3.))
    for a,b in zip(prepared,prepared[1:]):
        heading=math.atan2(math.sin(a['body_heading_rad'][-1]-b['body_heading_rad'][0]),math.cos(a['body_heading_rad'][-1]-b['body_heading_rad'][0]))
        if math.dist(a['points'][-1],b['points'][0])>1e-6 or abs(heading)>1e-6:raise ValueError('기어 전환점의 위치/차체 방향이 불연속입니다.')
    return dict(version=1,kind='direction_aware_maneuver_map_preview',frame_id='map',
        executable=False,execution_supported=False,status='geometry_checked_controller_not_implemented',
        map_sha256=fingerprint(links),source_file=str(Path(source_path).resolve()),
        source_sha256=hashlib.sha256(Path(source_path).read_bytes()).hexdigest(),
        source_match=entry,target_match=exit,curvature_limit=CURVATURE_LIMIT,max_click_deviation_limit_m=MAX_DEVIATION,
        collision_verified=False,fit_parameters=parameters.tolist(),segments=prepared)

def load_preview(path,links):
    path=Path(path)
    if not path.exists():return None
    result=json.loads(path.read_text())
    if result.get('kind')!='direction_aware_maneuver_map_preview' or result.get('frame_id')!='map':raise ValueError('기동 경로 형식이 다릅니다.')
    if result.get('map_sha256')!=fingerprint(links):raise ValueError('기동 경로와 지도가 다릅니다.')
    if hashlib.sha256(Path(result['source_file']).read_bytes()).hexdigest()!=result.get('source_sha256'):raise ValueError('수동 초안이 바뀌었습니다. 곡선을 다시 생성하세요.')
    if [s['direction'] for s in result['segments']]!=['forward','reverse','forward']:raise ValueError('기동 방향 순서가 다릅니다.')
    for segment in result['segments']:
        if segment['max_curvature']>CURVATURE_LIMIT or not all(len(p)==3 and all(math.isfinite(v) for v in p) for p in segment['points']):
            raise ValueError('기동 경로 좌표/곡률 오류')
    return result
