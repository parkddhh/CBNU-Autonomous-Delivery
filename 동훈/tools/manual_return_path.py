"""수동으로 지정한 공통 복귀점들을 보존하여 곡선화하고 검증/설치한다."""
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import tempfile
import os
import numpy as np
from scipy.interpolate import CubicSpline
from mgeo_routing import nearest_road,length
from home_return_connections import fingerprint,validate_connections


def atomic_json(path,data):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    payload=(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n').encode()
    with tempfile.NamedTemporaryFile(dir=path.parent,delete=False) as f:
        temporary=Path(f.name);f.write(payload);f.flush();os.fsync(f.fileno())
    try:temporary.replace(path)
    finally:
        if temporary.exists():temporary.unlink()


def load_target(path,entry_file):
    data=json.loads(Path(path).read_text());s=data.get('start',{})
    if (not data.get('initial_position_saved') or s.get('frame_id')!='map' or
            not all(isinstance(s.get(k),(int,float)) and math.isfinite(s[k]) for k in ('x','y'))):
        raise ValueError('기존 자율주행 출발 위치가 저장되지 않았습니다.')
    entry=json.loads(Path(entry_file).read_text())
    if math.dist((s['x'],s['y']),(entry['start']['x'],entry['start']['y']))>2.:
        raise ValueError('이 출발 위치의 높이 기준이 없습니다. 기존 초기 진입 영역에서 출발한 저장 위치를 사용하세요.')
    return dict(s,z=entry['points'][0][2])


def make_draft(waypoints,target,links,map_dir):
    if len(waypoints)<3:raise ValueError('도로 합류점, 중간 경로점, 초기 위치를 포함해3점 이상 지정하세요.')
    xy=np.asarray(waypoints,dtype=float)
    if xy.ndim!=2 or xy.shape[1]!=2 or not np.isfinite(xy).all():raise ValueError('클릭 좌표가 유효하지 않습니다.')
    incoming=[r for r in links if r['idx'] in ('LINK87','LINK87__return_south') and not r.get('lazy_init')]
    if not incoming:raise ValueError('공통 복귀의 남하 진입 도로가 없습니다.')
    match=nearest_road(incoming,*xy[0])
    if match['distance_m']>3.:raise ValueError('첫 점은 초록색 남하 복귀 도로 위에 지정하세요.')
    xy[0]=[match['x'],match['y']]
    if math.dist(xy[-1],(target['x'],target['y']))>.35:
        raise ValueError('[초기 위치를 끝점으로 추가] 버튼으로 마지막 점을 고정하세요.')
    xy[-1]=[target['x'],target['y']]
    if np.min(np.linalg.norm(np.diff(xy,axis=0),axis=1))<.15:
        raise ValueError('서로15cm 이내인 점은 합치거나 마지막 점 취소로 지워주세요.')
    heading=math.atan2(*(xy[1]-xy[0])[::-1])
    error=abs(math.atan2(math.sin(heading-match['road_heading']),math.cos(heading-match['road_heading'])))
    if error>math.radians(65):raise ValueError('첫 점 다음은 초록 도로 화살표 진행 방향 앞쪽에 찍으세요.')
    return dict(version=1,kind='manual_common_return_draft',frame_id='map',map_dir=str(Path(map_dir).resolve()),
                map_sha256=fingerprint(links),target=target,source_match=match,waypoints=xy.tolist(),
                saved_at=datetime.now().isoformat())


def prepare(raw,links,run_model=False):
    if raw.get('map_sha256')!=fingerprint(links):raise ValueError('초안을 만든 지도와 현재 지도가 다릅니다.')
    vertices=np.asarray(raw['waypoints'],dtype=float);steps=np.linalg.norm(np.diff(vertices,axis=0),axis=1)
    station=np.r_[0.,np.cumsum(steps)]
    if len(vertices)<3 or np.min(steps)<.15 or not 1.<station[-1]<=300.:raise ValueError('클릭 경로 길이/점 간격이 유효하지 않습니다.')
    theta=raw['source_match']['road_heading'];start=np.array([math.cos(theta),math.sin(theta)])
    finish=(vertices[-1]-vertices[-2])/steps[-1]
    spline=CubicSpline(station,vertices,axis=0,bc_type=((1,start),(1,finish)))
    sample=np.unique(np.r_[station,np.linspace(0,station[-1],math.ceil(station[-1]/.08)+1)])
    xy=spline(sample);d1=spline(sample,1);d2=spline(sample,2);speeds=np.linalg.norm(d1,axis=1)
    if speeds.min()<.1:raise ValueError('곡선이 되돌아가거나 멈추는 꺾임이 있습니다. 클릭점을 완만하게 다시 지정하세요.')
    k=np.abs(d1[:,0]*d2[:,1]-d1[:,1]*d2[:,0])/speeds**3
    peak=float(k.max());limit=math.tan(.45)/2.7
    if peak>limit:
        at=xy[int(k.argmax())]
        raise ValueError(f'급한 꺾임 x={at[0]:.2f}, y={at[1]:.2f}: 곡률{peak:.3f}>{limit:.3f}. 회전 반경을 넓혀 점을 다시 찍으세요.')
    # 각 곡선 조각이 사용자가 지정한 해당 선분에서35cm 이상 벗어나는 것도 금지한다.
    segment=np.clip(np.searchsorted(station,sample,side='right')-1,0,len(vertices)-2)
    a=vertices[segment];v=vertices[segment+1]-a
    f=np.clip(np.sum((xy-a)*v,axis=1)/np.sum(v*v,axis=1),0.,1.)
    deviation=float(np.linalg.norm(xy-(a+f[:,None]*v),axis=1).max())
    if deviation>.35:raise ValueError(f'클릭 선에서{deviation:.2f}m 벗어납니다. 회전 구간에 실제 도로를 따라 점을 추가하세요.')
    active={r['idx']:r for r in links if not r.get('lazy_init')};m=raw['source_match'];road=active[m['link_id']]
    i,t=m['segment_index'],m['fraction'];p,q=road['points'][i:i+2];z0=p[2]+t*(q[2]-p[2])
    z=z0+(raw['target']['z']-z0)*sample/station[-1]
    points=[[float(x),float(y),float(h)] for (x,y),h in zip(xy,z)]
    points[0]=[m['x'],m['y'],z0];points[-1]=[raw['target']['x'],raw['target']['y'],raw['target']['z']]
    connection=dict(id='RETURN_HOME_MANUAL',source_match=m,points=points,length_m=length(points),
                    max_curvature=peak,speed_limit_kmh=5.,geometry=dict(method='user_knots_clamped_cubic',max_deviation_m=deviation))
    record=dict(version=1,kind='return_home_connections',manual=True,frame_id='map',map_sha256=fingerprint(links),
                target_xy=points[-1][:2],connections=[connection],waypoints=raw['waypoints'],
                status='manual_geometry_checked_not_MORAI_validated',model_check=dict(passed=False))
    validate_connections(record,links,require_model=False)
    if run_model:
        import sys
        sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'map_tools'))
        from simulate_campus_curves import simulate,Profile
        from map_speed_zones import RouteSpeedProfile
        from left_lattice import Reference
        ref=Reference(points);speed_profile=RouteSpeedProfile(ref,[(0.,ref.length,5./3.6,10.)])
        result=simulate(points,Profile('manual_common_return',speed_kmh=5.),max_seconds=max(120.,length(points)/.5+60.),
                        zone_profile=speed_profile,trace_stride=60)
        result.pop('trace',None);record['model_check']=result
        if not result['passed']:raise ValueError('기존 PP/PID/Lattice 모형 추종 실패: '+str(result.get('failure')))
    return record


def install(raw,map_dir,routes):
    from mgeo_routing import load_links
    routes=Path(routes);links=load_links(map_dir);record=prepare(raw,links,run_model=True)
    names=('common_return.json','common_return_prepared.json','return_connections.json')
    paths=[routes/n for n in names];previous={p:p.read_bytes() if p.exists() else None for p in paths}
    backup=routes.parent/'backups'/('manual_return_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    backup.mkdir(parents=True)
    for p,content in previous.items():
        if content is not None:(backup/p.name).write_bytes(content)
    try:
        atomic_json(paths[0],raw)
        record['manual_source_file']=str(paths[0].resolve())
        record['manual_source_sha256']=hashlib.sha256(paths[0].read_bytes()).hexdigest()
        validate_connections(record,links)
        atomic_json(paths[1],record);atomic_json(paths[2],record)
    except Exception:
        # 파일 묶음 갱신 중 실패하면 직전 설치 상태를 복원한다. 실패한 새 파일은 활성화하지 않는다.
        for p,content in previous.items():
            if content is None:
                if p.exists():p.unlink()
            else:p.write_bytes(content)
        raise
    return record
