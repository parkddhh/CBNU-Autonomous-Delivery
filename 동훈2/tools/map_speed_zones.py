"""지도 링크의 제한 속도를 실제 Global Path 구간에 연결한다. 기존 제어/회피 수학은 유지한다."""
import math
import json
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from mgeo_routing import load_links
from left_lattice import MIN_TURN_SPEED_MPS, Reference, angle


def manual_right_turn_zones(connection):
    """Limit only sustained right bends on the validated manual tail.

    A metre on either side suppresses click/sample noise. Negative curvature
    beyond .03/m marks the right-turn portion; normal PP curve limits remain
    responsible for all other bends. No fixed 15m low-speed approach plateau.
    """
    ref=Reference(connection['points'])
    stations=np.linspace(0.,ref.length,max(2,math.ceil(ref.length/.25)+1))
    turning=[]
    for s in stations:
        lo=max(0.,s-1.);hi=min(ref.length,s+1.)
        k=angle(ref.at(hi)[1]-ref.at(lo)[1])/max(hi-lo,1e-6)
        turning.append(k<=-.03)
    begin=None;zones=[]
    for i,valid in enumerate(turning+[False]):
        if valid and begin is None:begin=i
        elif not valid and begin is not None:
            start,end=stations[begin],stations[i-1]
            if end-start>=2.:
                start=max(0.,start-.5);end=min(ref.length,end+.5)
                n=max(1,math.ceil((end-start)/.25))
                zones.append(dict(idx=connection['id']+'_right_'+str(len(zones)),
                                  points=[list(ref.at(start+(end-start)*j/n)[0]) for j in range(n+1)],
                                  speed_limit_kmh=7.,slow_approach_m=0.))
            begin=None
    return zones


def recorded_slow_zones(map_dir, roads):
    path=Path(map_dir)/'recorded_slow_zones.json'
    if not path.exists():
        return []
    links={road['idx']:road for road in roads if not road.get('lazy_init')}
    zones=[]
    for zone in json.loads(path.read_text()):
        ref=Reference(links[zone['link_id']]['points'])
        x,y=zone['xy']
        station,_,_,distance=ref.project(x,y,None)
        if distance>.35:
            raise ValueError(f"Slow zone {zone['link_id']} does not match its road")
        begin=max(0.,station-zone['before_m'])
        end=min(ref.length,station+zone['after_m'])
        count=max(1,math.ceil((end-begin)/.25))
        match_distance=zone.get('match_distance_m',.35)
        if not math.isfinite(match_distance) or not .35<=match_distance<=.6:
            raise ValueError(f"Invalid matching distance for slow zone {zone['link_id']}")
        zones.append(dict(points=[list(ref.at(begin+(end-begin)*i/count)[0])
                                  for i in range(count+1)],
                          speed_limit_kmh=zone['speed_limit_kmh'],
                          slow_approach_m=zone['slow_approach_m'],match_distance_m=match_distance))
    return zones


class MapSpeedZones:
    def __init__(self,map_dir,return_file=None,entry_file=None,entry_limit_kmh=None):
        self.zones=[]
        roads=load_links(map_dir)
        slow_zones=recorded_slow_zones(map_dir,roads)
        if return_file is not None:
            path=Path(return_file)
            if path.exists():
                from home_return_connections import validate_connections
                record=validate_connections(json.loads(path.read_text()),roads)
                if record.get('manual'):
                    roads=roads+[zone for c in record['connections'] for zone in manual_right_turn_zones(c)]
        if entry_limit_kmh is not None:
            entry=json.loads(Path(entry_file).read_text())
            roads=roads+[dict(points=entry['points'],speed_limit_kmh=entry_limit_kmh)]
        for road in roads+slow_zones:
            limit=road.get('speed_limit_kmh')
            if road.get('lazy_init') or limit is None:continue
            if not isinstance(limit,(int,float)) or not math.isfinite(limit) or limit<=0:
                raise ValueError('지도 제한 속도가 유효하지 않습니다.')
            ref=Reference(road['points'])
            gate=road.get('front_axle_gate')
            limit_mps=max(limit/3.6,MIN_TURN_SPEED_MPS) if gate is not None else limit/3.6
            self.zones.append((cKDTree(ref.xy),ref,limit_mps,float(road.get('slow_approach_m',0.)),gate,
                               road.get('match_distance_m',.35)))

    def bind(self,points):
        ref=Reference(points);intervals=[];gates=[]
        for tree,zone,limit,approach,gate,match_distance in self.zones:
            distances,indices=tree.query(ref.xy)
            route_heading=np.r_[ref.segment_heading,ref.segment_heading[-1]]
            zone_heading=np.r_[zone.segment_heading,zone.segment_heading[-1]][indices]
            angle=np.arctan2(np.sin(route_heading-zone_heading),np.cos(route_heading-zone_heading))
            mask=(distances<=match_distance)&(np.abs(angle)<=math.radians(30.))
            begin=None
            for i,valid in enumerate(np.r_[mask,False]):
                if valid and begin is None:begin=i
                elif not valid and begin is not None:
                    end=i-1
                    # 교차하는 다른 차로가 한 점만 닿은 경우에는 제한을 적용하지 않는다.
                    if ref.s[end]-ref.s[begin]>=2.:
                        intervals.append((ref.s[begin],ref.s[end],limit,approach))
                        if gate is not None:
                            theta=math.atan2(gate['tangent'][1],gate['tangent'][0])
                            line_s=ref.project(*gate['point'],theta)[0]
                            gates.append((ref.s[begin],ref.s[end],line_s,gate))
                    begin=None
        return RouteSpeedProfile(ref,intervals,gates)


class RouteSpeedProfile:
    def __init__(self,ref,intervals,gates=None):
        self.ref,self.intervals=ref,intervals
        self.gates=gates or []

    def limit(self,x,y,yaw,speed,hint=None):
        if not self.intervals:return None
        s=self.ref.project(x,y,yaw,hint)[0];caps=[]
        for begin,end,limit,approach in self.intervals:
            if s>end+1.:continue
            # 기존 편안한 감속.6m/s²와 반응.7초를 사용해 지정 속도에 도달하도록 한다.
            available=max(0.,begin-s-approach-max(0.,speed)*.7-1.)
            caps.append(math.sqrt(limit*limit+2*.6*available))
        return min(caps) if caps else None
