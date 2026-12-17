#!/usr/bin/env python3
"""가상 흰선/앞바퀴 회전 전환과 두 교차로 저속 추종을 모형으로 확인한다. 실노면 검증은 아니다."""
import json
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'map_tools'))
from mgeo_routing import load_links,Router,nearest_road
from left_lattice import Reference
from map_speed_zones import MapSpeedZones
from simulate_campus_curves import simulate,Profile


def main():
    m=ROOT/'map_data/chungbuk_uni';links=load_links(m);roads={r['idx']:r for r in links};router=Router(links)
    out=ROOT/'validation/return_feature/front_axle_gate';out.mkdir(parents=True,exist_ok=True)
    for area,inroad,outroad in [('business','LINK69','LINK104__business_1'),('practice','LINK106','LINK49__practice_1')]:
        ref=Reference(roads[inroad]['points']);start,_=ref.at(max(0,ref.length-40.))
        dest=roads[outroad];route=router.plan(start[:2],nearest_road([dest],*dest['points'][-1][:2]))
        profile=MapSpeedZones(m).bind(route['points'])
        result=simulate(route['points'],Profile(area+'_front_axle_gate',speed_kmh=20.),max_seconds=160.,zone_profile=profile,trace_stride=1)
        begin,end,_,_=profile.intervals[0];tr=[p for p in result['trace'] if begin<=p['station']<=end]
        result['turn_peak_actual_kmh']=max(p['speed']*3.6 for p in tr)
        result['gate_passed_count']=max(p['passed_front_gates'] for p in result['trace'])
        line_s=profile.gates[0][2];near=[p for p in result['trace'] if line_s-2<=p['station']<=line_s+2]
        result['line_crossing_min_actual_kmh']=min(p['speed']*3.6 for p in near)
        result['physical_paint_and_axle_geometry_verified']=False
        (out/(area+'_model.json')).write_text(json.dumps(result,ensure_ascii=False,indent=2))
        print(area,{k:v for k,v in result.items() if k not in ('trace','final_pose')},flush=True)

if __name__=='__main__':main()
