#!/usr/bin/env python3
"""225 complete model drives, including real canonical arrival poses for restarts.

No Unity terrain/collision model is present. Successful results are explicitly
model-only. Never rotate/teleport a stopped arrival to match its next route.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor,as_completed
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import time

from simulate_campus_curves import simulate,Profile
from mgeo_routing import Router,load_links,nearest_road
from common_entry_routing import EntryRouter

ROOT=Path(__file__).resolve().parents[1]
MAP=Path('/home/a/morai_ws/maps/chungbuk_uni')


def execute_case(case,output):
    started=time.monotonic()
    points=case.pop('points')
    result=simulate(points,Profile('standstill_canonical_arrival'),
                    max_seconds=max(300.,case['length_m']/0.6+120.),
                    initial_state=case['start_pose'],trace_stride=60)
    trace=result.pop('trace')
    path=Path(output)/'traces'/(case['case_id']+'.json.gz')
    with gzip.open(path,'wt',encoding='utf-8') as stream:
        json.dump(dict(points=points,trace=trace),stream)
    return dict(case,**result,wall_seconds=round(time.monotonic()-started,2),trace_file=str(path))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workers',type=int,default=min(8,os.cpu_count() or 1))
    parser.add_argument('--output',type=Path,default=ROOT/'validation/matrix225')
    parser.add_argument('--resume',action='store_true')
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True);(args.output/'traces').mkdir(exist_ok=True)
    files=[Path(__file__),ROOT/'tools/simulate_campus_curves.py',
           Path('/home/a/morai_ws/tools/goal_control.py'),Path('/home/a/morai_ws/tools/left_lattice.py'),
           ROOT/'tools/mgeo_routing.py',ROOT/'routes/junction_connections.json',
           ROOT/'routes/common_entry_prepared.json',ROOT/'recordings/saved_places.json']
    hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    signature=hashlib.sha256(json.dumps(hashes,sort_keys=True).encode()).hexdigest()
    summary_path=args.output/'summary.json'
    results=[]
    if args.resume and summary_path.exists():
        old=json.loads(summary_path.read_text())
        if old['signature']!=signature:parser.error('Source/input changes invalidate this checkpoint; use a fresh output folder')
        results=old['results']
    known={r['case_id']:r for r in results}
    links=load_links(MAP);router=Router(links)
    places=json.loads((ROOT/'recordings/saved_places.json').read_text())['places']
    goals=[nearest_road(links,p['x'],p['y']) for p in places]
    entry=EntryRouter(router,ROOT/'routes/common_entry_prepared.json',MAP)
    initial=entry.entry['start'];yaw=math.radians(initial['heading_deg'])
    initial_pose=dict(x=initial['x']-.942*math.cos(yaw),y=initial['y']-.942*math.sin(yaw),
                      yaw=yaw,speed=0.,wheel=0.,pedal=0.,brake=1.)
    started=time.monotonic()
    def save():
        result=dict(signature=signature,source_sha256=hashes,total=225,completed=len(results),
                    passed=sum(r['passed'] for r in results),failed=sum(not r['passed'] for r in results),
                    initial_completed=sum(r['source_index']==-1 for r in results),
                    pair_completed=sum(r['source_index']!=-1 for r in results),
                    complete=len(results)==225,control_hz=60,planner_hz=10,cross_track_limit_m=.7,
                    model='uncalibrated bicycle + lagged pedals/steering; 0.942m forward GPS',
                    source_pose_policy='Actual model arrival from initial->source; no pose/heading teleport',
                    live_morai_validated=False,surface_and_collision_mesh_validated=False,
                    results=sorted(results,key=lambda r:r['case_id']))
        temporary=summary_path.with_suffix('.tmp');temporary.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n');temporary.replace(summary_path)
    def case(source_index,target_index,pose):
        name='initial' if source_index==-1 else places[source_index]['name']
        case_id=f'{source_index+1:02d}_{target_index+1:02d}'
        if source_index==-1:
            route=entry.plan((initial['x'],initial['y']),goals[target_index],heading_deg=initial['heading_deg'],speed_mps=0.)
        else:
            route=router.plan((pose['gps_x'],pose['gps_y']),goals[target_index])
        return dict(case_id=case_id,source_index=source_index,target_index=target_index,
                    source=name,target=places[target_index]['name'],start_pose=pose,
                    length_m=route['length_m'],link_ids=route['link_ids'],points=route['points'],
                    contains_unverified_south_return=any(k.startswith('CAMPUS_RETURN_south') for k in route['link_ids']))
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        for stage in ('initial','pairs'):
            tasks=[]
            if stage=='initial':
                tasks=[case(-1,j,initial_pose) for j in range(15)]
            else:
                for i in range(15):
                    arrival=known.get(f'00_{i+1:02d}')
                    if not arrival or not arrival['passed']:
                        for j in range(15):
                            if i==j:continue
                            key=f'{i+1:02d}_{j+1:02d}'
                            if key not in known:
                                r=dict(case_id=key,source_index=i,target_index=j,source=places[i]['name'],
                                       target=places[j]['name'],passed=False,failure='Source arrival not established; not simulated')
                                results.append(r);known[key]=r
                        continue
                    for j in range(15):
                        if i!=j:tasks.append(case(i,j,arrival['final_pose']))
            futures={pool.submit(execute_case,c,args.output):c['case_id'] for c in tasks if c['case_id'] not in known}
            for future in as_completed(futures):
                r=future.result();results.append(r);known[r['case_id']]=r;save()
                print(f'{len(results):03d}/225 {r["source"]} -> {r["target"]}: '
                      f'{"PASS" if r["passed"] else "FAIL"} {r.get("failure") or ""} '
                      f'error={r.get("peak_error_m",0):.3f}m',flush=True)
            save()
    assert len(results)==225
    print(f'SAVED {summary_path}; wall={time.monotonic()-started:.1f}s',flush=True)
    return 0 if all(r['passed'] for r in results) else 1


if __name__=='__main__':raise SystemExit(main())
