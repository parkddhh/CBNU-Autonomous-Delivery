#!/usr/bin/env python3
"""Closed-loop regression of the actual lattice/PP/PID; no MORAI or ROS sockets.

The bicycle/pedal plant is an uncalibrated sensitivity model. It cannot model
Unity terrain, kerbs, collision meshes, or prove that synthetic roads are paved.
"""
import argparse
from dataclasses import asdict, dataclass
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
from mgeo_routing import Router, length
sys.path.append('/home/a/morai_ws/tools')
from left_lattice import Config, LeftLattice, Reference, angle
from goal_control import DriveConfig, GoalControl


@dataclass
class Profile:
    name: str
    speed_kmh: float = 5.
    lateral_m: float = 0.
    heading_deg: float = 0.
    gps_forward_m: float = .942
    actuator_lag_s: float = .15


PROFILES = [Profile('nominal'), Profile('left_error', lateral_m=.4, heading_deg=4.),
            Profile('right_error_slow', speed_kmh=3., lateral_m=-.4, heading_deg=-4.)]


def slice_reference(points, start, end):
    ref = Reference(points)
    start, end = max(0., start), min(ref.length, end)
    count = max(1, math.ceil((end-start)/.25))
    return [list(ref.at(start+(end-start)*i/count)[0]) for i in range(count+1)]


def case_route(links, turn):
    before = [r for r in links if r['to_node_idx']==turn['from_node_idx'] and r['idx']!=turn['idx']]
    after = [r for r in links if r['from_node_idx']==turn['to_node_idx'] and r['idx']!=turn['idx']]
    if not before or not after:
        raise ValueError('Connection lacks approach/departure road: '+turn['idx'])
    # Prefer retained original roads over another generated turning connector.
    before.sort(key=lambda r:(bool(r.get('custom_connection')),r['idx']))
    after.sort(key=lambda r:(bool(r.get('custom_connection')),r['idx']))
    a, b = before[0], after[0]
    prefix = slice_reference(a['points'], max(0.,length(a['points'])-20.), length(a['points']))
    suffix = slice_reference(b['points'], 0., min(20.,length(b['points'])))
    points = prefix+turn['points'][1:]+suffix[1:]
    return points, [a['idx'],turn['idx'],b['idx']], (length(prefix),length(prefix)+length(turn['points']))


def simulate(points, profile, max_seconds=180., initial_state=None, trace_stride=6,zone_profile=None):
    """60 Hz control, 10 Hz planner, finite steering/pedal response, front GPS."""
    cfg = DriveConfig(max_speed=profile.speed_kmh/3.6,max_steer=math.radians(36.25),
                      max_cross_track=5.5,arrive_radius=1.2)
    planner = LeftLattice(points,Config(cruise_mps=cfg.max_speed,avoid_mps=min(cfg.max_speed,3/3.6),
                                      max_curvature=math.tan(cfg.max_steer)/cfg.wheelbase))
    control = GoalControl(points,cfg)
    from front_axle_turn_gate import FrontAxleTurnGates
    turn_gates=FrontAxleTurnGates(zone_profile.ref,zone_profile.gates) if zone_profile is not None else None
    (gx,gy,_),heading = control.ref.at(0.)
    yaw = heading+math.radians(profile.heading_deg)
    gx-=math.sin(heading)*profile.lateral_m
    gy+=math.cos(heading)*profile.lateral_m
    x,y = gx-profile.gps_forward_m*math.cos(yaw),gy-profile.gps_forward_m*math.sin(yaw)
    speed=cfg.max_speed;wheel=pedal=brake=0.;dt=1/60
    if initial_state is not None:
        x,y,yaw=initial_state['x'],initial_state['y'],initial_state['yaw']
        speed=initial_state.get('speed',0.);wheel=initial_state.get('wheel',0.)
        pedal=initial_state.get('pedal',0.);brake=initial_state.get('brake',1.)
    peak_error=peak_steer=peak_lat_accel=0.;stopped_since=None;trace=[]
    last_progress=0.;progress_time=0.;failure=None
    for tick in range(math.ceil(max_seconds/dt)):
        now=tick*dt
        gx,gy=x+profile.gps_forward_m*math.cos(yaw),y+profile.gps_forward_m*math.sin(yaw)
        if tick%6==0:
            plan=planner.plan(gx,gy,yaw,speed,[])
        if plan.stop:
            result=control.stop_for_planner(gx,gy,yaw,speed,plan.reason)
        else:
            cap=zone_profile.limit(gx,gy,yaw,speed,control.progress) if zone_profile is not None else None
            limit=min(plan.speed_mps,cap) if cap is not None else plan.speed_mps
            tracking=plan.points
            if turn_gates is not None and plan.state=='FOLLOW' and abs(plan.offset)<.01:
                tracking,gate_info=turn_gates.apply(gx,gy,yaw,tracking,control.progress)
            result=control.update(gx,gy,yaw,speed,dt,local_points=tracking,speed_limit=limit)
        station,_,_,distance=control.ref.project(gx,gy,yaw,control.progress)
        peak_error=max(peak_error,distance)
        peak_steer=max(peak_steer,abs(wheel))
        peak_lat_accel=max(peak_lat_accel,speed*speed*abs(math.tan(wheel))/cfg.wheelbase)
        if tick%trace_stride==0:
            trace.append(dict(t=round(now,3),x=x,y=y,gps_x=gx,gps_y=gy,yaw=yaw,
                              speed=speed,station=station,error=distance,wheel=wheel,
                              state=result['state'],reason=result['reason'],planner=plan.state,
                              accel=result['accel'],brake=result['brake'],target_speed=result['target_speed'],
                              passed_front_gates=len(turn_gates.passed) if turn_gates is not None else 0))
        if result['state']=='ARRIVED':
            break
        if result['state'] not in ('DRIVING','STOPPING') and plan.reason!='End of global path':
            failure=result['state']+': '+result['reason'];break
        if distance>.7:
            failure=f'Cross-track distance exceeds 0.7 m: {distance:.3f}';break
        if station>last_progress+.2:
            last_progress,progress_time=station,now
        if now-progress_time>8. and control.ref.length-station>1.2:
            failure='No progress for 8 seconds';break
        response=1. if profile.actuator_lag_s<=0 else 1-math.exp(-dt/profile.actuator_lag_s)
        desired_wheel=wheel+response*(result['steer']-wheel)
        wheel+=max(-.5*dt,min(.5*dt,desired_wheel-wheel))
        pedal+=response*(result['accel']-pedal);brake+=response*(result['brake']-brake)
        speed=max(0.,speed+dt*(3*pedal-6*brake-.12*speed))
        yaw=angle(yaw+dt*speed/cfg.wheelbase*math.tan(wheel))
        x+=dt*speed*math.cos(yaw);y+=dt*speed*math.sin(yaw)
    else:
        failure='Simulation timed out before arrival'
    return dict(profile=asdict(profile),passed=failure is None,failure=failure,
                final_pose=dict(x=x,y=y,yaw=yaw,speed=speed,wheel=wheel,pedal=pedal,brake=brake,
                                gps_x=gx,gps_y=gy),
                elapsed_s=round(now,2),peak_error_m=peak_error,peak_wheel_deg=math.degrees(peak_steer),
                peak_lateral_acceleration_mps2=peak_lat_accel,final_state=result['state'],
                final_goal_distance_m=math.dist((gx,gy),points[-1][:2]),trace=trace)


def native_audit(links, turn):
    """Diagnostic only: unforced MGeo widths are not verified road boundaries."""
    native=[r for r in links if not r.get('custom_connection')]
    router=Router(native)
    try:
        keys=router.node_route(turn['from_node_idx'],turn['to_node_idx'])
        path=list(router.links[keys[0]]['points'])
        for key in keys[1:]:router.append_connected(path,router.links[key]['points'])
        native_route=dict(link_ids=keys,length_m=length(path))
    except ValueError:
        native_route=None
    # Fast distance to the original segment union; no synthetic lane widths.
    a=[];b=[]
    for road in native:
        for first,last in zip(road['points'],road['points'][1:]):
            a.append(first[:2]);b.append(last[:2])
    a,b=np.array(a),np.array(b);v=b-a;den=np.maximum((v*v).sum(axis=1),1e-12)
    distances=[]
    for p in turn['points'][::max(1,len(turn['points'])//200)]:
        delta=np.array(p[:2])-a;t=np.clip((delta*v).sum(axis=1)/den,0,1)
        distances.append(float(np.sqrt(((delta-t[:,None]*v)**2).sum(axis=1)).min()))
    return dict(native_route=native_route,max_distance_to_native_centerline_m=max(distances),
                surface_validated=False,note='Centerline proximity does not prove pavement or vehicle clearance')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--overlay',type=Path,default=ROOT/'routes/junction_connections.json')
    parser.add_argument('--output',type=Path,default=ROOT/'validation/curve_simulation.json')
    parser.add_argument('--curves',nargs='*')
    parser.add_argument('--profiles',nargs='*',choices=[p.name for p in PROFILES])
    parser.add_argument('--replacements-from',type=Path,help='Also drive native replacements of removed curves in this overlay')
    args=parser.parse_args()
    raw=args.overlay.read_bytes();overlay=json.loads(raw);links=overlay['links']
    curves=[r for r in links if r.get('custom_connection') and not r.get('lazy_init')]
    router=Router(links)
    for junction in overlay.get('junctions',[]):
        for turn in junction.get('retained_native_turns',[]):
            keys=turn['link_ids'];points=list(router.links[keys[0]]['points'])
            for key in keys[1:]:router.append_connected(points,router.links[key]['points'])
            curves.append(dict(turn,idx='NATIVE_'+junction['name']+'_'+turn['incoming_road']+'_'+turn['outgoing_road'],
                               points=points,native_link_ids=keys))
    if args.replacements_from:
        pairs={(r['from_node_idx'],r['to_node_idx']) for r in curves}
        router=Router([r for r in links if not r.get('junction') and not r.get('campus_return')])
        for old in json.loads(args.replacements_from.read_text())['links']:
            if not old.get('junction') or (old['from_node_idx'],old['to_node_idx']) in pairs:
                continue
            keys=router.node_route(old['from_node_idx'],old['to_node_idx'])
            points=list(router.links[keys[0]]['points'])
            for key in keys[1:]:router.append_connected(points,router.links[key]['points'])
            curves.append(dict(old,idx=old['idx']+'__native',points=points,native_link_ids=keys))
    curves=[r for r in curves if not args.curves or r['idx'] in args.curves]
    profiles=[p for p in PROFILES if not args.profiles or p.name in args.profiles]
    if not curves or not profiles:parser.error('No selected curves/profiles')
    records=[];args.output.parent.mkdir(parents=True,exist_ok=True)
    trace_dir=args.output.parent/(args.output.stem+'_traces');trace_dir.mkdir(exist_ok=True)
    for turn in curves:
        points,route_ids,span=case_route(links,turn)
        audit=native_audit(links,turn)
        for profile in profiles:
            result=simulate(points,profile)
            trace=result.pop('trace')
            trace_file=trace_dir/(turn['idx']+'_'+profile.name+'.json')
            trace_file.write_text(json.dumps(dict(points=points,curve_span=span,trace=trace)))
            records.append(dict(curve=turn['idx'],route_ids=route_ids,audit=audit,
                                native_link_ids=turn.get('native_link_ids'),
                                incoming_road=turn.get('incoming_road',turn.get('source_link')),
                                outgoing_road=turn.get('outgoing_road',turn.get('destination_link')),
                                trace_file=str(trace_file),**result))
            print(turn['idx'],profile.name,'PASS' if result['passed'] else 'FAIL',
                  f'error={result["peak_error_m"]:.3f} m',result['failure'] or '',flush=True)
        report=dict(model='uncalibrated bicycle + lagged pedals/steering; GPS 0.942m forward',
                    control_hz=60,planner_hz=10,cross_track_limit_m=.7,overlay_sha256=hashlib.sha256(raw).hexdigest(),
                    curves=len(curves),cases=len(records),passed=sum(r['passed'] for r in records),
                    complete=len(records)==len(curves)*len(profiles),live_morai_validated=False,
                    source_sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in
                                   [Path('/home/a/morai_ws/tools/goal_control.py'),Path('/home/a/morai_ws/tools/left_lattice.py'),Path(__file__)]},
                    surface_and_collision_mesh_validated=False,results=records)
        args.output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print('SAVED',args.output,flush=True)
    return 0 if all(r['passed'] for r in records) else 1


if __name__=='__main__':sys.exit(main())
