#!/usr/bin/env python3
"""Recorded stop diagnosis plus explicitly hypothetical road/clearance trials.

Does not send ROS controls. Synthetic widths are never supplied to live driving.
"""
import argparse,json,math
from pathlib import Path
import numpy as np
from left_lattice import Config,LeftLattice,Obstacle
from road_corridor import DrivableArea
from goal_control import GoalControl,DriveConfig


def track_selected_path(model,plan,obstacle):
    """Uncalibrated bicycle, finite steering/pedal lag; never live controls."""
    control=GoalControl(plan.points,DriveConfig(max_speed=3/3.6))
    cfg=model.cfg;dt=1/60;x=0.;y=0.;yaw=0.;speed=wheel=pedal=brake=0.
    trace=[];collision=False;outside=False;peak_error=0.;state='TIMEOUT'
    for tick in range(120*60):
        cs,sn=math.cos(yaw),math.sin(yaw)
        gx=x+cs*cfg.tracking_forward_m-sn*cfg.tracking_left_m
        gy=y+sn*cfg.tracking_forward_m+cs*cfg.tracking_left_m
        command=control.update(gx,gy,yaw,speed,dt,speed_limit=plan.speed_mps)
        collision|=bool(model.collisions([(0.,0.,(gx,gy,0.)),(.01,0.,(gx+.01*cs,gy+.01*sn,0.))],[obstacle],speed))
        outside|=not model.drivable_area.covers_vehicle(x,y,yaw,cfg.ego_length,cfg.ego_width,cfg.margin)
        error=control.ref.project(gx,gy,yaw)[3];peak_error=max(peak_error,error)
        if tick%12==0:trace.append(dict(t=tick*dt,x=x,y=y,gps_x=gx,gps_y=gy,yaw=yaw,speed=speed,error=error))
        state=command['state']
        if state=='ARRIVED' or state not in ('DRIVING','STOPPING'):break
        response=1-math.exp(-dt/.15)
        wheel+=max(-.5*dt,min(.5*dt,response*(command['steer']-wheel)))
        pedal+=response*(command['accel']-pedal);brake+=response*(command['brake']-brake)
        speed=max(0.,speed+dt*(3*pedal-6*brake-.12*speed))
        yaw+=dt*speed/2.7*math.tan(wheel)
        x+=dt*speed*math.cos(yaw);y+=dt*speed*math.sin(yaw)
    return dict(scope='Hypothetical road; fixed selected path tracking, no online sensor/replanning validation',
                final_state=state,elapsed_s=tick*dt,collision_with_margin=collision,footprint_outside=outside,
                peak_tracking_error_m=peak_error,passed=state=='ARRIVED' and not collision and not outside,trace=trace)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('events',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    latest={}
    for line in args.events.open():
        event=json.loads(line)
        if event['topic'] in ('/global_path','/local_path','/ego_vehicle_status','/gps/map_pose','/object_status','/lattice/status','/sensor_road/status'):
            latest[event['topic']]=event['msg']
    ego=latest['/ego_vehicle_status'];gps=latest['/gps/map_pose']['pose']['position']
    x,y=gps['x'],gps['y'];yaw=math.radians(ego['heading'])
    points=[[p['pose']['position'][k] for k in ('x','y','z')] for p in latest['/global_path']['poses']]
    objects=[Obstacle(o['position']['x'],o['position']['y'],o['size']['y'],o['size']['x'],math.radians(o['heading']),id=o['unique_id']) for o in latest['/object_status']['obstacle_list']]
    cfg=Config(step=.5,tracking_forward_m=.942,tracking_left_m=-.049,cruise_mps=5/3.6,avoid_mps=3/3.6,require_road_for_avoidance=True)
    planner=LeftLattice(points,cfg)
    result=planner.plan(x,y,yaw,0.,objects)
    actual=dict(gps=[x,y],heading_deg=ego['heading'],obstacles=[dict(id=o.id,distance_m=math.hypot(o.x-x,o.y-y)) for o in objects],
                recorded_status=latest['/lattice/status']['data'],sensor_status=latest.get('/sensor_road/status'),
                recorded_local_points=len(latest.get('/local_path',{}).get('poses',[])),
                replay_state=result.state,replay_reason=result.reason)
    trials=[];example=None
    for distance in (6.,10.,15.,23.):
        for left in (2.,3.,5.):
            area=DrivableArea([dict(outer=[[-10.,-3.],[65.,-3.],[65.,left],[-10.,left]])],'HYPOTHETICAL test road, not MORAI measurement')
            pcfg=Config(adaptive_road=True,step=.5,observed_end_s=55.,tracking_forward_m=.942,tracking_left_m=-.049,cruise_mps=5/3.6,avoid_mps=3/3.6)
            model=LeftLattice([[float(i),0.,0.] for i in range(61)],pcfg,area)
            obstacle=Obstacle(distance,0.,.4,.4,id=3)
            plan=model.plan(.942,-.049,0.,0.,[obstacle])
            row=dict(cone_forward_m=distance,left_boundary_m=left,right_boundary_m=-3.,state=plan.state,reason=plan.reason,
                     offset_m=plan.offset,candidates=[{k:v for k,v in c.items() if k!='points'} for c in plan.candidates])
            if not plan.stop:
                samples=[(0.,0.,p) for p in plan.points]
                row['planned_footprints_inside']=model.road_contains(samples)
                row['planned_collision_free']=not model.collisions(samples,[obstacle],pcfg.avoid_mps)
                assert row['planned_footprints_inside'] and row['planned_collision_free']
                if example is None:
                    example=(model,plan,obstacle,left)
                    row['closed_loop']=track_selected_path(model,plan,obstacle)
            trials.append(row);area.close()
    report=dict(scope='Actual retained stop replay + hypothetical geometric feasibility trials; no live MORAI drive or measured road widths',actual=actual,hypothetical_trials=trials)
    (args.output/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(1,2,figsize=(14,6))
    ax=axes[0];xy=np.array(points);ax.plot(xy[:,0],xy[:,1],color='goldenrod',label='Recorded GPS reference')
    ax.scatter([x],[y],color='green',s=80,label='Recorded vehicle GPS')
    for o in objects:ax.scatter(o.x,o.y,color='red',marker='^',s=80);ax.annotate(f'Cone {o.id}',(o.x,o.y))
    ax.set(xlim=(x-15,x+25),ylim=(y-15,y+25),title='ACTUAL STOP: no avoidance path published')
    ax.legend()
    ax=axes[1]
    if example:
        model,plan,obstacle,left=example
        for c in plan.candidates:
            xy=np.array(c['points']);ax.plot(xy[:,0],xy[:,1],color='green' if c['selected'] else 'cyan' if c['valid'] else 'lightcoral',alpha=.8 if c['selected'] else .3)
        ax.axhline(left,color='blue');ax.axhline(-3,color='blue');ax.axhline(0,color='goldenrod',linestyle='--')
        ax.scatter(obstacle.x,obstacle.y,marker='^',s=100,color='red')
        ax.set(xlim=(-2,40),ylim=(-4,6),title=f'HYPOTHETICAL road: feasible {plan.offset:.2f}m offset\nNot a measured MORAI avoidance result')
    for ax in axes:ax.set_aspect('equal');ax.grid(alpha=.25);ax.set_xlabel('Map / model x (m)');ax.set_ylabel('Map / model y (m)')
    fig.tight_layout();fig.savefig(args.output/'comparison.png',dpi=160);plt.close(fig)
    print(json.dumps(dict(actual=actual,trials=len(trials),feasible=sum(r['state']=='AVOID_LEFT' for r in trials))))


if __name__=='__main__':main()
