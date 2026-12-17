"""Offline straight-road bicycle test. Not a MORAI drive or a braking measurement."""
import math,time
import numpy as np
from detect import detect
from tracking import Tracker
from left_lattice import Config,LeftLattice,Obstacle
from goal_control import GoalControl,DriveConfig

SPEED=5/3.6
PATH=[(float(i),0.,0.) for i in range(101)]

def planner():
    return LeftLattice(PATH,Config(speed_adaptive_candidates=True,speed_trial=True,
        reference_preview_uses_ego_speed=True,reference_lateral_acceleration=.8,
        transition=10,min_transition=10,max_transition=24,ego_length=5.23,ego_width=1.9,
        cruise_mps=SPEED,avoid_mps=SPEED,tracking_forward_m=2.178,tracking_left_m=-.125,
        max_curvature=math.tan(math.radians(36.25))/2.7))

def entry():
    for i in range(36,90):
        d=i*.25
        p=planner()
        p.plan(0,0,0,SPEED,[Obstacle(d,0,1.4,1.4,id=1)])
        if p.active:return d

def run(rays=None):
    # Rigidly rotate one measured map-relative offset into a straight-road test.
    # Preserve the measurement error. Only the target cluster is used.
    data=np.load('validation/lidar_link/range20.npz')
    world=data['world']
    target=((data['target'][0]-world[:3,3])@world[:3,:3])[:2]
    observed=[b for b in detect(data['xyz'][0],extended=True) if b['kind']=='cone?']
    assert len(observed)==1
    u=target/np.linalg.norm(target)
    err=np.array([u,[-u[1],u[0]]])@(observed[0]['xyz'][:2]-target)
    cone=np.array([float(np.linalg.norm(target))+.211,0])
    if rays is not None:cone[0]=27.
    p=planner()
    control=GoalControl(PATH,DriveConfig(max_speed=SPEED,throttle_limit=.45,max_cross_track=5.5,
        max_steer=math.radians(36.25),lateral_acceleration=.8,acceleration_limit=.55))
    tr=Tracker()
    x,y,yaw,v=-2.178,.125,0.,SPEED
    nearest=100; first=None; start=None; returned=False; trace=[]; steering=0.
    obs=[]; costs=[]; next_frame=0
    pending=None
    published=None
    steering_start=None
    first_raw=None
    # 3 control ticks from acquisition to adapter, then wait for the next
    # 10 Hz decision and budget 5 control ticks for its calculation.
    print('assumptions: 50ms sensor-to-adapter, 83ms planner, 1 control tick steering delay')
    initial=np.eye(4)
    initial[:2,3]=[.211, .133]
    for when in [-.22,-.11]:
        tr.update(when,initial,[])
    for k in range(60*50):
        t=k/60
        c,s=math.cos(yaw),math.sin(yaw)
        rot=np.array([[c,-s],[s,c]])
        gps=np.array([x,y])+rot@[2.178,-.125]
        sensor=np.array([x,y])+rot@[2.389,.008]
        local=rot.T@(cone-sensor)
        d=float(np.linalg.norm(local))
        if pending is not None and k>=pending[0]:
            obs=pending[1]
            pending=None
        if t>=next_frame:
            next_frame+=1/9.33
            pose=np.eye(4);pose[:2,:2]=rot;pose[:2,3]=sensor
            boxes=[]
            if rays is not None:
                boxes=detect(rays.scan(local),extended=True)
            elif local[0]>2 and not 4<t<4.32:
                b=dict(observed[0])
                b['xyz']=[*(local+rot.T@err),-1.5]
                boxes.append(b)
            if first_raw is None and boxes:first_raw=d
            tracked,stop=tr.update(t,pose,boxes)
            if stop:
                print('inhibit',round(t,2),round(d,2),stop)
                break
            pending=(k+3,[Obstacle(*o.xyz[:2],o.size,o.size,id=o.uid) for o in tracked])
            if tracked and first is None:first=d
        if k%6==0:
            before=time.perf_counter()
            r=p.plan(*gps,yaw,v,obs,now=t)
            costs.append((time.perf_counter()-before)*1000)
            if r.stop:
                print('STOP',t,d,r.reason)
                break
            if p.active and start is None and p.progress>=p.active.depart:start=d
            if start and not p.active and abs(gps[1])<.25:returned=True
            trace.append([t,x,y,yaw,v,d,r.offset,r.speed_mps])
        if k%6==5 or published is None:published=r
        cmd=control.update(*gps,yaw,v,1/60,published.points,published.speed_mps)
        if steering_start is None and abs(cmd['steer'])>.01:steering_start=d
        if cmd['state']!='DRIVING':
            print(cmd['reason'])
            break
        diff=np.abs(rot.T@(cone-[x,y]))-[5.23/2,1.9/2]
        nearest=min(nearest,float(np.linalg.norm(np.maximum(0,diff))-.27))
        # Simplified vehicle model. Do not use these gains for real-world braking.
        x+=v*c/60;y+=v*s/60;yaw+=v*math.tan(steering)/2.7/60
        steering=cmd['steer']
        v=max(0,min(SPEED,v+(2*cmd['accel']-4*cmd['brake'])/60))
        if returned:break
    filename='bicycle.csv' if rays is None else 'rays.csv'
    np.savetxt('validation/lidar_link/'+filename,trace,delimiter=',',header='t,x,y,yaw,speed,d,offset,target')
    print('first raw, steer >0.01rad distances m',first_raw,steering_start)
    print('idealized model: confirmed range, entry range, min clearance, returned',first,start,nearest,returned)
    print('planning ms median,p95,max',np.percentile(costs,[50,95,100]))
    print('minimum feasible GPS-to-target m, .25m sampling',entry())
    return returned and nearest>0
if __name__=='__main__':
    import sys
    from rays import Rays
    run(Rays() if '--rays' in sys.argv else None)
