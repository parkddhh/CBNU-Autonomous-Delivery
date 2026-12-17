"""Low-speed signed-direction tracking and stationary-only acknowledged gear shifts."""
import math
from left_lattice import Reference,angle,Result,boxes_overlap
from goal_control import SpeedPID

class GearShift:
    def __init__(self):
        self.gear=None;self.future=None;self.target=None;self.sent=None
        self.stopped_since=None;self.settled_until=0.;self.fault=None;self.service_wait_since=None
    def update(self,now,desired,speed,brake,request):
        if desired not in (2,4):self.fault='Invalid requested gear'
        if self.fault:return False,self.fault
        if self.future is not None:
            if not math.isfinite(speed) or not math.isfinite(brake) or speed>=.05 or brake<.8:
                self.future.cancel();self.fault='Stationary brake hold lost during gear change';return False,self.fault
            if desired!=self.target:
                self.fault='Gear request superseded before acknowledgement';return False,self.fault
            if self.future.done():
                try:
                    response=self.future.result().response
                    if response.gear!=self.target or response.ctrl_mode!=3:raise ValueError('Gear/mode acknowledgement mismatch')
                except Exception as e:self.fault='Gear change rejected: '+str(e);return False,self.fault
                self.gear=self.target;self.future=None;self.settled_until=now+.3
            elif now-self.sent>3.:
                self.future.cancel();self.fault='Gear change acknowledgement timeout';return False,self.fault
            else:return False,'Waiting for gear acknowledgement'
        if self.gear==desired and now>=self.settled_until:return True,'Gear acknowledged'
        if self.gear==desired:return False,'Gear settling with brake hold'
        if not math.isfinite(speed) or not math.isfinite(brake) or speed>=.05 or brake<.8:
            self.stopped_since=None;return False,'Stopping before gear change'
        if self.stopped_since is None:self.stopped_since=now
        if now-self.stopped_since<.5:return False,'Verifying stationary brake hold before gear change'
        try:self.future=request(desired)
        except Exception as e:self.fault='Gear service unavailable: '+str(e);return False,self.fault
        if self.future is None:
            if self.service_wait_since is None:self.service_wait_since=now
            if now-self.service_wait_since>3.:self.fault='Gear service discovery timeout'
            return False,self.fault or 'Waiting for gear service discovery'
        self.service_wait_since=None
        self.target=desired;self.sent=now;self.stopped_since=None
        return False,'Gear change requested; brake hold'

class ManeuverControl:
    def __init__(self,points,direction,max_speed=None,center_points=None):
        if direction not in ('forward','reverse'):raise ValueError('Invalid maneuver direction')
        self.gps_ref=Reference(points);self.direction=direction;self.sign=-1 if direction=='reverse' else 1
        if center_points is None:raise ValueError('Verified bicycle-center trajectory required')
        self.ref=Reference(center_points)
        self.max_speed=min(max_speed or (2./3.6 if self.sign<0 else 3./3.6),2./3.6 if self.sign<0 else 3./3.6)
        self.progress=None;self.steer=0.;self.target=0.;self.pid=SpeedPID(.6,.12,.02);self.arrived=False
    def halt(self,reason,state='STOP'):
        self.target=0.;self.pid.reset()
        return dict(state=state,reason=reason,accel=0.,brake=1.,steer=self.steer,
                    points=[list(p) for p in self.gps_ref.points],target_speed=0.,remaining=None)
    def update(self,x,y,yaw,speed,dt):
        if not all(math.isfinite(v) for v in (x,y,yaw,speed,dt)) or dt<=0:return self.halt('Invalid maneuver vehicle state')
        travel_yaw=angle(yaw+(math.pi if self.sign<0 else 0.))
        cx,cy=x-.942*math.cos(yaw),y-.942*math.sin(yaw)
        s,d,heading,distance=self.ref.project(cx,cy,travel_yaw,self.progress)
        self.progress=s;remaining=self.ref.length-s
        goal_distance=math.dist((x,y),self.gps_ref.points[-1][:2])
        if self.arrived:return self.halt('Maneuver leg reached; brake hold','ARRIVED')
        if distance>.7:return self.halt('Maneuver cross-track exceeds 0.70 m')
        if remaining<.3 and goal_distance<.35 and speed<.06:
            self.arrived=True;return self.halt('Maneuver leg reached; brake hold','ARRIVED')
        if abs(angle(travel_yaw-heading))>math.radians(65):return self.halt('Maneuver heading differs by more than 65 degrees')
        target_point,_=self.ref.at(min(self.ref.length,s+(.8 if self.sign<0 else 1.3)))
        dx,dy=target_point[0]-cx,target_point[1]-cy
        forward=dx*math.cos(travel_yaw)+dy*math.sin(travel_yaw)
        if forward<=0:
            return self.halt('Stopping at maneuver endpoint' if remaining<.5 else 'Maneuver pursuit target behind travel direction')
        lateral=-dx*math.sin(travel_yaw)+dy*math.cos(travel_yaw)
        k=2*lateral/max(dx*dx+dy*dy,.01)
        desired=max(-math.radians(36.25),min(math.radians(36.25),math.atan(self.sign*2.7*k)))
        self.steer+=max(-.4*dt,min(.4*dt,desired-self.steer))
        target=min(self.max_speed,math.sqrt(2*.35*max(0.,remaining-.03)))
        self.target=min(target,self.target+.2*min(dt,.1))
        effort=self.pid.update(self.target,speed,dt)
        return dict(state='MANEUVER_REVERSE' if self.sign<0 else 'MANEUVER_FORWARD',
            reason='Fixed direction-aware maneuver tracking',accel=min(.15,max(0.,effort)),brake=max(0.,-effort),
            steer=self.steer,points=[list(p) for p in self.gps_ref.points],target_speed=self.target,
            remaining=remaining,cross_track=d,yaw_deg=math.degrees(yaw),heading_error_deg=math.degrees(angle(travel_yaw-heading)),
            tracking_heading_deg=math.degrees(heading),goal_distance=goal_distance)

class FixedManeuverPlanner:
    """Geometry holder for fixed signed legs; no forward lattice smoothing."""
    def __init__(self,segment,config):
        self.ref=Reference(segment['points']);self.cfg=config;self.cfg.tracking_forward_m=.942
        self.progress=None;self.active=None;self.drivable_area=None
    @staticmethod
    def body_center(x,y,yaw):return x-.942*math.cos(yaw),y-.942*math.sin(yaw)


def fixed_maneuver_result(points,direction,x,y,yaw,speed,objects,progress=None,center_points=None):
    """Check current and remaining swept footprints; never generate an offset maneuver."""
    if center_points is None:raise ValueError('Physical center trajectory missing')
    ref=Reference(center_points);reverse=direction=='reverse'
    cx,cy=x-.942*math.cos(yaw),y-.942*math.sin(yaw)
    s,_,_,distance=ref.project(cx,cy,angle(yaw+(math.pi if reverse else 0.)),progress)
    if distance>.7:return Result('STOP','Fixed maneuver cross-track exceeds 0.70 m',stop=True),s
    # Preserve the production moving-object trial stop policy.
    if any(math.hypot(o.vx,o.vy)>.05 for o in objects):return Result('STOP','Moving object during fixed maneuver',stop=True),s
    poses=[(cx,cy,yaw)]
    count=max(1,math.ceil((ref.length-s)/.15))
    for i in range(count+1):
        p,h=ref.at(s+(ref.length-s)*i/count)
        poses.append((p[0],p[1],angle(h+(math.pi if reverse else 0.))))
    for cx,cy,h in poses:
        if any(boxes_overlap(cx,cy,h,4.8,1.9,o,0.,.5) for o in objects):
            return Result('STOP','Object intersects fixed maneuver swept body',stop=True),s
    return Result('MANEUVER_REVERSE' if reverse else 'MANEUVER_FORWARD','Fixed maneuver collision check clear',
                  points=[list(p) for p in points],speed_mps=2./3.6 if reverse else 3./3.6),s


def precise_approach_result(points,x,y,yaw,speed,objects):
    ref=Reference(points);centers=[]
    for p,at in zip(ref.points,ref.s):
        _,h=ref.at(float(at));centers.append([p[0]-.942*math.cos(h),p[1]-.942*math.sin(h),p[2]])
    result,_=fixed_maneuver_result(points,'forward',x,y,yaw,speed,objects,center_points=centers)
    if not result.stop:result.reason='Precise intermediate stop before signed maneuver'
    return result
