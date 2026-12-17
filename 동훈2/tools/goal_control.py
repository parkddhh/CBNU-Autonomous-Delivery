"""Dynamic Pure Pursuit + speed PID + latched arrival. SI units; no ROS."""
from dataclasses import dataclass
import math
from left_lattice import MIN_TURN_SPEED_MPS, Reference, angle


@dataclass
class DriveConfig:
    # 10km/h 시험에서도 기존 PID 게인과 PP 구조를 유지한다.
    high_speed_lookahead_gain: float = 1.0
    high_speed_max_lookahead: float = 6.5
    final_stage_max_lookahead: float = 8.
    campus_speed_ceiling: float = 20./3.6
    final_stage_speed_margin: float = .5/3.6
    acceleration_limit: float = .35
    comfort_deceleration: float = .6
    lateral_acceleration: float = .65
    preview_reaction: float = .7
    max_speed: float = 5./3.6
    wheelbase: float = 2.7
    kp: float = .32
    ki: float = .10
    kd: float = .015
    arrive_radius: float = .9
    end_stop_margin: float = .45
    max_cross_track: float = 2.
    max_steer: float = .45
    throttle_limit: float = .25
    curve_min_speed: float = MIN_TURN_SPEED_MPS
    fixed_lookahead_m: float | None = None
    stanley: bool = False


class SpeedPID:
    def __init__(self,kp,ki,kd,throttle_limit=.25):
        self.kp,self.ki,self.kd=kp,ki,kd
        self.throttle_limit=throttle_limit
        self.reset()

    def reset(self):
        self.integral=0.;self.previous=None;self.derivative=0.

    def update(self,target,speed,dt):
        error=target-speed
        raw=(error-self.previous)/dt if self.previous is not None else 0.
        weight=math.exp(-dt/.2)
        self.derivative=weight*self.derivative+(1-weight)*raw
        proposed=max(-2.,min(2.,self.integral+error*dt))
        value=self.kp*error+self.ki*proposed+self.kd*self.derivative
        # Conditional integration prevents throttle/brake saturation windup.
        if -.8<value<self.throttle_limit or (value>=self.throttle_limit and error<0) or (value<=-.8 and error>0):
            self.integral=proposed
        self.previous=error
        return max(-.8,min(self.throttle_limit,self.kp*error+self.ki*self.integral+self.kd*self.derivative))


def pursuit_geometry(reference, progress, lookahead, x, y, yaw):
    target, _ = reference.at(min(reference.length, progress + lookahead))
    dx, dy = target[0] - x, target[1] - y
    forward = dx * math.cos(yaw) + dy * math.sin(yaw)
    lateral = -dx * math.sin(yaw) + dy * math.cos(yaw)
    return forward, 2 * lateral / max(dx * dx + dy * dy, .01)


class GoalControl:
    def __init__(self,points,config=None):
        self.ref=Reference(points);self.cfg=config or DriveConfig()
        self.pid=SpeedPID(self.cfg.kp,self.cfg.ki,self.cfg.kd,self.cfg.throttle_limit)
        self.progress=None;self.steer=0.;self.arrived=False
        self.ramped_target=0.
        self.measured_speed=None;self.control_dt=1/60
        self.tracking_key=None;self.tracking_ref=None
        self.last_lookahead=None

    def halt(self,reason,state='STOP'):
        self.pid.reset()
        self.ramped_target=0.
        # Hold the turning angle while braking, but do not keep a saturated
        # command forever after the vehicle has actually come to rest.
        if self.measured_speed is not None and math.isfinite(self.measured_speed) and self.measured_speed<.15:
            self.steer+=max(-.5*self.control_dt,min(.5*self.control_dt,-self.steer))
        return dict(state=state,reason=reason,accel=0.,brake=1.,steer=self.steer,
                    points=[],target_speed=0.,remaining=None,goal_distance=None)

    def stop_for_planner(self,x,y,yaw,speed,reason):
        """Check pose/arrival without running PP or integrating a drive PID step."""
        if not all(math.isfinite(v) for v in (x,y,yaw,speed)):
            return self.halt('Invalid vehicle state while stopping')
        self.measured_speed=speed
        match=self.ref.project(x,y,yaw,self.progress)
        recovered=self.ref.reacquire_when_stopped(x,y,yaw,speed,self.progress,match,self.cfg.max_cross_track)
        if recovered is not None:
            old=self.progress;self.progress=recovered[0];self.arrived=False;self.steer=0.
            return self.halt(f'Stationary vehicle relocated: progress {old:.1f} -> {self.progress:.1f} m','RELOCALIZED')
        s,_,_,distance=match
        goal_distance=math.hypot(self.ref.points[-1][0]-x,self.ref.points[-1][1]-y)
        remaining=self.ref.length-s
        if distance<=self.cfg.max_cross_track and remaining<=self.cfg.arrive_radius and goal_distance<=self.cfg.arrive_radius and speed<.15:
            self.arrived=True
        if self.arrived:
            result=self.halt('Destination reached; brake hold','ARRIVED')
            result.update(remaining=remaining,goal_distance=goal_distance)
            return result
        return self.halt(reason)

    def update(self,x,y,yaw,speed,dt=.05,local_points=None,speed_limit=None,*,smooth_curve=False):
        if not all(math.isfinite(v) for v in (x,y,yaw,speed,dt)) or dt<=0:
            return self.halt('Invalid vehicle state')
        self.measured_speed=speed;self.control_dt=dt
        s,d,tangent,distance=self.ref.project(x,y,yaw,self.progress)
        recovered=self.ref.reacquire_when_stopped(x,y,yaw,speed,self.progress,(s,d,tangent,distance),self.cfg.max_cross_track)
        if recovered is not None:
            old=self.progress;self.progress=recovered[0];self.arrived=False;self.steer=0.
            return self.halt(f'Stationary vehicle relocated: progress {old:.1f} -> {self.progress:.1f} m','RELOCALIZED')
        if self.arrived:return self.halt('Destination reached; brake hold','ARRIVED')
        remaining=self.ref.length-s
        goal=self.ref.points[-1]
        goal_distance=math.hypot(goal[0]-x,goal[1]-y)
        if local_points is None and distance>self.cfg.max_cross_track:
            return self.halt(f'Path/vehicle position mismatch: {distance:.2f} m')
        # Arrival requires both route progress and actual proximity, including on loops.
        if remaining<=self.cfg.arrive_radius and goal_distance<=self.cfg.arrive_radius and speed<.15:
            self.arrived=True
            result=self.halt('Destination reached; brake hold','ARRIVED')
            result.update(remaining=remaining,goal_distance=goal_distance)
            return result
        if abs(angle(yaw-tangent))>math.radians(65):
            return self.halt('Vehicle heading differs from route by more than 65 degrees')
        self.progress=s
        points=[]
        if local_points is None:
            end=min(self.ref.length,s+40.)
            n=max(1,math.ceil((end-s)/.5))
            points=[list(self.ref.at(s+(end-s)*i/n)[0]) for i in range(n+1)]
        # At the end, stop instead of trying to pursue a point behind the car.
        stop_distance=max(0.,remaining-self.cfg.end_stop_margin)
        # 최종20단계는 속도 응답 여유.5km/h를 두고19.5까지 정상 가속한다.
        final_stage=self.cfg.max_speed>15./3.6
        operating_max=(min(self.cfg.max_speed,self.cfg.campus_speed_ceiling)-self.cfg.final_stage_speed_margin
                       if final_stage else self.cfg.max_speed)
        target=min(operating_max,math.sqrt(2*.6*stop_distance))
        if speed_limit is not None:
            if not math.isfinite(speed_limit) or speed_limit<0:
                return self.halt('Invalid planner target speed')
            target=min(target,speed_limit)
        # 15km/h 직선에서만 추종 거리를 늘린다. 아래 곡선 chord 제한은 그대로 적용한다.
        if self.cfg.max_speed>10./3.6:
            limit=self.cfg.final_stage_max_lookahead if final_stage else self.cfg.high_speed_max_lookahead
            lookahead=max(2.5,min(limit,2.5+self.cfg.high_speed_lookahead_gain*speed))
        else:
            lookahead=max(2.5,min(5.,2.5+.7*speed))
        tracking_ref=self.ref
        tracking_s=s
        tracking_d=d
        if local_points is not None:
            try:
                key=tuple(tuple(p) for p in local_points)
                if key!=self.tracking_key:
                    self.tracking_ref=Reference(local_points);self.tracking_key=key
                tracking_ref=self.tracking_ref
                tracking_s,tracking_d,tracking_heading,tracking_distance=tracking_ref.project(x,y,yaw)
                if tracking_distance>2.:
                    start=tracking_ref.points[0]
                    before_start=((start[0]-x)*math.cos(tracking_heading)+
                                  (start[1]-y)*math.sin(tracking_heading))
                    if tracking_s<.01 and before_start>0 and abs(tracking_d)<=2.:
                        return self.halt(f'Route starts {before_start:.2f} m ahead of vehicle; '
                                         f'lateral error={tracking_d:.2f} m. Re-select destination from current GPS after relocation')
                    return self.halt(f'Vehicle differs from lattice path: distance={tracking_distance:.2f} m '
                                     f'(limit 2.00 m), lateral error={tracking_d:.2f} m')
                points=[list(p) for p in tracking_ref.points]
            except ValueError:
                return self.halt('Invalid lattice local path')
        # Shorten the pursuit chord on tight bends instead of cutting inside
        # the native road. k*L^2/8 is the approximate chord sagitta: target 0.1m
        # while retaining the longer, steadier lookahead on straight roads.
        preview=[tracking_ref.at(min(tracking_ref.length,tracking_s+i))[1] for i in range(5)]
        preview_curve=max(abs(angle(b-a)) for a,b in zip(preview,preview[1:]))
        lookahead=min(lookahead,max(1.8,math.sqrt(.8/max(preview_curve,.001))))
        # Shorten immediately on curve entry. Look farther ahead gradually
        # on exit so adjacent MGeo segments do not shift the steering target.
        if smooth_curve and self.last_lookahead is not None:
            lookahead=min(lookahead,self.last_lookahead+1.5*dt)
        self.last_lookahead=lookahead if smooth_curve else None
        forward, speed_curvature = pursuit_geometry(tracking_ref, tracking_s, lookahead, x, y, yaw)
        if forward<=0:
            if remaining<1.5:
                result=self.halt('Stopping at route endpoint','STOPPING')
                result.update(remaining=remaining,goal_distance=goal_distance)
                return result
            return self.halt('Pure Pursuit target is behind vehicle')
        steering_lookahead = self.cfg.fixed_lookahead_m
        if steering_lookahead is None:
            steering_lookahead, curvature = lookahead, speed_curvature
        else:
            fixed_forward, curvature = pursuit_geometry(tracking_ref, tracking_s, steering_lookahead, x, y, yaw)
            if fixed_forward <= 0:
                return self.halt('Fixed Pure Pursuit target is behind vehicle')
        reason = 'Fixed PP + speed PID' if self.cfg.fixed_lookahead_m is not None else 'Dynamic PP + speed PID'
        steer=math.atan(self.cfg.wheelbase*curvature)
        if self.cfg.stanley:
            # The Porter2 GPS is 0.942 m ahead of the chassis center.
            # Stanley measures cross-track error at the front axle.
            forward_axle=self.cfg.wheelbase/2-.942
            _, front_error, front_heading, _ = tracking_ref.project(
                x+forward_axle*math.cos(yaw), y+forward_axle*math.sin(yaw), yaw, tracking_s)
            steer=angle(front_heading-yaw)-math.atan2(.85*front_error, max(0.,speed)+1.)
            steering_lookahead=None
            reason='Stanley + speed PID'
        steer=max(-self.cfg.max_steer,min(self.cfg.max_steer,steer))
        # Slow in advance for a curve within the current lookahead region.
        _,theta_a=tracking_ref.at(tracking_s)
        _,theta_b=tracking_ref.at(min(tracking_ref.length,tracking_s+max(lookahead,4.)))
        curve=max(abs(speed_curvature),abs(angle(theta_b-theta_a))/max(lookahead,4.))
        heading_error=angle(yaw-theta_a)
        # Suppress sub-centimetre/map noise only when position AND heading align.
        if abs(tracking_d)<.03 and abs(heading_error)<math.radians(.3) and abs(angle(theta_b-theta_a))<math.radians(.3):
            steer=0.
        curve_limit=math.sqrt(self.cfg.lateral_acceleration/max(curve,.001))
        target=min(target,max(self.cfg.curve_min_speed,curve_limit))
        self.steer+=max(-.5*dt,min(.5*dt,steer-self.steer))
        # 제동거리 앞의 곡률을 미리 확인하여 곡선 진입 전에 감속한다.
        # 센서 범위를 가정하는 코드가 아니라 이미 받은 경로의 형상을 읽는다.
        decel=self.cfg.comfort_deceleration
        horizon=max(8.,speed*self.cfg.preview_reaction+speed**2/(2*decel)+4.)
        for i in range(math.ceil(horizon)+1):
            ahead=float(i)
            at=tracking_s+ahead
            if at+1.>tracking_ref.length:break
            _,ha=tracking_ref.at(at)
            _,hb=tracking_ref.at(at+1.)
            k=abs(angle(hb-ha))
            safe=max(self.cfg.curve_min_speed,math.sqrt(self.cfg.lateral_acceleration/max(k,.001)))
            usable=max(0.,ahead-speed*self.cfg.preview_reaction-1.)
            target=min(target,math.sqrt(safe**2+2*decel*usable))
        # 상승만 제한한다. 안전 상한 하락/정지 요청은 즉시 반영한다.
        # 실제 차량 가속도 제한 보장은 아니며 MORAI 실측으로 확인해야 한다.
        safety_target=target
        if self.cfg.max_speed>5./3.6:
            target=min(target,self.ramped_target+self.cfg.acceleration_limit*min(dt,.1))
        self.ramped_target=target
        effort=self.pid.update(target,speed,dt)
        if final_stage:
            # 20을 목표로 계속 가속하지 않는다. 상한 접근 시 출력 제한/제동을 우선한다.
            ceiling=self.cfg.campus_speed_ceiling
            regulation_start=ceiling-self.cfg.final_stage_speed_margin
            if speed>regulation_start:effort=min(effort,-min(.8,1.2*(speed-regulation_start)))
            if speed>=ceiling-.2/3.6:effort=min(effort,-.08)
            if speed>=ceiling:effort=min(effort,-min(.8,.2+speed-ceiling))
        accel,brake=max(0.,effort),max(0.,-effort)
        state='DRIVING'
        if safety_target<.1:
            accel=0.;brake=1.;self.pid.reset();state='STOPPING'
        return dict(state=state,reason=reason,accel=accel,brake=brake,steer=self.steer,
                    target_speed=target,remaining=remaining,goal_distance=goal_distance,points=points,
                    # 두 기준을 분리해 회피선 자체의 편향을 작은 추종오차로 숨기지 않는다.
                    lookahead_m=steering_lookahead,curvature_m_inv=curvature,
                    global_cross_track=d,global_heading_error_deg=math.degrees(angle(yaw-tangent)),
                    cross_track=tracking_d,heading_error_deg=math.degrees(heading_error),
                    yaw_deg=math.degrees(yaw),tracking_heading_deg=math.degrees(theta_a))
