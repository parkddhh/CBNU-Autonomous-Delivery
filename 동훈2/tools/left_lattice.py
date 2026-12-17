"""Left-only lattice in reference-path Frenet coordinates; SI units, no ROS."""
from dataclasses import dataclass, field
import bisect
import time
import encounter
import math
import numpy as np
from npc_departure import NPC_STANDSTILL_MPS


MIN_TURN_SPEED_MPS = 7. / 3.6
TEST_NPC_GAP_M = 10.


@dataclass
class Config:
    offsets: tuple = (1.5, 2., 2.5, 3.)
    # 일반 회피 접근 감속: 긴급 정지의 braking_deceleration과 별개다.
    curve_preview_deceleration: float = .6
    avoidance_approach_deceleration: float = .3
    speed_adaptive_candidates: bool = False
    planning_distance_limit_m: float = None
    speed_trial: bool = False
    stop_for_moving_objects: bool = False
    follow_lead_vehicle: bool = False
    adaptive_road: bool = False
    require_road_for_avoidance: bool = False
    max_left: float = 3.5
    horizon: float = 65.
    braking_deceleration: float = .8
    reaction_seconds: float = .7
    max_lateral_acceleration: float = .8
    reference_lateral_acceleration: float = .65
    reference_preview_uses_ego_speed: bool = False
    max_steering_rate: float = .5
    reference_smoothing_deviation: float = .2
    step: float = .25
    transition: float = 5.
    min_transition: float = 5.
    max_transition: float = 12.
    pass_clearance: float = 1.
    ego_length: float = 4.8
    ego_width: float = 1.9
    margin: float = .5
    max_curvature: float = math.tan(.45)/2.7
    cruise_mps: float = 2.22
    avoid_mps: float = 1.67
    observed_end_s: float = None
    tracking_forward_m: float = 0.
    tracking_left_m: float = 0.
    construction_group_gap_m: float = 0.
    group_known_static_obstacles: bool = False


@dataclass
class Obstacle:
    x: float
    y: float
    length: float
    width: float
    heading: float = 0.
    vx: float = 0.
    vy: float = 0.
    id: int = 0
    is_vehicle: bool = False


def angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def quintic(u, start, end, slope=0., span=1.):
    u = max(0., min(1., u))
    delta, b = end-start, slope*span
    return start+b*u+(10*delta-6*b)*u**3+(-15*delta+8*b)*u**4+(6*delta-3*b)*u**5


class Reference:
    def __init__(self, points):
        self.points, self.s = [], []
        for p in points:
            p = tuple(float(v) for v in p[:3])
            if len(p) != 3 or not all(math.isfinite(v) for v in p):
                raise ValueError('Invalid reference coordinates')
            if self.points and math.dist(p[:2], self.points[-1][:2]) < 1e-5:
                continue
            self.s.append(self.s[-1]+math.dist(p[:2], self.points[-1][:2]) if self.points else 0.)
            self.points.append(p)
        if len(self.points) < 2:
            raise ValueError('Reference needs at least two distinct points')
        self.length = self.s[-1]
        self.xy=np.asarray(self.points,dtype=float)[:,:2]
        self.segment_start=self.xy[:-1]
        self.segment_delta=np.diff(self.xy,axis=0)
        self.segment_length=np.hypot(self.segment_delta[:,0],self.segment_delta[:,1])
        self.segment_heading=np.arctan2(self.segment_delta[:,1],self.segment_delta[:,0])
        self.station_array=np.asarray(self.s)

    def at(self, s):
        s = max(0., min(self.length, s))
        i = min(len(self.points)-2, max(0, bisect.bisect_right(self.s, s)-1))
        a, b = self.points[i:i+2]
        t = (s-self.s[i])/(self.s[i+1]-self.s[i])
        return tuple(a[k]+t*(b[k]-a[k]) for k in range(3)), math.atan2(b[1]-a[1], b[0]-a[0])

    def project(self, x, y, heading, hint=None):
        lo,hi=0,len(self.points)-1
        if hint is not None:
            lo=max(0,bisect.bisect_left(self.s,hint-3)-1)
            hi=min(hi,bisect.bisect_right(self.s,hint+20))
        if lo>=hi:
            raise ValueError('Vehicle progress does not match reference')
        return self.project_segments(x,y,heading,slice(lo,hi))

    def project_segments(self,x,y,heading,segments):
        delta=self.segment_delta[segments];lengths=self.segment_length[segments]
        relative=np.asarray([x,y])-self.segment_start[segments]
        fraction=np.clip(np.sum(relative*delta,axis=1)/(lengths*lengths),0.,1.)
        residual=relative-fraction[:,None]*delta
        cost=np.sum(residual*residual,axis=1)
        theta=self.segment_heading[segments]
        if heading is not None:cost=cost+4*(1-np.cos(heading-theta))
        i=int(np.argmin(cost));heading_at=float(theta[i])
        d=-residual[i,0]*math.sin(heading_at)+residual[i,1]*math.cos(heading_at)
        return (float(self.station_array[:-1][segments][i]+fraction[i]*lengths[i]),float(d),heading_at,
                float(math.hypot(*residual[i])))

    def reacquire_when_stopped(self,x,y,heading,speed,hint,local_match,limit):
        """Recover a stale progress window only when stationary and near the route.

        Never jump between overlapping route segments during normal driving.
        Callers must discard their committed maneuver when this returns a match.
        """
        if hint is None or speed>.15:
            return None
        if local_match[3]<=limit and local_match[0]>=hint-10.:
            return None
        full=self.project(x,y,heading)
        if full[3]<=1.5 and abs(angle(heading-full[2]))<=math.radians(35) and abs(full[0]-hint)>10.:
            return full
        return None


def boxes_overlap(x, y, heading, length, width, obstacle, t, margin):
    """Separating axis test, oriented rectangles with predicted object position."""
    dx, dy = obstacle.x+obstacle.vx*t-x, obstacle.y+obstacle.vy*t-y
    a, b = (math.cos(heading), math.sin(heading)), (-math.sin(heading), math.cos(heading))
    c, d = (math.cos(obstacle.heading), math.sin(obstacle.heading)), (-math.sin(obstacle.heading), math.cos(obstacle.heading))
    half_l, half_w = length/2+margin, width/2+margin
    for ax, ay in (a,b,c,d):
        separation = abs(dx*ax+dy*ay)
        radius = half_l*abs(a[0]*ax+a[1]*ay)+half_w*abs(b[0]*ax+b[1]*ay)
        radius += obstacle.length/2*abs(c[0]*ax+c[1]*ay)+obstacle.width/2*abs(d[0]*ax+d[1]*ay)
        if separation > radius:
            return False
    return True


@dataclass
class Maneuver:
    start: float
    rise_end: float
    hold_end: float
    end: float
    offset: float
    d0: float
    slope: float
    depart: float = None
    path_end: float = None
    group_keys: tuple = ()
    reference_prefix: bool = False
    direct: bool = False
    speed_cap: float = math.inf
    entry_checked: bool = False

    def lateral(self, s):
        if self.direct:
            return quintic((s-self.start)/(self.end-self.start),self.d0,0.,self.slope,self.end-self.start)
        depart=self.start if self.depart is None else self.depart
        if s<depart:
            # 회피 예약 전 구간은 MGeo 기준선이다. 현재 위치/방향 오차를
            # 수십 m 길이의 곡선으로 늘리면 좌우로 쏠린 경로가 만들어진다.
            if self.reference_prefix:return 0.
            return quintic((s-self.start)/(depart-self.start),self.d0,0.,self.slope,depart-self.start)
        if s < self.rise_end:
            d0,slope=(self.d0,self.slope) if depart==self.start else (0.,0.)
            return quintic((s-depart)/(self.rise_end-depart), d0, self.offset,
                           slope, self.rise_end-depart)
        if s < self.hold_end:
            return self.offset
        return quintic((s-self.hold_end)/(self.end-self.hold_end), self.offset, 0.)


@dataclass
class Result:
    state: str
    reason: str
    points: list = field(default_factory=list)
    candidates: list = field(default_factory=list)
    stop: bool = False
    speed_mps: float = 0.
    offset: float = 0.
    diagnostics: dict = field(default_factory=dict)


@dataclass
class ConflictGroup:
    first_collision_s: float
    last_collision_s: float
    hits: list


def conflict_groups(hits,separation):
    """One entry/hold/return for collisions too close to safely return between."""
    if not hits:return []
    groups=[];current=[hits[0]]
    for hit in hits[1:]:
        if hit-current[-1]>separation:
            groups.append(ConflictGroup(current[0],current[-1],current));current=[]
        current.append(hit)
    groups.append(ConflictGroup(current[0],current[-1],current))
    return groups


class LeftLattice:
    def __init__(self, points, config=None, drivable_area=None):
        self.ref = Reference(points)
        self.cfg = config or Config()
        if self.cfg.speed_adaptive_candidates:
            # 계획 창 끝 바로 뒤의 이미 알려진 cone를 무시하고 조기 복귀하지 않는다.
            self.cfg.group_known_static_obstacles=True
        self.drivable_area = drivable_area
        self.road_limits_cache = {}
        self.footprint_cache = {}
        self.sample_geometry_cache={}
        self.yielding=False
        self.reference_smoothing_applied = 0.
        self.smooth_reference()
        self.active = None
        self.active_candidates = []
        self.held_lead_id = None
        self.test_stop_since = None
        self.test_stop_id = None
        self.test_braking_hold_id = None
        self.test_passing_id = None
        self.progress = None
        self.offset_diagnostics={}
        self.sample_geometry_cache={}

    def road_limits(self, station):
        key=round(station/self.cfg.step)
        if key not in self.road_limits_cache:
            point,heading=self.ref.at(station)
            self.road_limits_cache[key]=self.drivable_area.lateral_limits(point[0],point[1],heading)
        return self.road_limits_cache[key]

    def road_contains(self, samples):
        if not self.cfg.adaptive_road:
            return True
        if self.drivable_area is None:
            return False
        for i,(_,_,point) in enumerate(samples):
            a,b=(point,samples[i+1][2]) if i+1<len(samples) else (samples[max(0,i-1)][2],point)
            heading=math.atan2(b[1]-a[1],b[0]-a[0])
            bx,by=self.body_center(point[0],point[1],heading)
            pose=(bx,by,heading,self.cfg.ego_length,self.cfg.ego_width,self.cfg.margin)
            key=(id(self.drivable_area),)+pose
            if key not in self.footprint_cache:
                self.footprint_cache[key]=self.drivable_area.covers_vehicle(*pose)
            if not self.footprint_cache[key]:
                return False
        return True

    def body_center(self,x,y,heading):
        f,l=self.cfg.tracking_forward_m,self.cfg.tracking_left_m
        return x-f*math.cos(heading)+l*math.sin(heading),y-f*math.sin(heading)-l*math.cos(heading)

    def dynamic_offsets(self, hits, obstacles):
        cfg=self.cfg
        self.offset_diagnostics={}
        limits=[self.road_limits(station) for station in hits]
        if not limits or any(value is None for value in limits):
            return (0.,0.,0.,0.),(0.,0.,0.,0.)
        # Limits are for body geometry; candidate d is at the GPS tracking point.
        half=cfg.ego_width/2+cfg.margin
        left=max(0.,min(value[1] for value in limits)-half+cfg.tracking_left_m)
        right=max(0.,min(-value[0] for value in limits)-half-cfg.tracking_left_m)
        needed=0.
        for obstacle in obstacles:
            station,d,theta,_=self.ref.project(obstacle.x,obstacle.y,None)
            if hits[0]-cfg.ego_length<=station<=hits[-1]+cfg.ego_length:
                delta=obstacle.heading-theta
                extent=(abs(math.sin(delta))*obstacle.length+abs(math.cos(delta))*obstacle.width)/2
                # A parked object in the opposing lane is a candidate collision
                # constraint, not an instruction to pass even farther left.
                if d-extent>half-cfg.tracking_left_m or d+extent<-half-cfg.tracking_left_m:continue
                needed=max(needed,d+extent+half+cfg.tracking_left_m+.01)
        obstacle_needed=needed
        lane_minimum=getattr(self.drivable_area,'minimum_lane_offset',None)
        lane_needed=lane_minimum(hits,cfg.ego_width,cfg.margin,cfg.tracking_left_m) if callable(lane_minimum) else 0.
        needed=max(needed,lane_needed)
        self.offset_diagnostics=dict(minimum_required_offset_m=needed,minimum_obstacle_offset_m=obstacle_needed,
                                     minimum_lane_entry_offset_m=lane_needed,available_left_offset_m=left,
                                     available_right_offset_m=right,ego_width_m=cfg.ego_width,margin_m=cfg.margin)
        def spread(limit,minimum):
            if limit<=0:
                return (0.,0.,0.,0.)
            lower=min(limit,max(.01,minimum))
            if lower>=limit-1e-6:
                return tuple(limit*(i+1)/4 for i in range(4))
            return tuple(lower+(limit-lower)*i/3 for i in range(4))
        return spread(left,needed),tuple(-v for v in spread(right,0.))

    def dynamic_lengths(self, offset, available, speed):
        cfg=self.cfg
        velocity=max(speed,cfg.avoid_mps,.1)
        curvature=min(cfg.max_curvature,cfg.max_lateral_acceleration/(velocity*velocity))
        required=max(math.sqrt(5.78*abs(offset)/curvature),
                     (60*abs(offset)*2.7*velocity/cfg.max_steering_rate)**(1/3),cfg.step*4)
        # Search the physically required span and longer spans that fit the road.
        return sorted(set(min(available,required*factor) for factor in (1.,1.25,1.5,2.) if available>0))

    def obstacle_group_keys(self,obstacles,first,last):
        result=[];cfg=self.cfg
        for obstacle in obstacles:
            if math.hypot(obstacle.vx,obstacle.vy)>=.01:continue
            station,d,theta,_=self.ref.project(obstacle.x,obstacle.y,None)
            delta=obstacle.heading-theta
            extent=(abs(math.sin(delta))*obstacle.length+abs(math.cos(delta))*obstacle.width)/2
            half=cfg.ego_width/2+cfg.margin
            if first-cfg.ego_length<=station<=last+cfg.ego_length and d-extent<=half-cfg.tracking_left_m and d+extent>=-half-cfg.tracking_left_m:
                key=(obstacle.id,) if obstacle.id>0 else (obstacle.id,round(obstacle.x*2),round(obstacle.y*2))
                result.append(key)
        return tuple(sorted(set(result)))

    def smooth_reference(self):
        """Bounded centreline denoising; never relax wheel or collision limits.

        MGeo polylines can encode alternating short-radius corners on otherwise
        driveable roads. Keep endpoints and a strict displacement envelope. A
        genuinely tight corner cannot be removed within this small envelope.
        """
        cfg=self.cfg
        if cfg.reference_smoothing_deviation<=0:
            return
        original=self.samples(0,self.ref.length,lambda s:0.)
        best_k,_=self.curvature(original)
        # Reserve 5% numerical margin before choosing to skip denoising. The
        # local sampling origin moves continuously: a whole-route value just
        # below the limit can exceed it a few centimetres later. The actual
        # wheel limit and the 0.2m displacement bound remain strict.
        if best_k<=cfg.max_curvature*.95:
            return
        points=[sample[2] for sample in original]
        best=None
        # Up to a 4m symmetric window; evaluate each against the original road.
        for radius_m in (.5,1.,1.5,2.):
            radius=max(1,round(radius_m/cfg.step))
            if len(points)<=2*radius+2:
                continue
            smoothed=[]
            deviation=0.
            for i,point in enumerate(points):
                if radius<=i<len(points)-radius:
                    window=points[i-radius:i+radius+1]
                    value=[sum(p[k] for p in window)/len(window) for k in range(3)]
                else:
                    value=list(point)
                deviation=max(deviation,math.dist(value[:2],point[:2]))
                smoothed.append(value)
            if deviation>cfg.reference_smoothing_deviation:
                continue
            reference=Reference(smoothed)
            # Preserve the same collision grid resolution when comparing curves.
            samples=[(station,0.,reference.at(station)[0]) for station in reference.s]
            k,_=self.curvature(samples)
            if k<best_k:
                best_k=k
                best=(reference,deviation)
        if best is not None:
            self.ref,self.reference_smoothing_applied=best

    def samples(self, start, end, lateral):
        samples = []
        if self.cfg.speed_trial:
            # 전역 station 고정 격자: 차량이 수 cm 움직여도 먼 장애물 검사점은 같다.
            # 시작/끝점은 유지하고, 같은 tick의 후보들은 기준 좌표 계산을 공유한다.
            key=(start,end)
            cached=self.sample_geometry_cache.get(key)
            if cached is None:
                step=self.cfg.step
                stations=[start]+[i*step for i in range(math.floor(start/step)+1,math.ceil(end/step))]+[end]
                cached=[(at,*self.ref.at(at)) for at in stations]
                self.sample_geometry_cache[key]=cached
            for at,p,theta in cached:
                d=lateral(at)
                samples.append((at,d,[p[0]-math.sin(theta)*d,p[1]+math.cos(theta)*d,p[2]]))
            return samples
        n = max(1, math.ceil((end-start)/self.cfg.step))
        for i in range(n+1):
            s = start+(end-start)*i/n
            p, theta = self.ref.at(s)
            d = lateral(s)
            samples.append((s,d,[p[0]-math.sin(theta)*d,p[1]+math.cos(theta)*d,p[2]]))
        return samples

    def collisions(self, samples, obstacles, speed):
        if not samples or not obstacles:
            return []
        # Conservative broad phase: discard objects that cannot reach the path
        # bounding box even within the full six-second prediction interval.
        # 샘플 사이의 얕은 접촉 누락을 줄이기 위한 추가 여유. 기존 여유를 줄이지 않는다.
        margin=self.cfg.margin+(self.cfg.step/2+.02 if self.cfg.speed_trial else 0.)
        radius=math.hypot(self.cfg.ego_length/2+margin,self.cfg.ego_width/2+margin)
        radius+=math.hypot(self.cfg.tracking_forward_m,self.cfg.tracking_left_m)
        xmin=min(v[2][0] for v in samples)-radius
        xmax=max(v[2][0] for v in samples)+radius
        ymin=min(v[2][1] for v in samples)-radius
        ymax=max(v[2][1] for v in samples)+radius
        nearby=[]
        for obstacle in obstacles:
            extent=math.hypot(obstacle.length,obstacle.width)/2
            ox,oy=obstacle.x,obstacle.y
            ex,ey=ox+6*obstacle.vx,oy+6*obstacle.vy
            if (max(ox,ex)+extent>=xmin and min(ox,ex)-extent<=xmax and
                max(oy,ey)+extent>=ymin and min(oy,ey)-extent<=ymax):
                nearby.append(obstacle)
        obstacles=nearby
        if not obstacles:
            return []
        hits = []
        travel = 0.
        for i, (s, _, p) in enumerate(samples):
            if i:
                travel += math.dist(p[:2], samples[i-1][2][:2])
            a, b = (p,samples[i+1][2]) if i+1 < len(samples) else (samples[max(0,i-1)][2],p)
            heading = math.atan2(b[1]-a[1],b[0]-a[0])
            t = min(6.,travel/max(speed,1.))
            bx,by=self.body_center(p[0],p[1],heading)
            if any(boxes_overlap(bx,by,heading,self.cfg.ego_length,self.cfg.ego_width,
                                 obstacle,t,margin) for obstacle in obstacles):
                hits.append(s)
        return hits

    @staticmethod
    def curvature_profile(samples, baseline=1.):
        # Sliding metre-scale support. Decimating to a coarse grid hid peaks
        # during whole-route smoothing that reappeared as the local grid moved,
        # causing a late steering-limit STOP on an otherwise accepted route.
        # Interpolate both support points; do not skip 1.25m when sample spacing
        # is slightly below 0.25m. Check every quarter-baseline, not one phase.
        if len(samples)<3 or samples[-1][0]-samples[0][0]<2*baseline:
            return []
        stations=np.asarray([sample[0] for sample in samples])
        points=np.asarray([sample[2] for sample in samples])[:,:2]
        step=baseline/4
        count=math.floor((stations[-1]-stations[0]-2*baseline)/step+1e-8)
        centers=stations[0]+baseline+np.arange(count+1)*step
        def points_at(s):return np.column_stack([np.interp(s,stations,points[:,k]) for k in range(2)])
        a,b,c=points_at(centers-baseline),points_at(centers),points_at(centers+baseline)
        u,v,w=b-a,c-a,c-b
        denominator=np.linalg.norm(u,axis=1)*np.linalg.norm(v,axis=1)*np.linalg.norm(w,axis=1)
        good=denominator>=1e-8
        k=2*np.abs(u[good,0]*v[good,1]-u[good,1]*v[good,0])/denominator[good]
        return [(float(s),float(curve),step) for s,curve in zip(centers[good],k)]

    @staticmethod
    def curvature(samples):
        profile=LeftLattice.curvature_profile(samples)
        return max((v[1] for v in profile),default=0.),sum(k*k*ds for _,k,ds in profile)

    def steering_rate(self, samples, speed):
        """Required wheel-angle rate along the sampled path (rad/s)."""
        previous = None
        maximum = 0.
        # Estimate wheel demand at a wheelbase-scale baseline. Differentiating
        # 25cm polyline corners amplifies map quantization into fictitious rates.
        coarse=[]
        for sample in samples:
            if not coarse or sample[0]-coarse[-1][0]>=1.35:
                coarse.append(sample)
        for a,b,c in zip(coarse,coarse[1:],coarse[2:]):
            p,q,r = a[2],b[2],c[2]
            ab,bc,ac = math.dist(p[:2],q[:2]),math.dist(q[:2],r[:2]),math.dist(p[:2],r[:2])
            if ab*bc*ac < 1e-8:
                continue
            k=2*((q[0]-p[0])*(r[1]-p[1])-(q[1]-p[1])*(r[0]-p[0]))/(ab*bc*ac)
            wheel=math.atan(2.7*k)
            if previous is not None:
                maximum=max(maximum,abs(wheel-previous)*speed/max(ab,1e-6))
            previous=wheel
        return maximum

    def lead_vehicle(self, x, y, heading, station, obstacles):
        """Return the nearest aligned NPC, bumper gap, and along-path speed."""
        cfg=self.cfg
        bx,by=self.body_center(x,y,heading)
        ego_station=self.ref.project(bx,by,heading,station)[0]
        nearest=None
        for obj in obstacles:
            if not obj.is_vehicle or math.hypot(obj.x-x,obj.y-y)>cfg.horizon:
                continue
            station_o,lateral,tangent,distance=self.ref.project(obj.x,obj.y,obj.heading)
            if (not ego_station<station_o<=ego_station+cfg.horizon or distance>1.5
                    or abs(angle(obj.heading-tangent))>math.radians(40)):
                continue
            half_width=(cfg.ego_width+obj.width)/2
            if abs(lateral)>min(1.5,half_width):
                continue
            along=obj.vx*math.cos(tangent)+obj.vy*math.sin(tangent)
            if along<-.3:
                continue
            gap=station_o-ego_station-(cfg.ego_length+obj.length)/2
            if nearest is None or gap<nearest[1]:
                nearest=(obj,gap,max(0.,along))
        return nearest

    def lead_speed_limit(self, lead, ego_speed):
        obj,gap,lead_speed=lead
        clearance=3.
        closing=ego_speed-lead_speed
        ttc=gap/closing if closing>.05 else math.inf
        description=f'NPC {obj.id}; gap {gap:.1f} m; lead {lead_speed*3.6:.1f} km/h; TTC {ttc:.1f} s'
        if (gap<=clearance+.3 or ttc<1.0 or
                (self.held_lead_id==obj.id and (lead_speed<.35 or gap<clearance+.7))):
            self.held_lead_id=obj.id
            return 0.,description
        self.held_lead_id=None
        desired_gap=clearance+1.6*lead_speed
        follow=max(0.,lead_speed+.45*(gap-desired_gap))
        # CV only over the short reaction period. The braking envelope also
        # assumes the leader can brake harder than our comfort deceleration.
        free=max(0.,gap-clearance)
        projected_gap=max(0.,free-max(0.,closing)*self.cfg.reaction_seconds)
        lead_stop_distance=lead_speed**2/(2*2.5)
        braking_cap=math.sqrt(2*self.cfg.curve_preview_deceleration*(projected_gap+lead_stop_distance))
        ttc_cap=lead_speed+free/3.
        return min(follow,braking_cap,ttc_cap),description

    def plan(self, x, y, heading, speed, obstacles, test_npc_ids=(), now=None,
             scenario_npc_ids=(), braking_npc_ids=(), object_age=0., zone_cap=None):
        started=time.perf_counter()
        previous=self.active
        info=dict(oncoming=[],reject=[],choice='base',ttc_s=None,return_s=None,avoid_s=None)
        others,traffic=obstacles,[]
        if (not self.cfg.stop_for_moving_objects and all(map(math.isfinite,(x,y,heading,speed)))
                and any(o.is_vehicle for o in obstacles)):
            others,traffic=encounter.split(self.ref,obstacles,x,y,heading,speed,info)
        result=self._base_plan(x,y,heading,speed,others,test_npc_ids,now,
                               scenario_npc_ids,braking_npc_ids)
        if not traffic or self.active is None:
            self.yielding=False
        if traffic:
            result=encounter.resolve(self,result,traffic,others,x,y,heading,speed,
                                     object_age,zone_cap,info)
        if self.active is not None and not result.stop and result.offset>0:
            m=self.active
            info['selected']=dict(offset_m=round(result.offset,2),
                                  depart_m=round(max(0.,m.depart-self.progress),2),
                                  merge_m=round(max(0.,m.end-self.progress),2))
            if info['return_s'] is None and result.speed_mps>0:
                target=min(result.speed_mps,m.speed_cap,zone_cap if zone_cap is not None else math.inf)
                if target>0:
                    entry,finish=encounter.arrivals(np.array([info['selected']['depart_m'],
                                                              info['selected']['merge_m']]),speed,target)
                    info.update(avoid_s=round(float(finish-entry),2),return_s=round(float(finish),2))
        info.update(returned=previous is not None and self.active is None and not result.stop
                    and self.progress is not None and self.progress>=previous.end-.2,
                    planning_ms=round(1000*(time.perf_counter()-started),2))
        result.diagnostics=info
        return result

    def _base_plan(self, x, y, heading, speed, obstacles, test_npc_ids=(), now=None,
             scenario_npc_ids=(), braking_npc_ids=()):
        cfg = self.cfg
        self.footprint_cache.clear()
        self.sample_geometry_cache.clear()
        if cfg.adaptive_road and self.drivable_area is None:
            return Result('STOP','Road boundaries unavailable: provide verified MGeo lane boundaries or drivable_area.json; default widths are not used',stop=True)
        if not all(math.isfinite(v) for v in (x,y,heading,speed)):
            return Result('STOP','Invalid ego state',stop=True)
        for o in obstacles:
            if not all(math.isfinite(v) for v in (o.x,o.y,o.length,o.width,o.heading,o.vx,o.vy)) or min(o.length,o.width)<=0:
                return Result('STOP','Invalid obstacle state',stop=True)
        s,d,theta,distance = self.ref.project(x,y,heading,self.progress)
        recovered=self.ref.reacquire_when_stopped(x,y,heading,speed,self.progress,(s,d,theta,distance),cfg.max_left+2)
        if recovered is not None:
            old=self.progress
            self.progress=recovered[0]
            self.active=None
            self.active_candidates=[]
            self.held_lead_id=None
            self.test_stop_since=None
            self.test_passing_id=None
            self.test_braking_hold_id=None
            return Result('RELOCALIZED',f'Stationary vehicle relocated: progress {old:.1f} -> {self.progress:.1f} m; '
                          'discarded old avoidance path',stop=True)
        road_limit=cfg.max_left
        transition_budget=cfg.max_transition
        if cfg.adaptive_road:
            limits=self.road_limits(s)
            bx,by=self.body_center(x,y,heading)
            if limits is None or not self.drivable_area.covers_vehicle(bx,by,heading,cfg.ego_length,cfg.ego_width,cfg.margin):
                return Result('STOP','Vehicle footprint is outside verified drivable area',stop=True)
            road_limit=max(abs(limits[0]),abs(limits[1]))
            usable=max(cfg.step,limits[1]-cfg.ego_width/2-cfg.margin)
            transition_budget=2*max(self.dynamic_lengths(usable,1000.,speed)[0],cfg.ego_length)
        if distance > road_limit+2 or abs(angle(heading-theta)) > math.radians(65):
            return Result('STOP',
                          f'Vehicle/path mismatch: distance={distance:.2f} m (limit {road_limit+2:.1f}), '
                          f'heading error={math.degrees(angle(heading-theta)):.1f} deg (limit 65); '
                          f'ego=({x:.2f},{y:.2f}), yaw={math.degrees(heading):.1f} deg, '
                          f'path yaw={math.degrees(theta):.1f} deg, progress={s:.1f} m',stop=True)
        self.progress = s
        if self.ref.length-s < 1.:
            return Result('ARRIVED','End of global path',stop=True)
        # 시험 단계: 6초 예측만으로 반대 차로 진입 안전을 보장하지 않는다.
        # 입력 범위 내 움직이는 객체가 있으면 정지하고 통과를 기다린다.
        lead=self.lead_vehicle(x,y,heading,s,obstacles) if cfg.follow_lead_vehicle else None
        if self.active is not None and lead is not None and lead[0].id==self.test_passing_id:
            lead=None
        if self.held_lead_id is not None and not any(o.id==self.held_lead_id for o in obstacles):
            return Result('STOP','Stopped lead missing from object feed; waiting for confirmation',stop=True)
        test_stopped=(lead is not None and lead[0].id in test_npc_ids and now is not None
                      and math.hypot(lead[0].vx,lead[0].vy)<=NPC_STANDSTILL_MPS)
        stopped_id=lead[0].id if test_stopped else None
        if stopped_id!=self.test_stop_id or speed>=.12:
            self.test_stop_since=None
        self.test_stop_id=stopped_id
        if test_stopped and self.active is None:
            should_hold=lead[0].id==self.test_braking_hold_id or lead[1]<=TEST_NPC_GAP_M+.4
            if should_hold and speed<.12 and self.test_stop_since is None:
                self.test_stop_since=now
            if should_hold and (self.test_stop_since is None or now-self.test_stop_since<3.):
                return Result('STOP','Test NPC stopped; waiting for 3 seconds at standstill',stop=True)
            if self.test_stop_since is not None:
                self.test_passing_id=stopped_id
                self.held_lead_id=None
                lead=None  # Keep the stationary NPC in collision checks for the pass.
        if lead is None:
            self.held_lead_id=None
        elif self.active is None:
            lead_cap,lead_detail=self.lead_speed_limit(lead,speed)
            braking_npc=lead[0].id in braking_npc_ids and lead[0].id not in test_npc_ids
            if braking_npc:
                available=lead[1]-TEST_NPC_GAP_M
                braking_space=speed*cfg.reaction_seconds+speed**2/(2*cfg.braking_deceleration)
                if lead[0].id==self.test_braking_hold_id or available<=max(.4,braking_space):
                    self.test_braking_hold_id=lead[0].id
                    return Result('STOP','Test NPC braking; reserving 10 m for left avoidance',stop=True)
            if braking_npc or test_stopped or (lead[0].id in scenario_npc_ids and lead[2]>.10):
                # Reserve room before the moving test NPC reaches its timed stop.
                available=lead[1]-TEST_NPC_GAP_M
                decel=cfg.curve_preview_deceleration
                reaction_term=decel*cfg.reaction_seconds
                closing_cap=math.sqrt(reaction_term**2+2*decel*max(0.,available))-reaction_term
                lead_cap=min(lead_cap,(0. if test_stopped or braking_npc else lead[2])+closing_cap)
            if lead_cap<=.05:
                self.held_lead_id=lead[0].id
                return Result('STOP','Lead vehicle hold: '+lead_detail,stop=True)
            obstacles=[o for o in obstacles if o is not lead[0]]
        elif not test_stopped:
            return Result('STOP','Lead vehicle ahead during active avoidance; hold',stop=True)
        if cfg.stop_for_moving_objects and any(math.hypot(o.vx,o.vy)>.2 for o in obstacles):
            return Result('STOP','Speed trial: moving object present; wait before avoidance',stop=True)
        slope = math.tan(angle(heading-theta))
        braking_distance = max(speed,0.)*cfg.reaction_seconds + max(speed,0.)**2/(2*cfg.braking_deceleration)
        # Reserve space for entry/return, rather than treating the observation
        # horizon as the end of the road. No fixed obstacle activation distance.
        observed_limit=self.ref.length if cfg.observed_end_s is None else min(self.ref.length,cfg.observed_end_s)
        # 객체 처리 한계100m를 센서 보장거리로 간주하지 않는다. 15단계는 계획길이도90m로 제한한다.
        if cfg.planning_distance_limit_m is not None:
            observed_limit=min(observed_limit,s+cfg.planning_distance_limit_m)
        end = min(observed_limit,s+cfg.horizon+2*transition_budget+braking_distance)
        if cfg.observed_end_s is not None and observed_limit<self.ref.length-.01 and end-s<=max(2.5,braking_distance):
            return Result('STOP','Insufficient observed road ahead for stopping',stop=True)
        if self.active and s >= self.active.end-.2 and abs(d)<.35:
            self.active = None
            self.active_candidates = []
        if self.active and cfg.group_known_static_obstacles:
            static=[o for o in obstacles if math.hypot(o.vx,o.vy)<.01]
            look_end=min(self.ref.length,s+cfg.horizon+2*transition_budget+braking_distance)
            known_hits=self.collisions(self.samples(s,look_end,lambda at:0.),static,max(speed,cfg.cruise_mps))
            separation=max(cfg.construction_group_gap_m,2*transition_budget+2*cfg.pass_clearance+braking_distance)
            groups=conflict_groups(known_hits,separation)
            keys=self.obstacle_group_keys(static,groups[0].first_collision_s,groups[0].last_collision_s) if groups else ()
            new_members=set(keys)-set(self.active.group_keys)
            if new_members and groups and groups[0].first_collision_s<=self.active.hold_end+separation and groups[0].last_collision_s+cfg.pass_clearance>self.active.hold_end+.1:
                pending_safe=(cfg.speed_adaptive_candidates and s+braking_distance+cfg.ego_length<self.active.depart
                              and abs(d)<.35 and abs(angle(heading-theta))<math.radians(15))
                if speed>.15 and not pending_safe:
                    return Result('STOP','Known static obstacle group extended; brake before replanning, no early return',
                                  candidates=[dict(c,valid=False,reason='group_extended') for c in self.active_candidates],stop=True)
                # 실제 회피 중에는 정지한 뒤 재계획한다.15단계의 먼 기준차로
                # 예약만 위 조건을 만족할 때 주행 중 갱신할 수 있다.
                self.active=None;self.active_candidates=[]
        if self.active:
            maneuver = self.active
            if cfg.observed_end_s is not None and maneuver.end>observed_limit:
                return Result('STOP','Committed avoidance return exceeds observed road',stop=True)
            if abs(d-maneuver.lateral(s)) > 1.:
                return Result('STOP',f'Vehicle deviated from committed avoidance path: '
                              f'actual offset={d:.2f} m, planned={maneuver.lateral(s):.2f} m, '
                              f'progress={s:.1f} m',candidates=self.active_candidates,stop=True)
            samples = self.samples(s,min(end,maneuver.path_end or end),maneuver.lateral)
            k,_ = self.curvature(samples)
            blocked=self.collisions(samples,obstacles,max(speed,cfg.avoid_mps))
            if (cfg.speed_trial and blocked and s+braking_distance+cfg.ego_length<maneuver.depart
                    and abs(d)<.35 and abs(angle(heading-theta))<math.radians(15)
                    and all(math.hypot(o.vx,o.vy)<.01 for o in obstacles)):
                # 100m 입력 범위에 뒤쪽 cone가 추가되면, 아직 기준 차로에 있는
                # 먼 회피 예약만 폐기하고 전체 장애물로 재계산한다. 실제 회피 중에는 금지.
                self.active=None;self.active_candidates=[]
                return self._base_plan(x,y,heading,speed,obstacles,test_npc_ids,now,scenario_npc_ids,braking_npc_ids)
            if blocked or k>cfg.max_curvature or not self.road_contains(samples):
                detail=('collision' if blocked else 'curvature' if k>cfg.max_curvature else 'road bounds')
                return Result('STOP','Committed left path is blocked; stopping instead of turning right; '+detail,
                              candidates=[dict(c,valid=False) if c.get('selected') else c for c in self.active_candidates],stop=True)
            state = 'RETURN' if s>=maneuver.hold_end else 'AVOID_LEFT'
            pending=self.pending_avoidance(s,maneuver,k,samples,speed=speed)
            if pending is not None:return pending
            return Result(state,f'Following left avoidance: transition={maneuver.rise_end-maneuver.depart:.1f} m, '
                          f'return={maneuver.end-maneuver.hold_end:.1f} m',
                          [v[2] for v in samples],candidates=self.active_candidates,
                          speed_mps=self.avoidance_speed(samples,k),offset=maneuver.offset)

        # Normal following must track the fixed reference. Rebuilding a new curve
        # tangent to the current ego heading every tick makes the target drift
        # with the vehicle, weakening heading/cross-track correction.
        normal = self.samples(s,end,lambda at:0.)
        hits = self.collisions(normal,obstacles,max(speed,cfg.cruise_mps))
        # If a collision touches the sampling boundary, extend through the
        # obstacle footprint and reserve a full return before judging feasibility.
        while hits and hits[-1]+transition_budget+cfg.pass_clearance >= end and end < observed_limit:
            end=min(observed_limit,end+transition_budget+cfg.ego_length+cfg.pass_clearance)
            normal=self.samples(s,end,lambda at:0.)
            hits=self.collisions(normal,obstacles,max(speed,cfg.cruise_mps))
        if not hits:
            k,_ = self.curvature(normal)
            if k > cfg.max_curvature:
                first_bad=next(station for station,curve,_ in self.curvature_profile(normal) if curve>cfg.max_curvature)
                # A distant infeasible bend limits the usable prefix; it must
                # not trigger immediate braking tens of metres before the bend.
                stop_at=first_bad-cfg.ego_length/2-cfg.margin
                available=stop_at-s
                if available<=max(2.5,braking_distance):
                    return Result('STOP',f'Reference steering limit {first_bad-s:.1f} m ahead; '
                                  f'stopping before infeasible bend',stop=True)
                prefix=[v for v in normal if v[0]<=stop_at]
                safe_k,_=self.curvature([v for v in normal if v[0]<=min(stop_at,s+10.)])
                if not self.road_contains(prefix):
                    return Result('STOP','Approach footprint leaves verified drivable area',stop=True)
                speed_cap=min(cfg.cruise_mps,math.sqrt(cfg.max_lateral_acceleration/max(safe_k,.001)),
                              math.sqrt(2*cfg.braking_deceleration*available))
                if lead is not None:
                    speed_cap=min(speed_cap,lead_cap)
                return Result('FOLLOW',f'Approaching reference steering limit {first_bad-s:.1f} m ahead; '
                              f'usable path {available:.1f} m', [v[2] for v in prefix],speed_mps=speed_cap)
            if not self.road_contains(normal):
                return Result('STOP','Reference vehicle footprint leaves verified drivable area',stop=True)
            speed_cap=min(cfg.cruise_mps,max(MIN_TURN_SPEED_MPS,
                          self.reference_speed_limit(normal,speed,following=True)))
            if lead is not None:
                return Result('FOLLOW','Following lead: '+lead_detail,[v[2] for v in normal],
                              speed_mps=min(speed_cap,lead_cap))
            return Result('FOLLOW','Reference path clear',[v[2] for v in normal],speed_mps=speed_cap)
        if lead is not None:
            return Result('STOP','Additional obstruction while following lead; wait on reference',stop=True)
        if cfg.require_road_for_avoidance and not cfg.adaptive_road:
            # A known distant obstacle must not stop the car at the beginning of
            # the long planning horizon. Approach on the unchanged GPS line,
            # reserving full footprint/pass clearance and braking distance.
            stop_at=hits[0]-cfg.pass_clearance
            prefix=[v for v in normal if v[0]<=stop_at]
            profile=self.curvature_profile(prefix)
            bad=[at for at,k,_ in profile if k>cfg.max_curvature]
            if bad:
                stop_at=min(stop_at,bad[0]-cfg.ego_length/2-cfg.margin)
                prefix=[v for v in prefix if v[0]<=stop_at]
            available=stop_at-s
            if available<=max(2.5,braking_distance) or len(prefix)<2:
                return Result('STOP','Obstacle close; measured road boundaries required for avoidance',stop=True)
            k,_=self.curvature(prefix)
            return Result('APPROACH',f'GPS approach to known obstacle; stop margin {available:.1f} m; '
                          'measured road required before avoidance',[v[2] for v in prefix],
                          speed_mps=min(cfg.cruise_mps,math.sqrt(cfg.max_lateral_acceleration/max(k,.001)),
                                        math.sqrt(2*cfg.braking_deceleration*available)))
        # Only merge obstacles when there is not enough room to return and
        # start another maneuver between them. Check subsequent groups on the
        # next planning cycle after this maneuver; do not stop for the entire road.
        separation = max(cfg.construction_group_gap_m,2*transition_budget + 2*cfg.pass_clearance + braking_distance)
        if cfg.group_known_static_obstacles:
            # A known cone just outside the current camera envelope must not
            # disappear from the work-zone grouping and cause an early return.
            static=[o for o in obstacles if math.hypot(o.vx,o.vy)<.01]
            look_end=min(self.ref.length,s+cfg.horizon+2*transition_budget+braking_distance)
            extended=self.collisions(self.samples(s,look_end,lambda at:0.),static,max(speed,cfg.cruise_mps))
            hits=sorted(set(hits+extended))
        groups=conflict_groups(hits,separation)
        hits=groups[0].hits
        next_conflict=groups[1].first_collision_s if len(groups)>1 else None
        if cfg.group_known_static_obstacles and hits[-1]+cfg.pass_clearance>end:
            if cfg.speed_adaptive_candidates:
                return self.approach_for_avoidance(s,end,hits,speed,'Known obstacle group return lies beyond planning horizon')
            return Result('STOP',f'Obstacle group extends beyond verified lane envelope: last collision {hits[-1]-s:.1f} m ahead, '
                          f'observed path {end-s:.1f} m; no early return before the last known obstacle',stop=True)
        if next_conflict is not None:
            end = min(end,next_conflict-max(5.,braking_distance+cfg.pass_clearance))
        rise_end = hits[0]-cfg.pass_clearance
        # Collision stations already include the vehicle half-length and margin.
        # Do not add the same footprint a second time to the return clearance.
        hold_end = hits[-1]+cfg.pass_clearance
        back_end = hold_end+cfg.transition
        short_test_entry=(test_stopped and lead is None and speed<.12 and cfg.speed_adaptive_candidates)
        min_entry=min(cfg.min_transition,7.) if short_test_entry else cfg.min_transition
        if (rise_end-s < min_entry or back_end > end) and not cfg.adaptive_road:
            reason=(f'Insufficient distance: first collision {hits[0]-s:.1f} m ahead; '
                    f'left transition space {rise_end-s:.1f} m (need {min_entry:.1f}); '
                    f'full return needs {back_end-s:.1f} m, available {end-s:.1f} m '
                    f'(route remaining {self.ref.length-s:.1f} m)')
            if cfg.speed_adaptive_candidates:
                return self.approach_for_avoidance(s,end,hits,speed,reason)
            return Result('STOP',reason,stop=True)
        candidates, valid = [], []
        options=((12.,14.,16.,20.,24.) if cfg.cruise_mps>15./3.6 else (9.,10.5,12.,15.,18.)) if cfg.speed_adaptive_candidates else (6.,7.,8.,10.,12.)
        lengths=sorted(set([cfg.transition]+[v for v in options if cfg.transition<v<=cfg.max_transition]))
        # Exactly four left and four right shapes. Length search refines each
        # shape internally rather than multiplying the displayed candidate count.
        outermost=max(cfg.offsets)
        left_offsets,right_offsets=self.dynamic_offsets(hits,obstacles) if cfg.adaptive_road else (tuple(cfg.offsets),tuple(-v for v in cfg.offsets))
        families=left_offsets+right_offsets
        for family_index,base_offset in enumerate(families):
            # Refine the outermost family through the entire configured lateral
            # envelope. Previously max_left=3.5 silently stopped searching at 3.0.
            offsets=[base_offset]
            if (not cfg.adaptive_road and abs(base_offset)==outermost and cfg.max_left>outermost
                    and not (cfg.speed_adaptive_candidates and (valid or family_index>=4))):
                sign=1 if base_offset>0 else -1
                steps=math.ceil((cfg.max_left-outermost)/.1)
                offsets += [sign*min(cfg.max_left,outermost+.1*i) for i in range(1,steps+1)]
            chosen=None
            chosen_cost=math.inf
            for offset in offsets:
                if cfg.adaptive_road:
                    entries=self.dynamic_lengths(offset,rise_end-s,speed)
                    returns=self.dynamic_lengths(offset,end-hold_end,speed)
                    search_lengths=[(entry,back) for entry in entries for back in returns]
                else:
                    search_lengths=[(length,length) for length in lengths]
                    if short_test_entry and family_index<4:
                        short_lengths=[entry for entry in (7.,7.5,8.,8.5,9.,9.5)
                                       if min_entry<=entry<cfg.transition and entry<=rise_end-s]
                        search_lengths.extend((entry,back) for entry in short_lengths for back in lengths)
                    if cfg.speed_adaptive_candidates and family_index>=4:
                        # 선택 금지인 오른쪽 후보는 대표 곡선만 실제 생성해 표시한다.
                        search_lengths=[(cfg.max_transition,cfg.max_transition)]
                for transition,return_transition in search_lengths:
                    depart=rise_end-transition
                    back_end=hold_end+return_transition
                    fits=depart>=s and back_end<=end
                    maneuver=Maneuver(s,rise_end,hold_end,back_end,offset,d,slope,max(s,depart),end,
                                      reference_prefix=cfg.speed_trial)
                    samples=self.samples(s,end,maneuver.lateral)
                    k,bend=self.curvature(samples)
                    within_bounds=self.road_contains(samples) if cfg.adaptive_road else all(-cfg.max_left-.02<=v[1]<=cfg.max_left+.02 for v in samples)
                    collision=False
                    unit_rate=self.steering_rate(samples,1.) if cfg.speed_adaptive_candidates else None
                    planned_speed=(min(cfg.avoid_mps,math.sqrt(min(.65,cfg.max_lateral_acceleration)/max(k,.001)),
                                       cfg.max_steering_rate/max(unit_rate,.001)) if cfg.speed_adaptive_candidates
                                   else max(speed,cfg.avoid_mps))
                    # 진입 전 안전속도까지 감속할 공간이 있을 때만 낮은 속도의 후보를 허용한다.
                    decel_space=max(0.,(speed*speed-planned_speed*planned_speed)/(2*cfg.avoidance_approach_deceleration))
                    can_slow=(not cfg.speed_adaptive_candidates or speed<=planned_speed+.05 or
                              depart-s>=decel_space+speed*cfg.reaction_seconds+1.)
                    rate=unit_rate*planned_speed if cfg.speed_adaptive_candidates else self.steering_rate(samples,planned_speed)
                    lateral_acceleration=k*planned_speed**2
                    dynamics_valid=(k<=cfg.max_curvature and rate<=cfg.max_steering_rate and
                                    lateral_acceleration<=cfg.max_lateral_acceleration and can_slow)
                    clearance_valid=(not cfg.adaptive_road or family_index>=4 or offset>=self.offset_diagnostics.get('minimum_required_offset_m',math.inf)-1e-6)
                    # 선행 기하 검사 실패 후보에 비싼 충돌 전수 검사를 반복하지 않는다.
                    if fits and within_bounds and dynamics_valid and clearance_valid:
                        collision=bool(self.collisions(samples,obstacles,max(speed,cfg.avoid_mps)))
                    geometry_valid=fits and within_bounds and dynamics_valid and not collision and clearance_valid
                    eligible=family_index<4 if cfg.adaptive_road else offset>0
                    reason='ok' if geometry_valid else ('offset_clearance' if not clearance_valid else 'distance' if not fits else 'bounds' if not within_bounds else 'curvature' if k>cfg.max_curvature else 'steering_rate' if rate>cfg.max_steering_rate else 'lateral_acceleration' if lateral_acceleration>cfg.max_lateral_acceleration else 'braking_distance' if not can_slow else 'collision')
                    if not eligible:
                        reason='right_curb_excluded ('+reason+')'
                    candidate=dict(points=[v[2] for v in samples],valid=geometry_valid and eligible,offset=offset,
                                   side='left' if eligible else 'right',eligible=eligible,geometry_valid=geometry_valid,
                                   transition_m=transition,return_transition_m=return_transition,max_curvature=k,steering_rate=rate,
                                   lateral_acceleration=lateral_acceleration,planned_speed_mps=planned_speed,
                                   deceleration_space_m=decel_space,reason=reason,selected=False,
                                   family_index=family_index)
                    if cfg.adaptive_road:
                        candidate.update(self.offset_diagnostics,group_first_collision_s=hits[0],
                                         group_last_collision_s=hits[-1],return_start_s=hold_end)
                    cost=offset*offset+20*bend
                    if chosen is None:
                        chosen=candidate
                    elif chosen_cost==math.inf and not geometry_valid and fits and k<chosen['max_curvature']:
                        chosen=candidate
                    if geometry_valid:
                        if cost<chosen_cost:
                            chosen=candidate
                            chosen_cost=cost
                        if eligible:
                            valid.append((cost,maneuver,candidate,k))
            if chosen is not None:
                candidates.append(chosen)
        if not valid:
            if cfg.speed_adaptive_candidates:
                approach=self.approach_for_avoidance(s,end,hits,speed,'No fully feasible avoidance inside planning horizon')
                approach.candidates=candidates
                return approach
            return Result('STOP',('No feasible left path inside verified road: ' if cfg.adaptive_road else 'No feasible left path: ')+', '.join(f"{c['offset']:.1f}m={c['reason']}" for c in candidates if c['eligible']),candidates=candidates,stop=True)
        if (cfg.speed_adaptive_candidates and hold_end+cfg.max_transition>end
                and not any(v[2]['planned_speed_mps']>=.95*cfg.avoid_mps for v in valid)):
            # 90m 계획 창에 짧은 저속 곡선만 들어온다고 즉시 고정하지 않는다.
            # 긴 진입/복귀를 계산할 수 있도록 공간을 남기며 더 접근한 뒤 선택한다.
            return self.approach_for_avoidance(s,end,hits,speed,'Waiting for longer avoidance transition/return horizon')
        # Cost combines lateral excursion and integrated squared curvature.
        # This is a local feasible-path objective, not a global optimum guarantee.
        _,self.active,selected,k = min(valid,key=lambda item:item[0])
        if cfg.group_known_static_obstacles:self.active.group_keys=self.obstacle_group_keys(obstacles,hits[0],hits[-1])
        for i,candidate in enumerate(candidates):
            if candidate['family_index']==selected['family_index']:
                candidates[i]=selected
        selected['selected']=True
        self.active_candidates=candidates
        pending=self.pending_avoidance(s,self.active,k,self.samples(s,end,self.active.lateral),speed=speed)
        if pending is not None:return pending
        return Result('AVOID_LEFT',f"Selected left candidate: transition={selected['transition_m']:.1f} m "
                      f"return={selected['return_transition_m']:.1f} m; departure in {self.active.depart-s:.1f} m; "
                      f"no fixed activation threshold",selected['points'],
                      candidates,False,self.avoidance_speed(samples,k),self.active.offset)

    def pending_avoidance(self,s,maneuver,k,samples,speed=None):
        """먼 회피 예약 때문에 정상 기준선에서 회피 속도로 즉시 떨어지지 않게 한다."""
        cfg=self.cfg
        if not cfg.speed_trial or s>=maneuver.depart:return None
        distance=max(0.,maneuver.depart-s-cfg.cruise_mps*cfg.reaction_seconds-1.)
        # 정상 접근에서는 느슨한 감속 기울기로 더 일찍 부드럽게 줄인다.
        # 회피경로의 실제 곡률/조향 변화율이 허용하는 속도까지 진입 전에 감속한다.
        entry_speed=self.avoidance_speed(samples,k)
        maneuver.speed_cap=entry_speed
        curve_cap=(self.reference_speed_limit(samples,cfg.cruise_mps if speed is None else speed) if cfg.speed_adaptive_candidates
                   else math.sqrt(.65/max(k,.001)))
        cap=min(cfg.cruise_mps,math.sqrt(entry_speed**2+2*cfg.avoidance_approach_deceleration*distance),curve_cap)
        return Result('FOLLOW',f'Validated left avoidance pending; departure in {maneuver.depart-s:.1f} m; speed scheduled before entry',
                      [v[2] for v in samples],candidates=self.active_candidates,speed_mps=cap,offset=maneuver.offset)

    def avoidance_speed(self,samples,k):
        """설정 회피 속도는 상한이며, 조향/횡가속이 큰 경로에서는 더 낮춘다."""
        cfg=self.cfg
        if not cfg.speed_trial:return min(cfg.avoid_mps,math.sqrt(.8/max(k,.001)))
        unit_rate=self.steering_rate(samples,1.)
        return min(cfg.avoid_mps,math.sqrt(min(.65,cfg.max_lateral_acceleration)/max(k,.001)),
                   cfg.max_steering_rate/max(unit_rate,.001))

    def approach_for_avoidance(self,s,end,hits,speed,reason):
        """반환까지 관측/계획할 수 없는 먼 장애물에는 진입 공간을 남기며 접근한다."""
        cfg=self.cfg
        stop_at=min(end,hits[0]-cfg.pass_clearance-cfg.max_transition)
        available=stop_at-s
        braking=max(speed,0.)*cfg.reaction_seconds+max(speed,0.)**2/(2*cfg.braking_deceleration)
        if available<=max(2.5,braking+cfg.ego_length):
            return Result('STOP',reason+'; stopping with avoidance entry space reserved',stop=True)
        samples=self.samples(s,stop_at,lambda at:0.)
        k,_=self.curvature(samples)
        if k>cfg.max_curvature or not self.road_contains(samples):
            return Result('STOP','Approach reference is not feasible',stop=True)
        target=min(cfg.cruise_mps,self.reference_speed_limit(samples,speed),
                   math.sqrt(2*cfg.avoidance_approach_deceleration*max(0.,available-speed*cfg.reaction_seconds-1.)))
        return Result('APPROACH',reason+'; GPS reference approach with entry space reserved',
                      [v[2] for v in samples],speed_mps=target)

    def reference_speed_limit(self,samples,speed,following=False):
        """먼 커브의 속도 상한을 즉시 적용하지 않고 감속 여유에 맞춰 선행 감속한다."""
        cfg=self.cfg
        profile=self.curvature_profile(samples)
        if not cfg.speed_adaptive_candidates:
            return min(cfg.cruise_mps,math.sqrt(.8/max(max((k for _,k,_ in profile),default=0.),.001)))
        if not samples:return 0.
        target=cfg.cruise_mps
        # 현재 구간에서 커브까지 남은 감속 여유를 계산한다.
        preview_speed=(max(speed,0.) if following and cfg.reference_preview_uses_ego_speed
                       else max(speed,cfg.cruise_mps,0.))
        reaction=preview_speed*cfg.reaction_seconds+1.
        decel=min(cfg.curve_preview_deceleration,cfg.braking_deceleration)
        for at,k,_ in profile:
            safe=math.sqrt(min(cfg.reference_lateral_acceleration,cfg.max_lateral_acceleration)/max(k,.001))
            available=max(0.,at-samples[0][0]-reaction)
            target=min(target,math.sqrt(safe*safe+2*decel*available))
        return target
