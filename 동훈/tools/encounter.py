"""Time-indexed footprint checks for opposing traffic. Distances in m, time in s."""
from dataclasses import replace
import math
import numpy as np


class VelocityCheck:
    """Cross-check wire units/frame against displacement over simulator timestamps."""
    def __init__(self):
        self.history = {}
        self.modes = {}

    def observe(self, msg):
        stamp = msg.header.stamp
        now = stamp.sec+stamp.nanosec*1e-9
        seen = set()
        for o in msg.npc_list:
            key = o.unique_id
            seen.add(key)
            x, y = o.position.x, o.position.y
            last = self.history.get(key)
            if last and 0 <= now-last[0] < .25:
                continue
            self.history[key] = (now,x,y)
            if not last or not .25 <= now-last[0] <= .65:
                self.modes.pop(key,None)
                continue
            dt = now-last[0]
            measured = ((x-last[1])/dt, (y-last[2])/dt)
            speed = math.hypot(*measured)
            if not .8 < speed < 45 or not math.isfinite(o.heading):
                continue
            yaw = math.radians(o.heading)
            candidates = [(scale,local) for scale in (1/3.6,1.) for local in (True,False)]
            errors = [math.dist(measured,self.convert(o.velocity.x,o.velocity.y,yaw,mode))
                      for mode in candidates]
            best = min(range(len(errors)),key=errors.__getitem__)
            current = self.modes.get(key,candidates[0])
            if errors[best] < .2*speed and errors[candidates.index(current)] > .55*speed:
                self.modes[key] = candidates[best]
        for key in self.history.keys()-seen:
            del self.history[key]
            self.modes.pop(key,None)

    @staticmethod
    def convert(vx,vy,yaw,mode):
        scale,local = mode
        if local:
            vx,vy = (vx*math.cos(yaw)-vy*math.sin(yaw),vx*math.sin(yaw)+vy*math.cos(yaw))
        return vx*scale,vy*scale


def arrivals(distance, speed, target):
    """Time to each path sample, including acceleration out of a yield."""
    a = .55 if target >= speed else -.6
    ramp = (target-speed)/a
    length = (speed+target)*ramp/2
    return np.where(distance < length,
                    (np.sqrt(np.maximum(0., speed**2+2*a*distance))-speed)/a,
                    ramp+(distance-length)/max(.05, target))


def footprint(cfg, points):
    xy = np.asarray(points, dtype=float)[:, :2]
    delta = np.diff(xy, axis=0)
    arc = np.r_[0., np.cumsum(np.linalg.norm(delta, axis=1))]
    yaw = np.arctan2(delta[:, 1], delta[:, 0])
    yaw = np.r_[yaw, yaw[-1]]
    c, s = np.cos(yaw), np.sin(yaw)
    return (arc, xy[:, 0]+cfg.tracking_forward_m*c-cfg.tracking_left_m*s,
            xy[:, 1]+cfg.tracking_forward_m*s+cfg.tracking_left_m*c, c, s)


def conflict(cfg, ref, path, times, traffic, age):
    """Vectorized four-axis SAT. Expand along NPC travel for timing uncertainty."""
    _, x, y, c, s = path
    margin = cfg.margin+cfg.step/2+.02
    a, b = cfg.ego_length/2+margin, cfg.ego_width/2+margin
    first = math.inf
    for obj, station, lateral, longitudinal, transverse, tangent in traffic:
        t = times+age
        # Follow the bend of the road for lane-aligned traffic. Preserve the
        # measured velocity vector for vehicles cutting across the reference.
        if abs(transverse) <= max(.12, .12*abs(longitudinal)) and abs(lateral)<7:
            pos = station+longitudinal*t
            idx = np.clip(np.searchsorted(ref.station_array, pos, side='right')-1,
                          0, len(ref.segment_heading)-1)
            phi = ref.segment_heading[idx]
            dist = pos-ref.station_array[idx]
            off = lateral+transverse*np.minimum(t, 1.)
            ox = ref.xy[idx, 0]+dist*np.cos(phi)-off*np.sin(phi)
            oy = ref.xy[idx, 1]+dist*np.sin(phi)+off*np.cos(phi)
            yaw = phi+obj.heading-tangent
        else:
            ox, oy = obj.x+obj.vx*t, obj.y+obj.vy*t
            yaw = obj.heading
        u, v = np.cos(yaw), np.sin(yaw)
        dot, cross = np.abs(c*u+s*v), np.abs(c*v-s*u)
        dx, dy = ox-x, oy-y
        # Include the interval between samples, latency and speed tracking error.
        window = .35+.14*t+np.gradient(times)*.5
        length = obj.length/2+abs(obj.vx*math.cos(obj.heading)+obj.vy*math.sin(obj.heading))*window
        width = obj.width/2+abs(obj.vy*math.cos(obj.heading)-obj.vx*math.sin(obj.heading))*window
        hit = ((np.abs(dx*c+dy*s) <= a+length*dot+width*cross) &
               (np.abs(dy*c-dx*s) <= b+length*cross+width*dot) &
               (np.abs(dx*u+dy*v) <= length+a*dot+b*cross) &
               (np.abs(dy*u-dx*v) <= width+a*cross+b*dot))
        if hit.any():
            first = min(first, float(times[hit.argmax()]))
    return None if math.isinf(first) else first


def split(ref, obstacles, x, y, heading, speed, details):
    other, opposing = [], []
    ego_station = ref.project(x,y,heading)[0]
    for obj in obstacles:
        if not obj.is_vehicle or not all(map(math.isfinite, (obj.x,obj.y,obj.heading,obj.vx,obj.vy,
                                                              obj.width,obj.length))) or min(obj.width,obj.length)<=0:
            other.append(obj)
            continue
        at, d, yaw, distance = ref.project(obj.x, obj.y, obj.heading+math.pi)
        along = obj.vx*math.cos(yaw)+obj.vy*math.sin(yaw)
        if (distance>8 or math.cos(obj.heading-yaw)>-.5 or along>-.1 or
                abs(d) > 7 or abs(at-ego_station) > 125):
            other.append(obj)
            continue
        side = obj.vy*math.cos(yaw)-obj.vx*math.sin(yaw)
        opposing.append((obj,at,d,along,side,yaw))
        dx, dy = obj.x-x, obj.y-y
        gap = math.hypot(dx, dy)
        closing = ((speed*math.cos(heading)-obj.vx)*dx+(speed*math.sin(heading)-obj.vy)*dy)/max(.01,gap)
        details['oncoming'].append(dict(id=obj.id, distance_m=round(gap,2), closing_mps=round(closing,2),
                                        speed_mps=round(math.hypot(obj.vx,obj.vy),2),
                                        heading_deg=round(math.degrees(obj.heading),1),
                                        meet_s=round(gap/closing,2) if closing>.05 else None))
    return other, opposing


def resolve(planner, result, traffic, others, x, y, heading, speed, age, zone_cap, details):
    from left_lattice import Result, angle, boxes_overlap
    cfg, ref, m = planner.cfg, planner.ref, planner.active
    if result.stop or len(result.points)<2 or result.speed_mps<=0:
        return result
    station, d, yaw, _ = ref.project(x,y,heading,planner.progress)
    cap = min(result.speed_mps, zone_cap if zone_cap is not None else math.inf)
    if cap<=0:
        return result
    # The currently measured footprint can differ from the ideal tracking line.
    bx,by=planner.body_center(x,y,heading)
    if any(boxes_overlap(bx,by,heading,cfg.ego_length,cfg.ego_width,o,age,cfg.margin)
           for o,*_ in traffic):
        details.update(choice='emergency',ttc_s=0.)
        return Result('STOP','Measured vehicle envelopes overlap',stop=True)
    path = footprint(cfg,result.points)
    before = m is not None and station < m.depart and abs(d)<.35
    in_lane = (m is not None and not m.direct and station<m.rise_end and
               abs(d)<.35 and abs(angle(heading-yaw))<math.radians(10))
    def evaluate(shape, limit, maneuver):
        times = arrivals(shape[0],speed,limit)
        if maneuver is not None:
            # Use the slower corner speed after entry even if approach is faster.
            at = max(0.,maneuver.depart-station)
            turn = min(limit,cfg.avoid_mps,maneuver.speed_cap)
            if turn < limit:
                times = np.maximum(times, np.interp(at,shape[0],times)+(shape[0]-at)/turn)
            finish = max(0.,maneuver.end-station)
            details['return_s'] = round(float(np.interp(finish,shape[0],times)),2)
            details['avoid_s'] = round(details['return_s']-float(np.interp(at,shape[0],times)),2)
        return conflict(cfg,ref,shape,times,traffic,age)

    ttc = evaluate(path,cap,m)
    details['ttc_s'] = None if ttc is None else round(ttc,2)
    if planner.yielding:
        # Re-evaluate the whole path at nominal and assisted launch speeds.
        # A stopped ego must not make the conflict disappear solely due to its ramp.
        if ttc is None:
            fast = arrivals(path[0],max(speed,.8),cap)
            ttc = conflict(cfg,ref,path,fast,traffic,age)
            details['ttc_s'] = None if ttc is None else round(ttc,2)
        if ttc is not None:
            details['choice']='wait before entry'
            return Result('YIELD','Predicted overlap on restart',stop=True)
        planner.yielding=False
        details['choice']='resume'
        return replace(result,reason='Avoidance corridor clear; resume')
    if ttc is None:
        details['choice'] = 'keep' if m else 'pass in lane'
        return result
    details['reject'].append('keep:predicted SAT')
    # A safe slower trajectory can let the NPC clear before lateral overlap.
    # Do not creep into the opposing lane while a conflict is predicted.
    if not before:
        for factor in (.8,.6):
            slower = cap*factor
            if slower<1. or (speed-slower)/.6>ttc:
                continue
            saved = details.get('return_s'), details.get('avoid_s')
            if evaluate(path,slower,m) is None:
                details['choice']='retime'
                return replace(result,speed_mps=slower,reason='NPC clears before overlap at reduced speed')
            if m:
                details['return_s'],details['avoid_s']=saved
            details['reject'].append(f'{slower:.1f}m/s:SAT')

    if m and not (before and m.depart-station>cfg.max_transition):
        # Compare a direct tangent-continuous merge with shortened returns
        # after the last cone. Never skip static collisions or road constraints.
        end = min(m.path_end or ref.length, ref.length, cfg.observed_end_s or ref.length)
        choices = []
        for span in sorted(set((cfg.min_transition, cfg.max_transition*.65, cfg.max_transition))):
            if not before and station+span < m.end-.2:
                choices.append(('early',replace(m,start=station,depart=station,rise_end=station,
                    hold_end=station,end=station+span,d0=d,slope=math.tan(angle(heading-yaw)),
                    direct=True)))
            if (not m.direct and station < m.hold_end and m.hold_end+span<m.end-.2):
                choices.append(('forward',replace(m,end=m.hold_end+span)))
        feasible = []
        for kind, alt in choices:
            if alt.end>end:
                continue
            samples=planner.samples(station,end,alt.lateral)
            k,bend=planner.curvature(samples)
            reason=None
            if k>cfg.max_curvature:
                reason='curvature'
            elif not planner.road_contains(samples) or (not cfg.adaptive_road and
                    any(abs(row[1])>cfg.max_left+.02 for row in samples)):
                reason='road bounds'
            elif planner.collisions(samples,others,max(speed,cfg.avoid_mps)):
                reason='obstacle'
            if reason:
                details['reject'].append(kind+':'+reason)
                continue
            limit=min(planner.avoidance_speed(samples,k),zone_cap if zone_cap is not None else math.inf)
            # Check speed reachability against the curvature profile, not just its peak.
            if any(max(limit**2,speed**2-2*.6*max(0.,at-station-speed*cfg.reaction_seconds))*curv >
                   cfg.max_lateral_acceleration for at,curv,_ in planner.curvature_profile(samples)):
                details['reject'].append(kind+':lateral acceleration')
                continue
            if planner.steering_rate(samples,max(speed,limit))>cfg.max_steering_rate:
                details['reject'].append(kind+':steering rate')
                continue
            points=[row[2] for row in samples]
            shape=footprint(cfg,points)
            for target in (limit,.8*limit):
                times=arrivals(shape[0],speed,target)
                if conflict(cfg,ref,shape,times,traffic,age) is None:
                    eta=float(np.interp(alt.end-station,shape[0],times))
                    feasible.append((eta+2*bend,eta,kind,alt,points,target))
                    break
                details['reject'].append(kind+':SAT')
        if feasible:
            _,eta,kind,alt,points,target=min(feasible,key=lambda item:item[0])
            planner.active=alt
            planner.active_candidates=[dict(points=points,valid=True,eligible=True,selected=True,
                                            offset=alt.offset,reason=kind)]
            enter=max(0.,alt.depart-station)
            details.update(choice=kind,return_s=round(eta,2),
                           avoid_s=round(eta-float(arrivals(enter,speed,target)),2))
            return Result('RETURN' if alt.direct else ('FOLLOW' if before else 'AVOID_LEFT'),
                          kind+' return clears oncoming vehicle',points,planner.active_candidates,
                          speed_mps=target,offset=alt.offset)

    rejected=[dict(c,valid=False,selected=False,reason='oncoming SAT') if c.get('selected') else c
              for c in result.candidates]
    if before or in_lane:
        if before and not m.entry_checked and cfg.speed_adaptive_candidates:
            # The original long, comfortable transition is not a stop line.
            # Reserve the shortest feasible entry which still permits a normal restart.
            m.entry_checked=True
            end=min(m.path_end or ref.length, cfg.observed_end_s or ref.length, ref.length)
            for span in sorted({cfg.min_transition,12.,14.,16.,20.}):
                depart=m.rise_end-span
                if span<cfg.min_transition or depart<=m.depart+.5 or m.end>end:
                    continue
                trial=replace(m,depart=depart)
                samples=planner.samples(station,end,trial.lateral)
                k,_=planner.curvature(samples)
                limit=planner.avoidance_speed(samples,k)
                if (k>cfg.max_curvature or limit<min(2.,cfg.avoid_mps)
                        or not planner.road_contains(samples)
                        or planner.collisions(samples,others,max(speed,cfg.avoid_mps))):
                    continue
                slow=max(0.,speed**2-limit**2)/(2*cfg.avoidance_approach_deceleration)
                if depart-station<slow+speed*cfg.reaction_seconds+1.:
                    continue
                trial.speed_cap=limit
                planner.active=m=trial
                planner.active_candidates=[dict(points=[row[2] for row in samples],valid=True,
                    eligible=True,selected=True,offset=m.offset,reason='later entry')]
                break
        remaining = m.depart-station
        details['entry_space_m']=round(remaining,2)
        brake = speed*cfg.reaction_seconds+speed**2/(2*cfg.braking_deceleration)
        if remaining>max(1.,brake):
            prefix=planner.samples(station,m.depart,lambda _:0.)
            target=min(cap,math.sqrt(2*.6*max(0.,remaining-1.-speed*cfg.reaction_seconds)))
            pts=[p for _,_,p in prefix]
            shape=footprint(cfg,pts)
            # Avoid balancing low PID torque against gravity just before the
            # stop line. Enter YIELD while there is still forward motion.
            details['approach_target_mps']=round(target,2)
            if (target>=.85 and (remaining>3. or speed>=.45)
                    and planner.road_contains(prefix)
                    and not planner.collisions(prefix,others,max(speed,target))
                    and conflict(cfg,ref,shape,arrivals(shape[0],speed,target),traffic,age) is None):
                details['choice']='yield approach'
                return Result('APPROACH','Approach validated later entry',pts,rejected,speed_mps=target)
        planner.yielding=True
        details['choice']='wait before entry'
        return Result('YIELD','Oncoming vehicle overlaps avoidance; waiting in lane',
                      candidates=rejected,stop=True)
    details['choice']='emergency'
    return Result('STOP','No feasible collision-free return or speed',candidates=rejected,stop=True)
