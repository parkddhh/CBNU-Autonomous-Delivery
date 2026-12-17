"""Recheck the recorded approach near the stop and inject corridor hazards offline."""
from collections import Counter
import json
import math
from pathlib import Path
import sys

import numpy as np

from core import ROOT
from entry import EntryLattice
from left_lattice import Config, Obstacle


def config():
    return Config(ego_length=5.23, ego_width=1.9, tracking_forward_m=2.178,
                  tracking_left_m=-.125, max_curvature=math.tan(math.radians(36.25))/2.7,
                  transition=10., min_transition=10., max_transition=24., cruise_mps=5/3.6,
                  avoid_mps=5/3.6, planning_distance_limit_m=90., speed_adaptive_candidates=True,
                  speed_trial=True,follow_lead_vehicle=True,reference_preview_uses_ego_speed=True,
                  reference_lateral_acceleration=.8)


def run(folder):
    route = json.loads((folder/"actual_route.json").read_text())["points"]
    planner = EntryLattice(route, config())
    assert planner.entry is not None
    log = ROOT/"validation/hybrid/preview.tvKwqV/objects.jsonl"
    rows = []
    last_gps = None
    last_stamp = None
    with log.open() as file:
        for row in map(json.loads,file):
            stamp = row["stamp"]/1e9
            if not 1797335175 <= stamp <= 1797335205:
                continue
            pose = np.asarray(row["pose"])
            gps = pose[:3,3] + pose[:3,:3] @ np.array([-.211,-.133,-1.622])
            speed = 0. if last_stamp is None else math.dist(gps[:2],last_gps)/(stamp-last_stamp)
            last_gps,last_stamp = gps[:2],stamp
            heading = math.atan2(pose[1,0],pose[0,0])
            if row["stop"]:
                rows.append(dict(stamp=stamp, stop=True, reason=row["stop"], state="INPUT_STOP"))
                continue
            obs = []
            for i,x,y,yaw,l,w in row["envelopes"]:
                # Envelope log does not contain Z. Keep all the XY occupancy
                # here, including boxes the live road-altitude gate may reject.
                obs.append(Obstacle(x,y,l,w,math.radians(yaw),id=i))
            result = planner.plan(*gps[:2],heading,speed,obs,now=stamp)
            rows.append(dict(stamp=stamp,state=result.state,stop=result.stop,reason=result.reason,
                             speed_kmh=result.speed_mps*3.6,offset=result.offset))
    assert rows
    assert any(r["state"]=="ENTRY" for r in rows)
    assert all(r["offset"]==0. for r in rows if "offset" in r)

    test = EntryLattice(route,config())
    s=3.4
    p,h=test.ref.at(s)
    def obstacle_at(offset):
        q,t=test.ref.at(s+offset)
        x,y=test.body_center(*q[:2],t)
        return Obstacle(x,y, .8,.8,id=1)
    close = test.plan(*p[:2],h,0.,[obstacle_at(1.)])
    assert close.stop
    x,y=test.body_center(*p[:2],h)
    assert test.plan(*p[:2],h,0.,[Obstacle(x,y,.6,.6)]).stop
    ahead = test.plan(*p[:2],h,.8,[obstacle_at(7.)])
    assert not ahead.stop and ahead.state=="ENTRY" and len(ahead.points)>1
    p,h=test.ref.at(test.entry_join+.15)
    on_road=test.plan(*p[:2],h,0.,[])
    assert on_road.state!="ENTRY" and test.entry_finished
    shifted = [list(p) for p in route]
    shifted[0][0]+=.01
    assert EntryLattice(shifted,config()).entry is None

    report=dict(frames=len(rows),states=dict(Counter(r["state"] for r in rows)),
                stops=sum(r["stop"] for r in rows), last=rows[-1],
                near_obstacle=close.reason, distant_obstacle=ahead.reason,
                handoff_state=on_road.state)
    (folder/"replay.json").write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2))


if __name__=="__main__":
    run(Path(sys.argv[1]))
