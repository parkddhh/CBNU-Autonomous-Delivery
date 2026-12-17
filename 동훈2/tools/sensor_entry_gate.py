"""Only the user's explicitly obstacle-free, exact saved entry can skip width."""
import json,math
from pathlib import Path
import numpy as np
from left_lattice import Reference,Result,angle


class SensorEntryGate:
    def __init__(self,points,entry_file):
        self.end=None
        if not entry_file:return
        data=json.loads(Path(entry_file).read_text());entry=np.array(data['points'],dtype=float)
        route=np.array(points,dtype=float)
        if data.get('frame_id')!='map' or data.get('kind')!='prepared_common_entry':raise ValueError('Invalid common entry contract')
        if len(route)<len(entry) or not np.allclose(route[:len(entry)],entry,atol=1e-5,rtol=0):return
        self.reference=Reference(entry.tolist());self.end=self.reference.length
        self.finished=False

    def result(self,planner,x,y,heading,speed):
        if self.end is None or not all(math.isfinite(v) for v in (x,y,heading,speed)):return None
        station,d,theta,distance=self.reference.project(x,y,heading)
        if self.finished:
            if station<1. and distance<.8 and speed<.15 and abs(angle(heading-theta))<math.radians(35):self.finished=False
            else:return None
        if station>=self.end-.2:
            self.finished=True;return None
        if distance>1.5 or abs(angle(heading-theta))>math.radians(45):return None
        planner.progress=station
        samples=planner.samples(station,min(self.end,station+10.),lambda s:0.)
        if len(samples)<2:return None
        return Result('ENTRY','User-declared obstacle-free saved common entry; sensor avoidance starts at road entry',
                      speed_mps=min(planner.cfg.cruise_mps,1.),points=[v[2] for v in samples])
