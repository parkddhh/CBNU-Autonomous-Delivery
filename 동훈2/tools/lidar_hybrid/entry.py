"""Follow the saved common entry while checking its actual driving corridor."""
import json
import math
from pathlib import Path

import numpy as np

from collision_prefilter import PrefilteredLattice
from left_lattice import Reference, Result, angle, boxes_overlap

ENTRY = Path(__file__).resolve().parents[2] / "routes" / "common_entry_prepared.json"


class EntryLattice(PrefilteredLattice):
    """Limit avoidance planning to the road after the verified entry join."""

    def __init__(self, points, config=None, drivable_area=None):
        super().__init__(points, config, drivable_area)
        self.entry = None
        self.entry_finished = False
        self.ego_center = None
        try:
            saved = json.loads(ENTRY.read_text())
            prefix = np.asarray(saved["points"], dtype=float)
        except (OSError, ValueError, TypeError, KeyError):
            return
        if (saved.get("frame_id") != "map" or saved.get("kind") != "prepared_common_entry"
                or saved.get("target_link") != "LINK94" or len(prefix) < 2
                or len(points) <= len(prefix) or prefix.shape != (len(prefix), 3)
                or not np.allclose(np.asarray(points[:len(prefix)]), prefix, atol=1e-5, rtol=0)):
            return
        self.entry = Reference(prefix.tolist())
        join = prefix[-1]
        self.entry_join = self.ref.project(join[0], join[1], None, self.entry.length)[0]

    def plan(self, x, y, heading, speed, obstacles, *args, **kwargs):
        result = self.entry_plan(x, y, heading, speed, obstacles)
        if result is not None:
            return result
        return super().plan(x, y, heading, speed, obstacles, *args, **kwargs)

    def entry_plan(self, x, y, heading, speed, obstacles):
        if self.entry is None or self.entry_finished:
            return None
        if not all(math.isfinite(v) for v in (x, y, heading, speed)):
            return Result("STOP", "Invalid ego state on common entry", stop=True)
        entry_at, _, tangent, distance = self.entry.project(x, y, heading)
        if distance > 1.5 or abs(angle(heading - tangent)) > math.radians(45):
            return None
        if entry_at >= self.entry.length - .03:
            point, tangent = self.entry.at(self.entry.length)
            along = (x-point[0])*math.cos(tangent) + (y-point[1])*math.sin(tangent)
            if along >= 0:
                self.entry_finished = True
                return None
        cfg = self.cfg
        s, _, _, _ = self.ref.project(x, y, heading, entry_at)
        if s > self.entry_join + .25:
            self.entry_finished = True
            return None

        self.active = None
        self.active_candidates = []
        self.progress = s
        self.sample_geometry_cache.clear()
        for o in obstacles:
            dimensions = (o.x, o.y, o.heading, o.length, o.width, o.vx, o.vy)
            if not all(math.isfinite(v) for v in dimensions) or min(o.length, o.width) <= 0:
                return Result("STOP", "Invalid obstacle state on common entry", stop=True)
        # Keep the truck's actual footprint checked while it converges to
        # the reference. The same margins apply to both pose and path.
        margin = cfg.margin + (cfg.step / 2 + .02 if cfg.speed_trial else 0.)
        px, py = self.ego_center if self.ego_center is not None else self.body_center(x, y, heading)
        occupied = next((o for o in obstacles if boxes_overlap(
            px, py, heading, cfg.ego_length, cfg.ego_width, o, 0., margin
        )), None)
        if occupied is not None:
            dx, dy = occupied.x - px, occupied.y - py
            forward = dx*math.cos(heading) + dy*math.sin(heading)
            lateral = -dx*math.sin(heading) + dy*math.cos(heading)
            detail = f"object={occupied.id} forward={forward:.2f}m lateral={lateral:.2f}m"
            return Result("STOP", f"Common entry: occupied actual vehicle footprint ({detail})", stop=True)

        v = max(0., speed)
        braking = v * cfg.reaction_seconds + v*v/(2*cfg.braking_deceleration)
        # A short fixed-reference preview is enough for the 5 km/h entry.
        # Near LINK94 it includes the verified continuation of the route.
        lookahead = max(10., braking + cfg.pass_clearance + 1.)
        end = min(self.ref.length, s+lookahead)
        samples = self.samples(s,end,lambda _:0.)
        hits = self.collisions(samples, obstacles, max(v, cfg.cruise_mps))
        cap = cfg.cruise_mps
        if hits:
            stop_at = hits[0] - cfg.pass_clearance
            free = stop_at - s
            if free <= max(braking, .5):
                return Result("STOP", f"Common entry: occupied reference {hits[0]-s:.1f} m ahead", stop=True)
            t = cfg.reaction_seconds
            a = cfg.braking_deceleration
            cap = min(cap, a*(math.sqrt(t*t+2*free/a)-t))
            samples = self.samples(s,stop_at,lambda _:0.)
        if len(samples)<2 or self.curvature(samples)[0] > cfg.max_curvature:
            return Result("STOP", "Common entry: reference exceeds steering limit", stop=True)
        cap = min(cap,self.reference_speed_limit(samples,v))
        if cap <= .01:
            return Result("STOP", "Common entry: no safe forward speed", stop=True)
        detail = f"GNSS common entry {entry_at:.1f}/{self.entry.length:.1f} m to LINK94"
        if hits:
            detail += f"; reserving space for occupancy {hits[0]-s:.1f} m ahead"
        return Result("ENTRY", detail, points=[p for _, _, p in samples], speed_mps=cap)
