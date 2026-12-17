"""Keep the reference path and stop for LiDAR occupancy in its approach."""
from collections import deque
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import time

from collision_prefilter import MeasuredReturn, RETURN_CLEARANCE_M
from crossing_route import load_vehicle_route
from entry import EntryLattice
from left_lattice import Obstacle, Result, angle, boxes_overlap
from occupancy import PAD


PROFILE = "lidar_yield_only"
DEMO_OBJECTS = ("Pedestrian", "Vehicle")
CLEAR_SECONDS = .9
VEHICLE_PASS_CLEAR_SECONDS = .28
MAX_SCAN_GAP = .25


@dataclass
class NamedObstacle(Obstacle):
    label: str = ""


class CrossingGate:
    def __init__(self, name, scene, reference):
        self.name = name
        self.label = scene['kind']
        a, self.exit = (p[:2] for p in scene['occupied_segment'])
        dx, dy = (b - c for c, b in zip(a, self.exit))
        self.length = math.hypot(dx, dy)
        self.unit = dx / self.length, dy / self.length
        self.yaw = math.atan2(dy, dx)
        self.center = tuple((x + y) / 2 for x, y in zip(a, self.exit))
        self.width = 1.6 if self.label == 'Pedestrian' else 3.1
        self.min_half_length = .35 if self.label == 'Pedestrian' else 2.45
        self.station, _, _, self.offset = reference.project(*scene['conflict_xy'], None)
        self.yield_approach = scene.get('yield_approach_m', 11.)
        self.ego_stop_gap = float(scene.get('ego_yield_stop_gap_m', 0.))
        if not math.isfinite(self.ego_stop_gap) or self.ego_stop_gap < 0.:
            raise ValueError('Crossing yield stop gap must be finite and non-negative')
        self.npc_route = load_vehicle_route(scene['route']) if self.label == 'Vehicle' and 'route' in scene else None
        self.approach_samples = deque(maxlen=3)
        self.departure_sample = None
        if self.npc_route is not None:
            self.npc_conflict = self.npc_route.project(*scene['conflict_xy'], None)[0]

    def footprint(self, obj):
        if self.label == 'Vehicle':
            # The scene actor can show only one surface to the sensor.
            dims = max(self.min_half_length * 2, min(obj.length, 6.)), max(1.7, min(obj.width, 2.8))
            return dims, self.yaw
        return (obj.length, obj.width), obj.heading

    def approaching(self, objects, scan):
        if self.npc_route is None:
            return False
        stations = [self.npc_station(obj) for obj in objects]
        station = max((s for s in stations if s is not None and s < self.npc_conflict), default=None)
        track = self.approach_samples
        if station is None:
            track.clear()
            return False
        if not track or scan - track[-1][0] > .02:
            if track:
                dt = scan - track[-1][0]
                advance = station - track[-1][1]
                if dt >= MAX_SCAN_GAP or not .06 <= advance <= 5. * dt:
                    track.clear()
            track.append((scan, station))
        return len(track) == 3 and track[-1][1] - track[0][1] >= .32

    def occupied(self, progress, objects, scan, observed_approach):
        gap = self.station - progress
        if self.offset > .8:
            return False
        observed_approach = max(11., observed_approach)
        yield_approach = max(self.yield_approach, observed_approach + 4.)
        if self.npc_route is not None and gap > observed_approach:
            if gap > yield_approach + 4.:
                self.approach_samples.clear()
                return False
            approaching = self.approaching(objects, scan)
            return gap <= yield_approach and approaching
        self.approach_samples.clear()
        if not -2. <= gap <= observed_approach:
            return False
        for obj in objects:
            (length, width), yaw = self.footprint(obj)
            projected = Obstacle(obj.x, obj.y, length, width, yaw)
            if boxes_overlap(*self.center, self.yaw, self.length, self.width, projected, 0., .12):
                return True
        return False

    def past_exit(self, obj):
        dx, dy = obj.x-self.exit[0], obj.y-self.exit[1]
        ux, uy = self.unit
        (length, width), yaw = self.footprint(obj)
        angle_to_axis = yaw-self.yaw
        extent = .5*(length*abs(math.cos(angle_to_axis))+width*abs(math.sin(angle_to_axis)))
        return min(dx*ux+dy*uy-extent-.12, self.width / 2.+.8-abs(dy*ux-dx*uy))

    def npc_station(self, obj):
        if self.npc_route is None or self.offset > .8:
            return None
        station, _, yaw, distance = self.npc_route.project(obj.x, obj.y, None)
        # A LiDAR rectangle's heading can be flipped by 180 degrees.
        heading_error = abs(angle(obj.heading - yaw))
        aligned = min(heading_error, math.pi - heading_error) <= math.radians(25)
        return station if distance <= .75 and aligned else None

    def departing_vehicle(self, objects, scan, *, continuation_only=False):
        if self.npc_route is None or self.offset > .8:
            return None
        previous = self.departure_sample
        if continuation_only and (previous is None or not 0. <= scan - previous[0] < MAX_SCAN_GAP):
            return None
        candidates = []
        for obj in objects:
            station, _, yaw, distance = self.npc_route.project(obj.x, obj.y, None)
            if station < self.npc_conflict + 8. or distance > .75:
                continue
            aligned = abs(angle(obj.heading - yaw))
            full_return = obj.length >= 3. and min(aligned, math.pi - aligned) <= math.radians(25)
            continuous = previous is not None and 0. <= scan - previous[0] < MAX_SCAN_GAP and (
                -1. <= station - previous[1] <= 1. + 5. * (scan - previous[0]))
            if continuous or (full_return and not continuation_only):
                candidates.append((obj, station))
        if not candidates:
            return None
        obj, station = max(candidates, key=lambda candidate: candidate[0].length)
        self.departure_sample = scan, station
        point, yaw = self.npc_route.at(station)
        return obj, point[:2], yaw


class YieldOnlyLattice(EntryLattice):
    def __init__(self, points, config=None, drivable_area=None):
        super().__init__(points, config, drivable_area)
        self.last_scan = None
        self.checked_samples = None
        self.pedestrian_scan = None
        self.pedestrian_centers = ()
        self.previous_pedestrian_centers = ()
        self.clear_since = None
        self.hazard = None
        self.waiting_gate = None
        self.vehicle_exit_confirmed = False
        self.clear_required = CLEAR_SECONDS
        self.gates = []
        path = os.getenv('PORTER_LIDAR_CROSSINGS_FILE')
        if path:
            scenes = json.loads(Path(path).read_text())['scenarios']
            self.gates = [CrossingGate(name, scene, self.ref) for name, scene in scenes.items()]

    def stop(self, reason):
        return Result("STOP", reason, stop=True, diagnostics={"choice": PROFILE})

    def approach_speed(self, free_distance):
        cfg = self.cfg
        reaction, deceleration = cfg.reaction_seconds, cfg.curve_preview_deceleration
        return deceleration * (math.sqrt(reaction**2 + 2 * free_distance / deceleration) - reaction)

    def pedestrian_footprints(self, pedestrians, scan, crossing_occupied):
        dt = math.inf if self.pedestrian_scan is None else scan - self.pedestrian_scan
        if dt < 0. or dt >= .04:
            self.previous_pedestrian_centers = self.pedestrian_centers if .04 <= dt < MAX_SCAN_GAP else ()
            self.pedestrian_centers = tuple((obj.x, obj.y) for obj in pedestrians)
            self.pedestrian_scan = scan
        return [obj if crossing_occupied or any(math.dist((obj.x, obj.y), prior) <= 1.1
                                                for prior in self.previous_pedestrian_centers)
                else MeasuredReturn(obj.x, obj.y, max(.12, obj.length - 2 * PAD),
                                    max(.12, obj.width - 2 * PAD), obj.heading, obj.vx, obj.vy, obj.id)
                for obj in pedestrians]

    def conflicts(self, samples, obstacles, speed, center, heading):
        cfg = self.cfg
        allowance = cfg.step / 2 + .02 if cfg.speed_trial else 0.
        for obstacle in obstacles:
            margin = min(cfg.margin, RETURN_CLEARANCE_M) if isinstance(obstacle, MeasuredReturn) else cfg.margin
            if boxes_overlap(*center, heading, cfg.ego_length, cfg.ego_width,
                             obstacle, 0., margin + allowance):
                return True
        return bool(self.collisions(samples, obstacles, speed))

    def overlaps_passing_returns(self, samples, obstacles, speed):
        cfg = self.cfg
        for i, (station, _, point) in enumerate(samples):
            if i + 1 < len(samples):
                start, end = point, samples[i + 1][2]
            else:
                start, end = samples[max(0, i - 1)][2], point
            yaw = math.atan2(end[1] - start[1], end[0] - start[0])
            center = self.body_center(*point[:2], yaw)
            arrival = min(6., (station - self.progress) / max(speed, 1.))
            if any(boxes_overlap(*center, yaw, cfg.ego_length, cfg.ego_width,
                                 obj, arrival, 0.) for obj in obstacles):
                return True
        return False

    def plan(self, x, y, heading, speed, obstacles, *, now=None, object_age=0., **kwargs):
        now = time.monotonic() if now is None else now
        self.checked_samples = None
        if not 0. <= object_age <= .30:
            self.clear_since = None
            return self.stop("LiDAR yield: no fresh observation")
        scan = now - object_age
        if self.last_scan is None or scan - self.last_scan >= MAX_SCAN_GAP:
            self.clear_since = None
        self.last_scan = scan

        # With an empty avoidance list the existing planner supplies only
        # the reference path, road and steering limits, and normal arrival.
        reference = super().plan(x, y, heading, speed, [], now=now, object_age=object_age, **kwargs)
        reference.diagnostics["choice"] = PROFILE
        if reference.stop:
            self.clear_since = None
            return reference

        cfg = self.cfg
        check_speed = max(speed, reference.speed_mps)
        braking = check_speed * cfg.reaction_seconds + check_speed**2 / (2 * cfg.braking_deceleration)
        stopping_distance = speed * cfg.reaction_seconds + speed**2 / (2 * cfg.braking_deceleration)
        front = max(0., cfg.ego_length / 2 - cfg.tracking_forward_m)
        conflict_clearance = front + cfg.pass_clearance + cfg.margin
        observed_approach = braking + conflict_clearance + max(2., .4 * check_speed)
        end = min(self.ref.length, self.progress + max(10., braking + cfg.pass_clearance + 1.))
        samples = self.samples(self.progress, end, lambda _: 0.)
        center = self.ego_center if self.ego_center is not None else self.body_center(x, y, heading)
        named = {label: [] for label in DEMO_OBJECTS}
        other = []
        for obstacle in obstacles:
            values = (obstacle.x, obstacle.y, obstacle.length, obstacle.width,
                      obstacle.heading, obstacle.vx, obstacle.vy)
            if not all(math.isfinite(v) for v in values) or min(obstacle.length, obstacle.width) <= 0.:
                self.clear_since = None
                return self.stop("LiDAR yield: invalid occupancy geometry")
            named.get(getattr(obstacle, "label", None), other).append(obstacle)
        self.checked_samples = samples
        departing = {}
        pedestrian_gate = None
        pedestrian_free = math.inf
        vehicle_gate = None
        vehicle_free = math.inf
        for gate in self.gates:
            gate_objects = named[gate.label]
            in_crossing_window = (gate is self.waiting_gate
                                  or -6. <= gate.station - self.progress <= max(12., gate.yield_approach))
            # The truck can still be upstream of the initial search window when
            # the crossing clears. Keep the observed departing track until it
            # disappears, while checking both its lane body and measured returns.
            detection = gate.departing_vehicle(gate_objects, scan, continuation_only=not in_crossing_window)
            if detection is not None:
                obj, point, yaw = detection
                departing[id(obj)] = point, yaw
                gate_objects = [obj for obj in gate_objects if id(obj) not in departing]
            # Leave room for the detected turning vehicle's swept body.
            stop_gap = max(conflict_clearance, gate.ego_stop_gap)
            if gate.occupied(self.progress, gate_objects, scan, observed_approach + stop_gap - conflict_clearance):
                free = gate.station - self.progress - stop_gap
                if gate.label == 'Pedestrian':
                    if free < pedestrian_free:
                        pedestrian_gate, pedestrian_free = gate, free
                elif free < vehicle_free:
                    vehicle_gate, vehicle_free = gate, free
        if vehicle_gate is not None and vehicle_free <= max(.5, stopping_distance):
            self.waiting_gate = vehicle_gate
            self.hazard = vehicle_gate.label
            self.vehicle_exit_confirmed = False
            self.clear_since = None
            return self.stop(f"LiDAR yield: Vehicle occupying {vehicle_gate.name} crossing")
        if self.waiting_gate is not None:
            gate = self.waiting_gate
            exited = bool(departing) if gate.npc_route is not None else any(
                gate.past_exit(obj) >= 0. for obj in named[gate.label])
            if not exited:
                return self.stop(f"LiDAR yield: waiting for {gate.label} beyond the {gate.name} crossing")
            self.waiting_gate = None
            self.clear_required = .35
        passing_returns = []
        if departing:
            if self.hazard == 'Vehicle':
                self.vehicle_exit_confirmed = True
            # The matching MGeo lane anchors the model when its observed center
            # slides across a visible surface. Also check the observation where it was measured.
            bodies = []
            for obj in named['Vehicle']:
                if id(obj) in departing:
                    point, yaw = departing[id(obj)]
                    bodies.append(MeasuredReturn(*point, 4.90, 2.18, yaw, obj.vx, obj.vy, obj.id))
                    passing_returns.append(MeasuredReturn(obj.x, obj.y, max(.12, obj.length - 2 * PAD),
                                                          max(.12, obj.width - 2 * PAD), yaw,
                                                          obj.vx, obj.vy, obj.id))
            for label, group in named.items():
                remaining = []
                for obj in group:
                    if id(obj) in departing:
                        continue
                    length, width = max(.12, obj.length - 2 * PAD), max(.12, obj.width - 2 * PAD)
                    if length <= 1.7 and any(boxes_overlap(obj.x, obj.y, obj.heading,
                                                          length, width, body, 0., .60) for body in bodies):
                        passing_returns.append(MeasuredReturn(obj.x, obj.y, length, width, obj.heading,
                                                              obj.vx, obj.vy, obj.id))
                    else:
                        remaining.append(obj)
                named[label] = remaining
            named['Vehicle'].extend(bodies)
            actual_overlap = any(boxes_overlap(*center, heading, cfg.ego_length, cfg.ego_width,
                                               obj, 0., 0.) for obj in passing_returns)
            if actual_overlap or (
                self.collisions(samples, passing_returns, check_speed)
                and self.overlaps_passing_returns(samples, passing_returns, check_speed)
            ):
                self.hazard = 'Vehicle'
                self.clear_since = None
                return self.stop('LiDAR yield: Vehicle returns overlap the truck path')

        # A new label outside a crossing adds its measured footprint immediately.
        # Apply the larger pedestrian envelope once a fresh second scan corroborates it.
        pedestrians = self.pedestrian_footprints(named.pop('Pedestrian'), scan, pedestrian_gate is not None)
        pedestrian_hits = self.collisions(samples, pedestrians, check_speed)
        if pedestrian_hits:
            pedestrian_free = min(pedestrian_free, pedestrian_hits[0] - self.progress - cfg.pass_clearance)
        if self.conflicts([], pedestrians, speed, center, heading) or pedestrian_free <= max(.5, stopping_distance):
            self.waiting_gate = pedestrian_gate
            self.hazard = 'Pedestrian'
            self.vehicle_exit_confirmed = False
            self.clear_since = None
            self.clear_required = CLEAR_SECONDS
            return self.stop('LiDAR yield: Pedestrian inside stopping distance')
        if math.isfinite(pedestrian_free):
            cap = self.approach_speed(pedestrian_free)
            if cap < reference.speed_mps:
                reference.speed_mps = cap
                reference.reason = f'Pedestrian approach ({pedestrian_free:.1f} m available)'

        vehicles = named['Vehicle']
        vehicle_hits = self.collisions(samples, vehicles, check_speed)
        if vehicle_hits:
            vehicle_free = min(vehicle_free, vehicle_hits[0] - self.progress - cfg.pass_clearance)
        if self.conflicts([], vehicles, speed, center, heading) or vehicle_free <= max(.5, stopping_distance):
            self.waiting_gate = vehicle_gate
            self.hazard = 'Vehicle'
            self.vehicle_exit_confirmed = False
            self.clear_since = None
            self.clear_required = CLEAR_SECONDS
            return self.stop('LiDAR yield: Vehicle inside stopping distance')
        if math.isfinite(vehicle_free):
            cap = self.approach_speed(vehicle_free)
            if cap < reference.speed_mps:
                reference.speed_mps = cap
                reference.reason = f'Vehicle approach ({vehicle_free:.1f} m available)'

        measured = [obj for obj in other if isinstance(obj, MeasuredReturn)]
        obstacles = [obj for obj in other if not isinstance(obj, MeasuredReturn)]
        if self.conflicts(samples, obstacles, check_speed, center, heading):
            self.hazard = 'occupancy'
            self.vehicle_exit_confirmed = False
            self.clear_since = None
            self.clear_required = CLEAR_SECONDS
            return self.stop('LiDAR yield: occupancy in the reference corridor')

        measured_hits = self.collisions(samples, measured, check_speed, straight_measured_sweep=True)
        free = measured_hits[0] - self.progress - cfg.pass_clearance if measured_hits else math.inf
        if self.conflicts([], measured, speed, center, heading) or free <= max(.5, stopping_distance):
            self.hazard = 'occupancy'
            self.vehicle_exit_confirmed = False
            self.clear_since = None
            self.clear_required = CLEAR_SECONDS
            return self.stop('LiDAR yield: measured occupancy inside stopping distance')
        if math.isfinite(free):
            reference.speed_mps = min(reference.speed_mps, self.approach_speed(free))
            reference.reason = f'Measured occupancy approach ({free:.1f} m available)'

        if self.hazard == 'Vehicle' and self.vehicle_exit_confirmed:
            if self.clear_since is None:
                self.clear_since = scan
            if scan - self.clear_since < VEHICLE_PASS_CLEAR_SECONDS:
                return self.stop("LiDAR yield: confirming clear path after Vehicle")
            self.hazard = None
            self.vehicle_exit_confirmed = False
            self.clear_since = None
            self.clear_required = CLEAR_SECONDS
        if self.hazard is not None:
            if speed >= .10:
                self.clear_since = None
            elif self.clear_since is None:
                self.clear_since = scan
            if self.clear_since is None or scan - self.clear_since < self.clear_required:
                return self.stop(f"LiDAR yield: waiting for clear corridor after {self.hazard}")
            self.hazard = None
            self.clear_required = CLEAR_SECONDS
        return reference
