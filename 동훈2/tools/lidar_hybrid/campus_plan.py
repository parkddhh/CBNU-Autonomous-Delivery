"""Find unsurveyed, directionally reachable roads in the Chungbuk MGeo map."""
from functools import lru_cache
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from left_lattice import Config, LeftLattice
from lidar_hybrid.porter_geometry import MAX_CURVATURE
from mgeo_routing import Router, length, load_links

ROOT = Path(__file__).resolve().parents[2]
MAP = ROOT / 'map_data/chungbuk_uni'
SPACING = 1.


class CampusPlan:
    def __init__(self):
        overlay = json.loads((MAP/'junction_connections.json').read_text())
        self.outside = set(overlay['campus_contract']['outside_links'])
        self.router = Router([link for link in load_links(MAP) if link['idx'] not in self.outside])
        self.rejected_turns = {}
        self.samples = {}
        for idx, link in self.router.links.items():
            points = np.asarray(link['points'])
            tangent = np.diff(points[:, :2], axis=0)
            distances = np.linalg.norm(tangent, axis=1)
            use = distances > 1e-6
            tang = tangent[use] / distances[use, None]
            station = np.r_[0., np.cumsum(distances[use])]
            stations = np.r_[np.arange(0., station[-1], SPACING), station[-1]]
            segment = np.searchsorted(station[1:], stations, side='right').clip(max=len(tang)-1)
            offset = stations - station[segment]
            xy = points[:-1, :2][use][segment] + offset[:, None]*tang[segment]
            self.samples[idx] = (xy, tang[segment], stations)

    def coverage(self, poses):
        xy = poses[:, :2, 3]
        heading = poses[:, :2, 0]
        tree = cKDTree(xy)
        result = {}
        for idx, (road, tangent, at) in self.samples.items():
            # MGeo follows the GNSS reference. Convert XY at each sample to
            # the LiDAR mount reference used by the survey activation test.
            sensor = road + .211*tangent + .133*tangent[:, ::-1]*[1., -1.]
            nearby = tree.query_ball_point(sensor, 1.75)
            seen = np.array([bool(ids) and np.any(heading[ids] @ direction > .94)
                             for ids, direction in zip(nearby, tangent, strict=True)])
            result[idx] = (seen, float(np.sum(np.diff(at)*seen[:-1]*seen[1:])))
        return result

    def start_match(self, xy, heading):
        best = None
        direction = np.array([math.cos(heading), math.sin(heading)])
        for idx, link in self.router.links.items():
            points = np.asarray(link['points'])[:, :2]
            delta = np.diff(points, axis=0)
            lengths = np.linalg.norm(delta, axis=1)
            usable = lengths > 1e-6
            iis = np.flatnonzero(usable)
            if not len(iis):
                continue
            start, segment, size = points[:-1][usable], delta[usable], lengths[usable]
            agreement = segment @ direction / size
            t = ((np.asarray(xy)-start)*segment).sum(axis=1)/size**2
            t = np.clip(t, 0., 1.)
            projected = start + t[:, None]*segment
            gap = np.linalg.norm(projected-xy, axis=1)
            score = np.where(agreement >= .65, gap+.5*(1-agreement), np.inf)
            local = int(np.argmin(score))
            if not np.isfinite(score[local]) or gap[local] > 2.:
                continue
            if best is None or score[local] < best[0]:
                point = projected[local]
                best = (score[local], dict(link_id=idx, segment_index=int(iis[local]),
                                           fraction=float(t[local]), x=float(point[0]), y=float(point[1]),
                                           distance_m=float(gap[local])))
        if best is None:
            raise ValueError('No MGeo road matches the stationary survey pose and heading')
        return best[1]

    def match_at(self, idx, target):
        points = self.router.links[idx]['points']
        travelled = 0.
        for i, (a, b) in enumerate(zip(points, points[1:])):
            span = math.dist(a[:2], b[:2])
            if span and travelled+span >= target-1e-6:
                fraction = np.clip((target-travelled)/span, 0., 1.)
                return dict(link_id=idx, segment_index=i, fraction=float(fraction))
            travelled += span
        raise ValueError(f'Invalid survey station on {idx}')

    @lru_cache(maxsize=16384)
    def between(self, start, end):
        try:
            edges = tuple(self.router.node_route(start, end))
        except ValueError:
            return None
        return sum(self.samples[k][2][-1] for k in edges), edges

    def junction_exit(self, ids, goal):
        """Continue a survey leg through an unambiguous mapped junction."""
        last = ids[-1]
        extension = []
        if not last.startswith('JUNCTION_'):
            exits = self.router.graph.get(self.router.links[last]['to_node_idx'], ())
            connectors = [idx for _, idx, _ in exits if idx.startswith('JUNCTION_')]
            if len(connectors) != 1 or connectors[0] in ids:
                return [], goal
            last = connectors[0]
            extension.append(last)
        exits = self.router.graph.get(self.router.links[last]['to_node_idx'], ())
        if len(exits) != 1:
            return [], goal
        _, road, total = exits[0]
        if road in ids or road.startswith('JUNCTION_') or total < 5.:
            return [], goal
        # Keep junction geometry and stop-line rules intact. Place the next
        # survey stop on the outgoing road instead of at the approach line.
        return [*extension, road], self.match_at(road, min(8., total-1.2))

    def next_route(self, xy, heading, poses, attempted):
        self.rejected_turns.clear()
        coverage = self.coverage(poses)
        start = self.start_match(xy, heading)
        route = self.usable_route(start, coverage, attempted)
        if route is None:
            return None, coverage

        # Keep closely spaced survey destinations in one drive. The map and
        # Drive still process every road and stop line in the combined path.
        # An artificial end of path before the next road forces a new start
        # from rest and has caused rollback on the grades here.
        reserved = dict(attempted)
        targets = [route['target_link']]
        for _ in range(2):
            reserved.update(dict.fromkeys(targets, 2))
            following = self.usable_route(route['goal'], coverage, reserved)
            if (following is None or following['length_m'] > 120.
                    or set(route['link_ids']) & set(following['link_ids'][1:])
                    or math.dist(route['points'][-1], following['points'][0]) > .001):
                break
            combined = route['points'] + following['points'][1:]
            violation = self.curvature_violation(combined)
            if violation:
                self.rejected_turns[f"{targets[-1]} -> {following['target_link']}"] = violation
                break
            targets.append(following['target_link'])
            route['link_ids'].extend(following['link_ids'][1:])
            route['points'] = combined
            route['length_m'] += following['length_m']
            route['goal'] = following['goal']
        route['target_links'] = targets
        return route, coverage

    @staticmethod
    def curvature_violation(points):
        # Reuse the Lattice reference smoothing, sampling and curvature check.
        planner = LeftLattice(points, Config(speed_trial=True, speed_adaptive_candidates=True,
                                             max_curvature=MAX_CURVATURE))
        samples = planner.samples(0., planner.ref.length, lambda _: 0.)
        profile = planner.curvature_profile(samples)
        peak = max(profile, key=lambda entry: entry[1], default=None)
        if peak is not None and peak[1] > MAX_CURVATURE:
            return {'station_m': round(peak[0], 2), 'required_radius_m': round(1./peak[1], 2),
                    'steering_limit_radius_m': round(1./MAX_CURVATURE, 2)}
        return None

    def usable_route(self, start, coverage, attempted):
        considered = dict(attempted)
        while (route := self.route_to_uncovered(start, coverage, considered)) is not None:
            violation = self.curvature_violation(route['points'])
            if violation and route['junction_extended']:
                unextended = self.route_to_uncovered(start, coverage, considered, extend_junction=False)
                if unextended is not None and not self.curvature_violation(unextended['points']):
                    return unextended
            if not violation:
                return route
            self.rejected_turns[route['target_link']] = violation
            considered[route['target_link']] = 2
        return None

    def route_to_uncovered(self, start, coverage, attempted, *, extend_junction=True):
        a = self.router.links[start['link_id']]
        _, _, tail, offset = self.router.split(start)
        origin = a['to_node_idx']
        choices = []
        for idx, (seen, covered) in coverage.items():
            total = self.samples[idx][2][-1]
            missing = total-covered
            if missing < min(2., total*.25) or attempted.get(idx, 0) >= 2:
                continue
            link = self.router.links[idx]
            target = max(.75*total, total-1.2)
            goal = self.match_at(idx, target)
            middle = self.between(origin, link['from_node_idx'])
            further = self.between(link['to_node_idx'], origin)
            if idx == a['idx'] and target-offset >= 3.:
                route_ids, cost = [idx], target-offset
            elif middle is not None and further is not None:
                dist, via = middle
                route_ids = [a['idx'], *via, idx]
                cost = self.samples[a['idx']][2][-1]-offset+dist+target
            else:
                continue
            if cost < 3.:
                continue
            # Treat a repeated link as a separate pass to avoid ambiguity
            # in reference projection where the route joins itself again.
            if len(set(route_ids)) != len(route_ids):
                continue
            score = cost / max(3., min(missing, 80.))
            choices.append((score, cost, idx, route_ids, goal))
        if not choices:
            return None
        _, _, target, ids, goal = min(choices)
        end, head, _, _ = self.router.split(goal)
        if len(ids) == 1:
            points = tail[:goal['segment_index']-start['segment_index']+1] + [end]
        else:
            points = list(tail)
            for idx in ids[1:-1]:
                self.router.append_connected(points, self.router.links[idx]['points'])
            self.router.append_connected(points, head)
        extension, exit_goal = self.junction_exit(ids, goal) if extend_junction else ([], goal)
        if extension:
            _, _, rest, _ = self.router.split(goal)
            self.router.append_connected(points, rest)
            for idx in extension[:-1]:
                self.router.append_connected(points, self.router.links[idx]['points'])
            _, exit_head, _, _ = self.router.split(exit_goal)
            self.router.append_connected(points, exit_head)
            ids += extension
            goal = exit_goal
        clean = [points[0]]
        for p in points[1:]:
            if math.dist(clean[-1], p) > 1e-7:
                clean.append(p)
        return dict(status='ok', frame_id='map', target_link=target, link_ids=ids,
                    length_m=length(clean), start=start, goal=goal, points=clean,
                    junction_extended=bool(extension))
