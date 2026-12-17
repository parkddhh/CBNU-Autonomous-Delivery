"""Directed MGeo routing with partial first/last links. No ROS dependency."""
import heapq
import hashlib
import itertools
import math
import json
import os
import sys
from collections import defaultdict
from pathlib import Path

sys.path.append(str(Path(__file__).resolve().parents[1]/'tools'))
from vehicle_path_overrides import apply_vehicle_paths


def load_links(map_dir, *, vehicle_path=False):
    """Read original map and user-approved additional road connections."""
    map_dir = Path(map_dir)
    links = json.loads((map_dir/'link_set.json').read_bytes())
    custom = map_dir/'custom_link_set.json'
    if custom.exists():
        additions = json.loads(custom.read_bytes())
        replacements = {link['replaces_link_id'] for link in additions if link.get('replaces_link_id')}
        original_ids = {link['idx'] for link in links}
        if replacements - original_ids:
            raise ValueError('Custom link replaces an unknown original link')
        links = [link for link in links if link['idx'] not in replacements] + additions
    overlay_file = map_dir/'junction_connections.json'
    if overlay_file.exists():
        overlay = json.loads(overlay_file.read_bytes())
        fingerprint = hashlib.sha256(json.dumps(links, sort_keys=True).encode()).hexdigest()
        if overlay.get('version') != 1 or overlay.get('base_sha256') != fingerprint:
            raise ValueError('Junction overlay is stale; regenerate it for the current map')
        links = overlay['links']
    ids = [link['idx'] for link in links]
    if len(ids) != len(set(ids)):
        raise ValueError('Duplicate IDs in original/custom MGeo links')
    return apply_vehicle_paths(map_dir, links) if vehicle_path else links


def save_route(path, record):
    """Save JSON metadata and an xyz text file; unavailable routes have no points."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix('.json.tmp')
    temporary.write_text(json.dumps(record, indent=2)+'\n')
    os.replace(temporary, path)
    text_path = path.with_suffix('.txt')
    temporary = text_path.with_suffix('.txt.tmp')
    temporary.write_text(''.join(f'{p[0]:.9f} {p[1]:.9f} {p[2]:.9f}\n' for p in record['points']))
    os.replace(temporary, text_path)


def nearest_road(links, x, y):
    best = None
    for link in links:
        if link.get('lazy_init'):
            continue
        for index, (a, b) in enumerate(zip(link['points'], link['points'][1:])):
            dx, dy = b[0] - a[0], b[1] - a[1]
            length2 = dx * dx + dy * dy
            fraction = max(0., min(1., ((x-a[0])*dx + (y-a[1])*dy) / length2)) if length2 else 0.
            px, py = a[0] + fraction * dx, a[1] + fraction * dy
            distance = math.hypot(x-px, y-py)
            if best is None or distance < best['distance_m']:
                best = dict(link_id=link['idx'], segment_index=index, fraction=fraction,
                            x=px, y=py, distance_m=distance,
                            road_heading=math.atan2(dy, dx))
    if best is None:
        raise ValueError('Map has no road segments')
    return best


def length(points):
    return sum(math.dist(a[:2], b[:2]) for a, b in zip(points, points[1:]))


ROUTING_ALGORITHMS = ('dijkstra', 'astar', 'bellman-ford')


class Router:
    def __init__(self, links, *, algorithm='dijkstra'):
        if algorithm not in ROUTING_ALGORITHMS:
            raise ValueError(f'Unknown routing algorithm: {algorithm}')
        self.algorithm = algorithm
        self.last_expanded_nodes = 0
        self.links = {link['idx']: link for link in links if not link.get('lazy_init')}
        self.graph = {}
        for link in self.links.values():
            if len(link['points']) < 2:
                raise ValueError(f"Missing geometry: {link['idx']}")
            self.graph.setdefault(link['from_node_idx'], []).append(
                (link['to_node_idx'], link['idx'], length(link['points'])))
        self.node_xy = {}
        self.heuristic_scale = 0.
        if algorithm == 'astar':
            coordinates = defaultdict(list)
            for link in self.links.values():
                coordinates[link['from_node_idx']].append(link['points'][0][:2])
                coordinates[link['to_node_idx']].append(link['points'][-1][:2])
            self.node_xy = {
                node: tuple(sum(axis) / len(points) for axis in zip(*points))
                for node, points in coordinates.items()
            }
            # Some connected links have slightly different endpoint coordinates.
            # Scale the heuristic so its change across any edge is at most that edge's cost.
            scale = 1.
            for node, edges in self.graph.items():
                for target, _, weight in edges:
                    chord = math.dist(self.node_xy[node], self.node_xy[target])
                    if chord > 0.:
                        scale = min(scale, weight / chord)
            self.heuristic_scale = scale

    def node_route(self, start, goal):
        self.last_expanded_nodes = 0
        if start == goal:
            self.last_expanded_nodes = 1
            return []
        if self.algorithm == 'bellman-ford':
            return self.bellman_ford(start, goal)
        goal_xy = self.node_xy.get(goal)
        def estimate(node):
            xy = self.node_xy.get(node)
            return self.heuristic_scale * math.dist(xy, goal_xy) if xy is not None and goal_xy is not None else 0.

        counter = itertools.count()
        queue = [(estimate(start), next(counter), start, 0.)]
        distances, previous = {start: 0.}, {}
        while queue:
            _, _, node, cost = heapq.heappop(queue)
            if cost != distances[node]:
                continue
            self.last_expanded_nodes += 1
            if node == goal:
                return self.rebuild_route(start, goal, previous)
            for target, link_id, weight in self.graph.get(node, []):
                new_cost = cost + weight
                if new_cost < distances.get(target, math.inf):
                    distances[target] = new_cost
                    previous[target] = node, link_id
                    heapq.heappush(queue, (new_cost + estimate(target), next(counter), target, new_cost))
        raise ValueError('No directed route to destination. Choose another road/direction.')

    def bellman_ford(self, start, goal):
        """Relax the directed road links until all reachable costs converge."""
        distances, previous = {start: 0.}, {}
        for _ in range(len(self.links)):
            changed = False
            for node, edges in self.graph.items():
                if node not in distances:
                    continue
                self.last_expanded_nodes += 1
                for target, link_id, weight in edges:
                    cost = distances[node] + weight
                    if cost < distances.get(target, math.inf):
                        distances[target] = cost
                        previous[target] = node, link_id
                        changed = True
            if not changed:
                break
        if goal not in previous:
            raise ValueError('No directed route to destination. Choose another road/direction.')
        return self.rebuild_route(start, goal, previous)

    @staticmethod
    def rebuild_route(start, goal, previous):
        route = []
        while goal != start:
            goal, link_id = previous[goal]
            route.append(link_id)
        return route[::-1]

    def split(self, match):
        points = self.links[match['link_id']]['points']
        i, t = match['segment_index'], match['fraction']
        a, b = points[i], points[i+1]
        point = [a[k] + t*(b[k]-a[k]) for k in range(3)]
        before, after = points[:i+1] + [point], [point] + points[i+1:]
        return point, before, after, length(before)

    def plan(self, start_xy, goal, max_snap=20.):
        self.last_expanded_nodes = 0
        start = nearest_road(list(self.links.values()), *start_xy)
        if start['distance_m'] > max_snap:
            raise ValueError(f"GPS is {start['distance_m']:.1f} m from road (limit {max_snap:g} m)")
        start_point, _, tail, start_offset = self.split(start)
        goal_point, head, _, goal_offset = self.split(goal)
        first, last = self.links[start['link_id']], self.links[goal['link_id']]
        if first['idx'] == last['idx'] and goal_offset >= start_offset:
            route_ids = [first['idx']]
            points = [start_point] + first['points'][start['segment_index']+1:goal['segment_index']+1] + [goal_point]
        else:
            middle = self.node_route(first['to_node_idx'], last['from_node_idx'])
            route_ids = [first['idx']] + middle + [last['idx']]
            points = list(tail)
            for link_id in middle:
                self.append_connected(points, self.links[link_id]['points'])
            self.append_connected(points, head)
        clean = []
        for p in points:
            if not clean or math.dist(clean[-1], p) > 1e-7:
                clean.append(list(p))
        return dict(status='ok', frame_id='map', start=start, goal=goal,
                    routing_algorithm=self.algorithm, graph_expanded_nodes=self.last_expanded_nodes,
                    link_ids=route_ids, length_m=length(clean), points=clean)

    @staticmethod
    def append_connected(points, extension):
        if math.dist(points[-1][:2], extension[0][:2]) > 1.:
            raise ValueError('Connected link geometries have a gap greater than 1 m')
        points.extend(extension)
