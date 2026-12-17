"""Join an explicitly prepared common entry to existing directed MGeo routing."""
import hashlib
import json
import math
from pathlib import Path
import sys


from mgeo_routing import nearest_road, length


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True).encode()).hexdigest()


class EntryRouter:
    def __init__(self, router, entry_file, map_dir):
        self.base = router
        self.links = router.links
        self.entry_file = Path(entry_file)
        self.entry = json.loads(self.entry_file.read_text())
        data = self.entry
        if data.get('kind') != 'prepared_common_entry' or data.get('version') != 1 or data.get('frame_id') != 'map':
            raise ValueError('Unsupported common entry file; run prepare_common_entry.py')
        if data.get('map_dir') != str(Path(map_dir).resolve()):
            raise ValueError('Common entry belongs to another map')
        if hashlib.sha256(Path(data['source_file']).read_bytes()).hexdigest() != data.get('source_sha256'):
            raise ValueError('Clicked entry changed; regenerate the prepared curve before use')
        road = self.links.get(data.get('target_link'))
        if road is None or digest(road) != data.get('target_link_sha256'):
            raise ValueError('Entry road geometry changed; regenerate the prepared curve')
        points = data.get('points', [])
        if len(points) < 3 or any(len(p) != 3 or not all(isinstance(v,(int,float)) and math.isfinite(v) for v in p) for p in points):
            raise ValueError('Invalid common entry geometry')
        if any(not 0.000001 < math.dist(a[:2],b[:2]) <= .25 for a,b in zip(points,points[1:])):
            raise ValueError('Common entry has a gap or duplicate sample')
        start = data['start']
        if not all(math.isfinite(start[key]) for key in ('x','y','heading_deg')):
            raise ValueError('Invalid initial pose')
        if math.dist(points[0][:2],(start['x'],start['y'])) > .01:
            raise ValueError('Common entry does not start at the saved initial position')
        match = nearest_road([road],*points[-1][:2])
        if match['distance_m'] > .01:
            raise ValueError('Common entry endpoint is disconnected from its road')
        # Independently recompute local curvature instead of trusting stored metrics.
        peak = 0.
        for a,b,c in zip(points,points[1:],points[2:]):
            u=(b[0]-a[0],b[1]-a[1]);v=(c[0]-b[0],c[1]-b[1])
            denominator=math.hypot(*u)*math.hypot(*v)*math.dist(a[:2],c[:2])
            if denominator > 1e-12:
                peak=max(peak,2*abs(u[0]*v[1]-u[1]*v[0])/denominator)
        if peak > math.tan(.45)/2.7:
            raise ValueError('Common entry exceeds existing vehicle steering limit')
        self.start_radius = 2.

    def near_start(self, xy):
        s = self.entry['start']
        return math.dist(xy,(s['x'],s['y'])) <= self.start_radius

    def plan(self, start_xy, goal, max_snap=20., heading_deg=None, speed_mps=None):
        if not self.near_start(start_xy):
            road_distance = nearest_road(list(self.links.values()),*start_xy)['distance_m']
            if road_distance > 2.:
                raise ValueError('Outside common start and road: reset with i or move onto the intended road before selecting a goal')
            return self.base.plan(start_xy,goal,max_snap)
        if heading_deg is None or speed_mps is None or not all(math.isfinite(v) for v in (heading_deg,speed_mps)):
            raise ValueError('Fresh ego heading and speed required for common entry')
        if speed_mps < 0 or speed_mps > .15:
            raise ValueError('Stop before selecting a common-entry destination')
        delta = abs((heading_deg-self.entry['start']['heading_deg']+180)%360-180)
        if delta > 15:
            raise ValueError('Vehicle heading differs from common entry start: reset with i')
        end = self.entry['points'][-1]
        road_route = self.base.plan(end[:2],goal,max_snap)
        if road_route['start']['link_id'] != self.entry['target_link']:
            raise ValueError('Road routing selected another lane at common entry endpoint')
        if math.dist(end[:2],road_route['points'][0][:2]) > .02:
            raise ValueError('Road route is disconnected from common entry')
        points = [list(p) for p in self.entry['points']]
        for point in road_route['points'][1:]:
            if math.dist(points[-1][:2],point[:2]) > 1e-7:
                points.append(list(point))
        road_route.update(points=points,length_m=length(points),
                          entry_included=True,entry_file=str(self.entry_file.resolve()),
                          entry_length_m=self.entry['length_m'],
                          initial_pose=self.entry['start'],road_start=road_route['start'],
                          route_start_xy=list(start_xy),
                          geometry_note='Common-entry curve checked; road edges and live obstacles remain planner responsibilities')
        if road_route.get('legs'):
            road_route['legs'][0]['points']=points
            road_route['display_points']=[p for leg in road_route['legs'] for p in leg['points']]
            road_route['length_m']=sum(length(leg['points']) for leg in road_route['legs'])
        return road_route
