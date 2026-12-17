"""Load geometry approved for the vehicle path without changing the raw map."""
import hashlib
import json
import math
from pathlib import Path


def apply_vehicle_paths(map_dir, links):
    path_file = Path(map_dir)/'vehicle_path_overrides.json'
    if not path_file.exists():
        return links
    records = json.loads(path_file.read_text())
    overrides = records['links']
    if records.get('version') != 1 or not set(overrides).issubset(link['idx'] for link in links):
        raise ValueError('Invalid vehicle path overrides for this map')
    return [with_vehicle_path(link, overrides.get(link['idx'])) for link in links]


def with_vehicle_path(link, record):
    if record is None:
        return link
    original = link['points']
    digest = hashlib.sha256(json.dumps(original,separators=(',',':')).encode()).hexdigest()
    points = record['points']
    if (digest != record['source_sha256'] or len(points) != len(original)
            or points[0] != original[0] or points[-1] != original[-1]
            or any(len(p) != 3 or not all(math.isfinite(v) for v in p)
                   or p[2] != q[2] or math.dist(p[:2],q[:2]) > .5
                   for p,q in zip(points,original))):
        raise ValueError('Vehicle path override does not fit source geometry: '+link['idx'])
    return dict(link, points=points)
