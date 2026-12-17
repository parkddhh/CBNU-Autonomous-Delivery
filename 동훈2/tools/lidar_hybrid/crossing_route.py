"""Load the NPC's directed MGeo lanes for driving and RViz."""
import math
from pathlib import Path

import numpy as np

from junction_geometry import bounded_turn
from left_lattice import Reference, angle
from mgeo_routing import load_links


ROOT = Path(__file__).resolve().parents[2]
MAP = ROOT / 'map_data/chungbuk_uni'


def trim(reference, start, end):
    points = [reference.at(start)[0]]
    points.extend(p for s, p in zip(reference.s, reference.points) if start + .0001 < s < end - .0001)
    points.append(reference.at(end)[0])
    return Reference(points)


def join(parts):
    for first, second in zip(parts, parts[1:]):
        end, end_yaw = first.at(first.length)
        start, start_yaw = second.at(0.)
        if math.dist(end, start) > .10 or abs(angle(end_yaw - start_yaw)) > math.radians(12):
            raise ValueError('NPC lane path has a discontinuous MGeo junction connection')
    points = list(parts[0].points)
    for part in parts[1:]:
        points.extend(part.points[1:])
    return Reference(points)


def load_vehicle_route(spec):
    roads = {road['idx']: road for road in load_links(MAP) if not road.get('lazy_init')}
    links = [Reference(roads[key]['points']) for key in spec['links']]
    first, *middle, last = links
    approach, departure = spec['approach_length_m'], spec['departure_length_m']
    if not 1. <= approach <= first.length or not 8. <= departure <= last.length:
        raise ValueError('NPC lane path length is outside the selected MGeo links')
    if 'turn_entry_m' in spec:
        incoming, outgoing, continuation = middle
        entry, exit_at = spec['turn_entry_m'], spec['turn_exit_m']
        if not 0. < entry < incoming.length or not 0. < exit_at < outgoing.length:
            raise ValueError('NPC turn is outside the selected MGeo links')
        a, heading_in = incoming.at(entry)
        b, heading_out = outgoing.at(exit_at)
        start = dict(point=a, tangent=(math.cos(heading_in), math.sin(heading_in)), road=spec['links'][1])
        end = dict(point=b, tangent=(math.cos(heading_out), math.sin(heading_out)), road=spec['links'][2])
        points, _, geometry = bounded_turn(start, end, np.array([175., 339.]), 25.)
        turn = Reference(points)
        if geometry['method'] != 'CSC' or turn.length > 25.:
            raise ValueError('NPC turn does not fit inside the library junction')
        middle = [trim(incoming, 0., entry), turn, trim(outgoing, exit_at, outgoing.length), continuation]
    return join([trim(first, first.length-approach, first.length), *middle, trim(last, 0., departure)])


def road_pose(reference, station):
    point, _ = reference.at(station)
    before, _ = reference.at(station - .5)
    after, _ = reference.at(station + .5)
    dx, dy, dz = (b - a for a, b in zip(before, after))
    return point, math.atan2(dy, dx), math.atan2(dz, math.hypot(dx, dy))
