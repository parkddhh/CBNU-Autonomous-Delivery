"""Stage MORAI demo actors on approach. The actor tool publishes no ego commands."""
import argparse
import fcntl
import json
import math
from pathlib import Path
import signal
import time

from crossing_route import load_vehicle_route, road_pose
from left_lattice import Config, Reference, angle
from return_mission import route_digest
from yield_only import PROFILE


ROOT = Path(__file__).resolve().parents[2]
DEFAULT = ROOT / 'config/lidar_crossing_scenarios.json'
TRIP_FIELDS = ('session', 'trip', 'digest')


def read_config(path, selected):
    config = json.loads(path.read_text())
    if config['version'] != 1 or config['world'] != 'chungbuk_uni':
        raise ValueError('Expected the Chungbuk University crossing configuration')
    scenarios = {name: config['scenarios'][name] for name in selected}
    for name, scene in scenarios.items():
        if 'route' in scene:
            if scene['kind'] != 'Vehicle':
                raise ValueError('Only the NPC vehicle uses a directed MGeo path')
            route = load_vehicle_route(scene['route'])
            scene['route_reference'] = route
            scene['start'], scene['end'] = route.points[0], route.points[-1]
        a, b, conflict = scene['start'], scene['end'], scene['conflict_xy']
        approach_seconds = scene.get('approach_s')
        if (len(a) != 3 or len(b) != 3 or len(conflict) != 2
                or not all(math.isfinite(x) for x in (*a, *b, *conflict, scene['speed_mps'], scene['approach_m']))
                or math.dist(a[:2], b[:2]) < 4.
                or not 0. < scene['speed_mps'] <= 3.
                or not 4. < scene['approach_m'] <= 24.):
            raise ValueError(f'Invalid crossing geometry for {name}')
        if approach_seconds is not None and not 4. < approach_seconds <= 18.:
            raise ValueError(f'Invalid crossing approach time for {name}')
        if not 4. <= scene.get('minimum_spawn_gap_m', 4.) <= scene['approach_m']:
            raise ValueError(f'Invalid NPC spawn clearance for {name}')
        if scene['kind'] not in ('Pedestrian', 'Vehicle'):
            raise ValueError(f'Invalid actor kind for {name}')
        actor_route = scene.get('route_reference') or Reference([a, b])
        actor_station, _, _, miss = actor_route.project(*conflict, None)
        if miss > .8 or not 0. < actor_station < actor_route.length:
            raise ValueError(f'Actor path does not reach the conflict for {name}')
        scene['actor_arrival_s'] = actor_station / scene['speed_mps']
    return scenarios


def approach(scene, reference, gps, heading, speed, planned_speed=None):
    if not .14 <= speed <= 20. / 3.6 + .001:
        return None
    station, _, tangent, offset = reference.project(*gps, heading)
    conflict, _, _, miss = reference.project(*scene['conflict_xy'], None)
    gap = conflict - station
    lead = max(scene.get('approach_s', scene['approach_m'] / (5. / 3.6)), scene['actor_arrival_s'] + 1.25)
    # At higher speed leave extra distance for detection and the current braking model.
    reserve = speed * (Config.reaction_seconds + .4) + speed**2 / (2 * Config.braking_deceleration) + 2.5
    min_gap = max(scene.get('minimum_spawn_gap_m', 4.), reserve)
    # The pedestrian finishes quickly. Use the speed of the approaching turn
    # when the current reference plan is already slowing Ego for it.
    timing_speed = speed
    if (scene['kind'] == 'Pedestrian' and isinstance(planned_speed, (int, float))
            and .14 <= planned_speed < speed):
        timing_speed = planned_speed
    max_gap = max(timing_speed * lead, min_gap + max(1., .4 * speed))
    if (miss <= .8 and offset <= 1.4 and abs(angle(heading - tangent)) <= math.radians(35)
            and min_gap <= gap <= max_gap):
        return gap
    return None


def driving_trip(mission, bundle):
    trip = tuple(mission.get(field) for field in TRIP_FIELDS)
    if (mission.get('state') == 'DRIVING_TO_DESTINATION' and bundle.get('encounter') == PROFILE
            and bundle.get('stop') is False and None not in trip
            and trip == tuple(bundle.get(field) for field in TRIP_FIELDS)):
        return trip
    return None


class ActiveCrossing:
    def __init__(self, name, scene):
        from crossing_actors import CrossingPedestrian, CrossingVehicle
        self.name = name
        self.scene = scene
        self.start, self.end = scene['start'], scene['end']
        self.length = math.dist(self.start[:2], self.end[:2])
        self.unit = tuple((b - a) / self.length for a, b in zip(self.start[:2], self.end[:2]))
        self.speed = scene['speed_mps']
        self.kind = scene['kind']
        self.client = CrossingPedestrian() if self.kind == 'Pedestrian' else CrossingVehicle()
        self.finished_at = None
        self.started_at = time.monotonic()
        self.last_progress = 0.
        self.last_advance = self.started_at

    def spawn(self):
        yaw = math.degrees(math.atan2(self.unit[1], self.unit[0]))
        return self.client.spawn(self.start, yaw, self.speed * 3.6,
                                 self.scene['model'], 2.5 if self.kind == 'Pedestrian' else 5., self.end)

    def tick(self, now):
        from crossing_actors import actor_state, position
        if self.finished_at is not None:
            return now - self.finished_at >= 1.4

        xyz = position(actor_state(self.client.actor))
        dx, dy = (xyz[i] - self.start[i] for i in (0, 1))
        ux, uy = self.unit
        progress = dx * ux + dy * uy
        if abs(dy * ux - dx * uy) > 1.6 or progress < -.8:
            raise RuntimeError(f'{self.name}: actor deviated from the saved crossing')
        if progress >= self.length - .25:
            self.client.stop()
            self.finished_at = now
            print(f'{self.name}: actor reached the far side ({progress:.1f} m)', flush=True)
            return False
        if progress >= self.last_progress + .15:
            self.last_advance = now
            self.last_progress = progress
        if now - self.last_advance > 3.:
            raise RuntimeError(f'{self.name}: actor stopped advancing before the far side')
        if self.kind == 'Vehicle' or now - self.last_advance > .7:
            self.client.move(ux, uy, self.speed)
        return False


class ActiveLaneCrossing:
    def __init__(self, name, scene):
        from crossing_actors import LaneCrossingVehicle

        self.name = name
        self.scene = scene
        self.route = scene['route_reference']
        self.client = LaneCrossingVehicle()
        self.station = 0.
        self.finished_at = None
        self.last_step = 0.
        self.last_readback = 0.
        self.z_offset = 0.
        self.blocked = False

    def spawn(self):
        from crossing_actors import actor_state, position

        point, yaw, _ = road_pose(self.route, 0.)
        actor = self.client.spawn(point, math.degrees(yaw), 0., self.scene['model'],
                                  6., self.scene['end'])
        self.z_offset = position(actor_state(self.client.actor))[2] - point[2]
        self.last_step = time.monotonic()
        return actor

    def tick(self, now):
        from crossing_actors import actor_state, position

        elapsed = max(0., min(.10, now - self.last_step))
        self.last_step = now
        if now - self.last_readback >= .30:
            state = actor_state(self.client.actor)
            point, yaw, _ = road_pose(self.route, self.station)
            if (math.dist(position(state)[:2], point[:2]) > .65
                    or abs(angle(math.radians(state.transform.rotation.z) - yaw)) > math.radians(12)):
                self.client.stop()
                raise RuntimeError('NPC pose diverged from its MGeo lane')
            self.last_readback = now
        if self.finished_at is not None and now - self.finished_at >= 1.4:
            return True

        station = min(self.route.length, self.station + elapsed * self.scene['speed_mps'])
        point, yaw, pitch = road_pose(self.route, station)
        clear = self.client.clear_to_place((point[0], point[1], point[2] + self.z_offset), yaw)
        if clear:
            self.station = station
        else:
            point, yaw, pitch = road_pose(self.route, self.station)
        if self.blocked != (not clear):
            message = 'continuing along MGeo' if clear else 'waiting for vehicle clearance on MGeo'
            print(f'{self.name} {message} at {self.station:.1f} m', flush=True)
        self.blocked = not clear
        self.client.place((point[0], point[1], point[2] + self.z_offset), yaw, pitch)
        if self.station == self.route.length and self.finished_at is None:
            self.finished_at = now
            print(f'{self.name}: reached the opposite lane ({self.station:.1f} m)', flush=True)
        return False


def run(scenarios):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from geometry_msgs.msg import PoseStamped
    from morai_ros2_msgs.msg import EgoVehicleStatus
    from nav_msgs.msg import Path as PathMsg
    from std_msgs.msg import String

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('porter_lidar_crossing_demo')
    latest = {}
    armed_trip = None
    fired = set()
    route_message = None
    reference = None
    active = None
    next_check = 0.
    stopping = False

    def request_stop(*_):
        nonlocal stopping
        stopping = True

    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, request_stop)

    def watch(key):
        return lambda msg: latest.update({key: (time.monotonic(), msg)})

    for key, kind, topic in (
        ('gps', PoseStamped, '/gps/map_pose'), ('ego', EgoVehicleStatus, '/ego_vehicle_status'),
        ('route', PathMsg, '/global_path'), ('mission', String, '/delivery/mission'),
        ('path_heartbeat', String, '/delivery/path_heartbeat'),
        ('bundle', String, '/delivery/lattice_bundle'),
    ):
        node.create_subscription(kind, topic, watch(key), qos_profile_sensor_data)
    print(f'Armed crossings: {", ".join(scenarios)}. Waiting for active LiDAR yield driving.', flush=True)

    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=.05)
            now = time.monotonic()
            if now < next_check:
                continue
            next_check = now + (.05 if isinstance(active, ActiveLaneCrossing) else .15)
            if active is not None:
                if active.tick(now):
                    active.client.cleanup()
                    active = None
                continue
            if 'route' not in latest or any(key not in latest or now - latest[key][0] > age
                   for key, age in (('gps', .4), ('ego', .4), ('mission', .4), ('bundle', .4))):
                continue
            mission, bundle = (json.loads(latest[key][1].data) for key in ('mission', 'bundle'))
            trip = driving_trip(mission, bundle)
            if (trip is None
                    or [p.node_name for p in node.get_publishers_info_by_topic('/ctrl_cmd')] != ['morai_goal_drive']):
                continue
            if now - latest['route'][0] > 2.5:
                heartbeat = latest.get('path_heartbeat')
                if heartbeat is None or now - heartbeat[0] > .5:
                    continue
                if tuple(json.loads(heartbeat[1].data).get(field) for field in TRIP_FIELDS) != trip:
                    continue
            gps, ego, route = (latest[key][1] for key in ('gps', 'ego', 'route'))
            if gps.header.frame_id != 'map' or route.header.frame_id != 'map' or len(route.poses) < 2:
                continue
            if route is not route_message:
                route_message = route
                points = [(p.pose.position.x, p.pose.position.y, p.pose.position.z) for p in route.poses]
                digest = route_digest(points)
                reference = None
            if digest != trip[2]:
                continue
            if trip != armed_trip:
                armed_trip = trip
                fired.clear()
                print(f'Trip {trip[1]}: crossings armed for this route.', flush=True)
            if len(fired) == len(scenarios):
                continue
            if reference is None:
                reference = Reference(points)
            xy = gps.pose.position.x, gps.pose.position.y
            speed = math.hypot(ego.velocity.x, ego.velocity.y)
            for name, scene in scenarios.items():
                if name in fired:
                    continue
                gap = approach(scene, reference, xy, math.radians(ego.heading), speed, bundle.get('speed'))
                if gap is None or math.dist(xy, scene['start'][:2]) < 4.:
                    continue
                fired.add(name)
                crossing = ActiveLaneCrossing if 'route_reference' in scene else ActiveCrossing
                active = crossing(name, scene)
                actor_id = active.spawn()
                print(f'{name}: spawned actor {actor_id} with ego {gap:.1f} m before conflict '
                      f'(trip {trip[1]}, ego ETA {gap/speed:.1f} s, actor ETA {scene["actor_arrival_s"]:.1f} s)', flush=True)
                break
    except KeyboardInterrupt:
        pass
    finally:
        if active is not None and active.client.actor is not None:
            if active.finished_at is not None or not node.count_publishers('/ctrl_cmd'):
                active.client.cleanup()
            else:
                active.client.stop()
                print(f'{active.name}: actor retained while the crossing is incomplete and Drive is active', flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scenario', choices=('pedestrian', 'vehicle', 'both'))
    parser.add_argument('--config', type=Path, default=DEFAULT)
    parser.add_argument('--run', action='store_true', help='arm actor creation in the running MORAI scene')
    args = parser.parse_args()
    selected = ('pedestrian', 'vehicle') if args.scenario == 'both' else (args.scenario,)
    scenarios = read_config(args.config, selected)
    if args.run:
        with Path(__file__).open() as guard:
            try:
                fcntl.flock(guard, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                print('장애물 시나리오가 이미 실행 중입니다. 기존 실행을 사용합니다.')
                raise SystemExit(0) from None
            run(scenarios)
    else:
        for name, scene in scenarios.items():
            print(f'{name}: start={scene["start"]} end={scene["end"]} conflict={scene["conflict_xy"]}')
