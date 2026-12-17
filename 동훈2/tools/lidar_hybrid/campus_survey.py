"""Unattended MORAI road survey using the stock object_status Lattice and Drive."""
import argparse
from collections import Counter
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import shutil
import subprocess
import time
from types import SimpleNamespace

import numpy as np
import rclpy
from morai_ros2_msgs.msg import CollisionData, EgoVehicleStatus, ObjectStatusList
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, String

from drive_safety import RollbackGuard
from lidar_hybrid.background_map import build
from lidar_hybrid.campus_plan import CampusPlan, MAP, ROOT
from lidar_hybrid.porter_geometry import MAX_WHEEL_ANGLE_DEG
from porter2_return_map import Porter2Map
from return_mission import Mission

SPEED_KMH = 3.


def records(directory):
    with (directory/'poses.jsonl').open() as file:
        return [json.loads(line) for line in file if line.endswith('\n')]


class Survey:
    def __init__(self, folder, previous):
        self.folder, self.previous = folder, previous
        folder.mkdir(parents=True, exist_ok=False)
        self.capture = folder/'capture'
        self.seen, self.children = {}, {}
        self.attempted = Counter()
        self.completed = 0
        self.running = True
        self.capture_cutoff_ns = None
        self.planner = CampusPlan()
        self.recorded_departure = ROOT/'recordings/departure_pose.json'
        shutil.copy2(self.recorded_departure, folder/'departure_before.json')
        self.mission_sessions = set()
        self.executor = SingleThreadedExecutor()
        self.monitor = rclpy.create_node('porter_campus_survey_monitor')
        self.executor.add_node(self.monitor)
        self.map_lock = (ROOT/'run_map.sh').open()
        fcntl.flock(self.map_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        self.map = Porter2Map(SimpleNamespace(map_dir=MAP, gps_topic='/gps', gps_type='morai',
                                              max_snap=3., goal_file=folder/'goal.json',
                                              path_file=folder/'active_route.json', resume_return=False))
        self.executor.add_node(self.map)
        for topic, kind in [('ego_vehicle_status', EgoVehicleStatus), ('object_status', ObjectStatusList),
                            ('collision_data', CollisionData), ('delivery/lattice_bundle', String),
                            ('goal_drive/status', String), ('goal_drive/arrived', Bool)]:
            self.monitor.create_subscription(kind, '/'+topic, self.callback(topic), qos_profile_sensor_data)

    def callback(self, topic):
        return lambda msg: self.seen.__setitem__(topic, (time.monotonic(), msg))

    def data(self, topic):
        tick, msg = self.seen.get(topic, (-math.inf, None))
        return msg if time.monotonic()-tick < 1. else None

    def launch(self, name, args):
        with (self.folder/f'{name}.log').open('a') as log:
            self.children[name] = subprocess.Popen(args, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)

    def stop(self, name):
        proc = self.children.pop(name, None)
        if proc is None or proc.poll() is not None:
            return
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
            proc.send_signal(sig)
            until = time.monotonic()+5.
            while proc.poll() is None and time.monotonic() < until:
                self.executor.spin_once(timeout_sec=.05)
            if proc.poll() is not None:
                return

    def guard(self, names):
        if not self.running:
            raise RuntimeError('Survey stop requested')
        for name in names:
            if self.children[name].poll() is not None:
                raise RuntimeError(f'{name} exited, inspect {name}.log')

    def wait(self, test, seconds, description, names=()):
        until = time.monotonic()+seconds
        while time.monotonic() < until:
            self.guard(names)
            self.executor.spin_once(timeout_sec=.08)
            value = test()
            if value:
                return value
        raise RuntimeError(f'Timed out waiting for {description}')

    def stopped(self):
        ego = self.data('ego_vehicle_status')
        return ego is not None and math.hypot(ego.velocity.x, ego.velocity.y) < .12 and ego.brake >= .8

    def empty(self):
        status = self.data('object_status')
        return status is not None and not (status.obstacle_list or status.npc_list or status.pedestrian_list)

    def stationary_handoff(self):
        if not self.stopped() or not self.empty() or self.monitor.count_publishers('/ctrl_cmd'):
            return None
        try:
            return self.map.stationary()
        except ValueError:
            # Drive shutdown can temporarily leave the map's stricter GNSS
            # and ego samples stale even though the monitor still sees a stop.
            return None

    def readiness(self):
        bundle = self.data('delivery/lattice_bundle')
        plan = json.loads(bundle.data) if bundle else {}
        return (self.stopped() and self.empty() and not self.monitor.count_publishers('/ctrl_cmd')
                and plan.get('session') == self.map.mission.session and plan.get('stop') is False
                and plan.get('points') and 0 < plan.get('speed', 0.) <= SPEED_KMH/3.6+.001)

    def status(self, state, coverage=None, **extra):
        totals = self.planner.samples
        report = dict(state=state, completed_sections=self.completed, attempts=dict(self.attempted),
                      total_on_campus_m=round(sum(x[2][-1] for x in totals.values()),1), **extra)
        if self.capture_cutoff_ns is not None:
            report['capture_cutoff_ns'] = self.capture_cutoff_ns
        if self.planner.rejected_turns:
            report['rejected_turns'] = self.planner.rejected_turns
        if coverage is not None:
            report['approx_surveyed_m'] = round(sum(item[1] for item in coverage.values()),1)
            report['remaining_links_m'] = {k: round(totals[k][2][-1]-value[1],1)
                                           for k,value in coverage.items() if totals[k][2][-1]-value[1] >= 2.}
        tmp = self.folder/'status.tmp'
        tmp.write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
        tmp.replace(self.folder/'status.json')

    def all_records(self):
        old = [(self.previous, row) for row in records(self.previous)]
        if not (self.capture/'poses.jsonl').exists():
            return old
        return old + [(self.capture, row) for row in records(self.capture)
                      if self.capture_cutoff_ns is None or row['stamp'] < self.capture_cutoff_ns]

    def drive_leg(self, route, coverage):
        self.map.mission = Mission()
        self.map.mission.replace_destination()
        self.map.mission.prepare_departure(route['points'])
        self.mission_sessions.add(self.map.mission.session)
        self.map.route = route
        self.map.publish_route(route)
        self.attempted[route['target_link']] += 1
        self.status('preflight', coverage, target_link=route['target_link'],
                    target_links=route['target_links'], route_m=route['length_m'])
        self.wait(self.readiness, 18., 'stationary clear Lattice bundle', ('lattice','recorder'))
        self.seen.pop('goal_drive/arrived', None)
        # Use the stock Drive throttle range. The survey cap at .30 caused
        # a rollback on LINK105 while the 3 km/h speed target was active.
        self.launch('drive', ['bash','run_drive.sh','--max-kmh','3','--entry-limit-kmh','3',
                              '--target-acceleration','.32','--max-steer-deg',str(MAX_WHEEL_ANGLE_DEG)])
        rollback = RollbackGuard()
        begin = last_moving = next_log = time.monotonic()
        over = None
        while time.monotonic()-begin < route['length_m']/.42+90.:
            self.guard(('lattice','recorder','drive'))
            self.executor.spin_once(timeout_sec=.08)
            now = time.monotonic()
            ego = self.data('ego_vehicle_status')
            state = self.data('goal_drive/status')
            collision = self.data('collision_data')
            if (ego is None or not self.empty()) and now-begin > 2.:
                raise RuntimeError('Missing simulator status or a spawned object entered the survey')
            if collision is not None and collision.collision_object:
                raise RuntimeError('MORAI collision detected')
            if ego is not None:
                speed = math.hypot(ego.velocity.x, ego.velocity.y)*3.6
                stamp_ns = ego.header.stamp.sec*10**9 + ego.header.stamp.nanosec
                if state is not None and state.data.startswith('STOP: Command not applied:'):
                    # The controller latches after a sustained mismatch. Keep
                    # the raw capture and exclude that response window from
                    # the background used for subsequent drives.
                    self.capture_cutoff_ns = stamp_ns-2*10**9
                    raise RuntimeError(state.data)
                rollback.observe(stamp_ns*1e-9, ego.position.x, ego.position.y, math.radians(ego.heading))
                if rollback.fault:
                    raise RuntimeError(f'Unexpected rearward motion during the survey '
                                       f'({rollback.forward_mps:.2f} m/s along heading at '
                                       f'{ego.position.x:.2f}, {ego.position.y:.2f})')
                if speed > .45:
                    last_moving = now
                over = (over or now) if speed > 5.2 else None
                if over is not None and now-over > .6:
                    raise RuntimeError(f'Observed speed exceeded the survey limit: {speed:.2f} km/h')
            arrived = self.data('goal_drive/arrived')
            if arrived and arrived.data and self.stopped():
                self.stop('drive')
                self.completed += 1
                return
            if state is not None and state.data.startswith('STOP: STALLED:'):
                raise RuntimeError(state.data)
            if now-last_moving > 42.:
                raise RuntimeError('Vehicle stopped making progress: '+(state.data if state else 'no Drive feedback'))
            if now >= next_log:
                publishers = [p.node_name for p in self.monitor.get_publishers_info_by_topic('/ctrl_cmd')]
                if now-begin > 2. and publishers != ['morai_goal_drive']:
                    raise RuntimeError(f'MORAI control input has unexpected publishers: {publishers}')
                self.status('driving', coverage, target_link=route['target_link'],
                            target_links=route['target_links'], route_m=route['length_m'],
                            drive=state.data if state else 'starting')
                next_log = now+12.
        raise RuntimeError('Survey leg did not finish within its elapsed time limit')

    def run(self):
        self.wait(lambda: self.stopped() and self.empty() and not self.monitor.count_publishers('/ctrl_cmd')
                  and self.monitor.count_publishers('/lidar/points') == 1
                  and self.monitor.count_publishers('/tf') == 1, 10., 'empty, stationary MORAI')
        self.launch('lattice',['bash','run_lattice.sh','--cruise-kmh','3','--avoid-kmh','3',
                               '--max-steer-deg',str(MAX_WHEEL_ANGLE_DEG)])
        self.launch('recorder',['bash','tools/lidar_hybrid/survey.sh','record',str(self.capture)])
        self.wait(lambda: self.map.latest_xy is not None and (self.capture/'poses.jsonl').exists()
                  and (self.capture/'poses.jsonl').stat().st_size > 0,
                  12., 'aligned LiDAR and GNSS', ('lattice','recorder'))
        while self.running:
            ego = self.wait(self.stationary_handoff, 6., 'fresh stationary GNSS and ego handoff',
                            ('lattice','recorder'))
            poses = np.asarray([row['pose'] for _,row in self.all_records()])
            route, coverage = self.planner.next_route(self.map.latest_xy, math.radians(ego.heading),
                                                       poses, self.attempted)
            if route is None:
                if self.planner.rejected_turns:
                    raise RuntimeError('Remaining survey routes exceed the measured Porter2 steering limit')
                return
            self.drive_leg(route, coverage)
        raise RuntimeError('Survey stop requested')

    def close_and_build(self, failure):
        for name in ('drive','recorder','lattice'):
            self.stop(name)
        current = json.loads(self.recorded_departure.read_text())
        if current.get('session') in self.mission_sessions:
            shutil.copy2(self.folder/'departure_before.json', self.recorded_departure)
        self.map.projection.close()
        self.map.destroy_node()
        self.monitor.destroy_node()
        self.executor.shutdown()
        self.map_lock.close()
        aligned = self.all_records()
        poses = np.asarray([row['pose'] for _,row in aligned])
        summary = self.planner.coverage(poses)
        state = 'paused' if failure else 'finished_reachable_routes'
        self.status('building', summary, outcome=state, reason=failure)
        dest = self.folder/'combined'
        (dest/'clouds').mkdir(parents=True)
        with (dest/'poses.jsonl').open('x') as file:
            for directory, row in aligned:
                name = f"{row['stamp']}.bin"
                os.link(directory/'clouds'/name, dest/'clouds'/name)
                file.write(json.dumps(row)+'\n')
        output = dest/'background.npz'
        build(dest/'clouds', dest/'poses.jsonl', output)
        self.status(state, summary, reason=failure, aligned_scans=len(aligned), background=str(output))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('previous_survey', type=Path)
    args = parser.parse_args()
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    survey = Survey(args.folder.resolve(), args.previous_survey.resolve())
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda _sig, _frame: setattr(survey, 'running', False))
    problem = None
    try:
        survey.run()
    except (RuntimeError, ValueError) as exc:
        problem = str(exc)
    finally:
        survey.close_and_build(problem)
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
