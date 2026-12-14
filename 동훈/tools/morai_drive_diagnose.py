#!/usr/bin/env python3
"""Record MORAI driving evidence and optionally run the existing controller."""
import argparse
import hashlib
import struct
from collections import Counter, deque
from datetime import datetime
import json
import math
from pathlib import Path
import signal
import subprocess
import time


class RecentRows:
    """Keep serialized recent events within both time and payload limits."""
    def __init__(self, seconds=30., max_bytes=8*1024*1024, max_rows=10000):
        self.seconds = seconds
        self.max_bytes = max_bytes
        self.max_rows = max_rows
        self.entries = deque()
        self.bytes_used = 0
        self.topic_counts = Counter()

    def append(self, row, encoded):
        self.topic_counts[row['topic']] += 1
        self.prune(row['t'])
        # UTF-8 bytes keep the retained payload size predictable even for Unicode.
        payload = encoded.encode('utf-8')
        if len(payload) > self.max_bytes:
            return  # The full event is still written to events.jsonl.
        self.entries.append((row['t'], payload))
        self.bytes_used += len(payload)
        while self.bytes_used > self.max_bytes or len(self.entries) > self.max_rows:
            self.bytes_used -= len(self.entries.popleft()[1])

    def prune(self, now):
        while self.entries and self.entries[0][0] < now-self.seconds:
            self.bytes_used -= len(self.entries.popleft()[1])

    def snapshot(self, now):
        self.prune(now)
        return [json.loads(payload) for _, payload in self.entries]


def summarize(rows):
    counts = Counter(row['topic'] for row in rows)
    statuses = {}
    for topic in ('/lattice/status', '/goal_drive/status'):
        statuses[topic] = list(dict.fromkeys(row['msg']['data'] for row in rows if row['topic'] == topic))
    ego = [r for r in rows if r['topic'] == '/ego_vehicle_status']
    commands = [r for r in rows if r['topic'] == '/ctrl_cmd']
    evidence = []
    # Compare signed heading change with a sustained command over 0.5–1 seconds.
    # This is response evidence, not proof of cause or a recommendation to flip signs.
    for a in ego:
        b = next((r for r in ego if .5 <= r['t']-a['t'] <= 1.), None)
        if b is None:
            continue
        e = a['msg']
        speed = math.hypot(e['velocity']['x'], e['velocity']['y'])
        window = [r for r in commands if a['t']-.2 <= r['t'] <= b['t']]
        if speed < .3 or len(window) < 5:
            continue
        values = [r['msg']['front_steer'] for r in window]
        if not (min(values) > .03 or max(values) < -.03):
            continue
        yaw_delta = (b['msg']['heading']-e['heading']+180)%360-180
        if abs(yaw_delta) >= .5:
            evidence.append(dict(t=a['t'], command_mean=sum(values)/len(values),
                                 heading_delta_deg=yaw_delta, speed_mps=speed))
    return dict(topic_counts=dict(counts), status_history=statuses,
                steering_response_samples=evidence[:30],
                note='Heading change and command are correlated observations; inspect path and motion before changing steering sign.')


class PathRecordFilter:
    """같은 전체 경로는 한 번만 JSON 변환/기록하고 생존 신호는 계속 기록한다."""
    def __init__(self):self.digest=None
    def changed(self,msg):
        digest=hashlib.sha256(msg.header.frame_id.encode()+b''.join(
            struct.pack('ddd',p.pose.position.x,p.pose.position.y,p.pose.position.z) for p in msg.poses)).digest()
        if digest==self.digest:return False
        self.digest=digest;return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map-dir',type=Path,default=Path(__file__).resolve().parents[1]/'map_data/chungbuk_uni')
    parser.add_argument('--entry-file',type=Path,default=Path(__file__).resolve().parents[1]/'routes/common_entry_prepared.json')
    parser.add_argument('--max-kmh',type=float,choices=(5.,10.,15.,20.),default=5.)
    parser.add_argument('--drive', action='store_true', help='Launch existing controller with --drive; otherwise record only')
    parser.add_argument('--seconds', type=float, default=35.)
    parser.add_argument('--until-arrived', action='store_true', help='Record until controller reports ARRIVED or operator interrupts; overrides --seconds')
    parser.add_argument('--until-return-completed',action='store_true',help='배송/복귀 동안 제어기를 종료하지 않고 정차 유지')
    parser.add_argument('--steer-sign', type=float, choices=(-1., 1.), default=-1.)
    parser.add_argument('--analyze', type=Path, help='Analyze a saved events.jsonl without ROS')
    args = parser.parse_args()
    if args.analyze:
        print(json.dumps(summarize([json.loads(line) for line in args.analyze.read_text().splitlines()]), indent=2))
        return
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error('--seconds must be positive and finite')
    import rclpy
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.convert import message_to_ordereddict
    from morai_ros2_msgs.msg import CtrlCmd, EgoVehicleStatus, ObjectStatusList
    from nav_msgs.msg import Path as RosPath
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import String, Bool, Float32

    root = Path(__file__).resolve().parents[1]
    folder = root/'recordings'/('diagnosis_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    folder.mkdir(parents=True)
    rows = RecentRows()
    latest_goal_status = None
    started = time.monotonic()
    latest = {};input_counts=Counter()
    child = None
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('morai_drive_diagnose')
    stop_requested=[False]
    def request_stop(signum,frame):stop_requested[0]=True
    for signum in (signal.SIGINT,signal.SIGTERM):signal.signal(signum,request_stop)
    stream = (folder/'events.jsonl').open('w', buffering=1)
    log = (folder/'controller.log').open('w', buffering=1)
    subscriptions = []
    path_filter=PathRecordFilter()
    def receive(topic, msg):
        nonlocal latest_goal_status
        latest[topic] = time.monotonic();input_counts[topic]+=1
        if topic=='/global_path' and not path_filter.changed(msg):return
        row = dict(t=time.monotonic()-started, topic=topic, msg=message_to_ordereddict(msg))
        encoded = json.dumps(row)
        stream.write(encoded+'\n')
        rows.append(row, encoded)
        latest[topic] = time.monotonic()
        if topic == '/goal_drive/status':
            latest_goal_status = msg.data
    topics = {'/ctrl_cmd': CtrlCmd, '/ego_vehicle_status': EgoVehicleStatus,
              '/object_status': ObjectStatusList, '/global_path': RosPath,
              '/local_path': RosPath, '/gps/map_pose': PoseStamped,
              '/lattice/trial_metrics': String, '/lattice/status': String, '/goal_drive/status': String,
              '/sensor_road/cones': String, '/sensor_road/status': String, '/lattice/code_revision': String,
              '/delivery/mission': String, '/delivery/event': String, '/delivery/path_heartbeat': String,
              '/delivery/lattice_bundle': String, '/lattice/stop': Bool, '/lattice/target_speed_mps': Float32}
    for topic, typ in topics.items():
        subscriptions.append(node.create_subscription(typ, topic, lambda msg, topic=topic: receive(topic, msg), qos_profile_sensor_data))
    print(f'RECORDING: {folder}', flush=True)
    print('Ctrl+C stops the controller and saves evidence. No automatic steering sign changes.', flush=True)
    try:
        # Record input/graph state first. Do not launch a second command publisher.
        deadline = time.monotonic()+5.
        required = ('/ego_vehicle_status', '/delivery/path_heartbeat', '/local_path', '/gps/map_pose', '/lattice/status')
        while not stop_requested[0] and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
        graph = {topic: dict(publishers=node.count_publishers(topic), subscribers=node.count_subscribers(topic)) for topic in topics}
        (folder/'graph.json').write_text(json.dumps(graph, indent=2))
        if args.drive and not stop_requested[0]:
            missing = [topic for topic in required if time.monotonic()-latest.get(topic, -math.inf) > 1.]
            if '/global_path' not in latest:missing.append('/global_path')
            if missing:
                raise RuntimeError('Inputs missing/stale: '+', '.join(missing))
            if node.count_publishers('/ctrl_cmd'):
                raise RuntimeError('Existing /ctrl_cmd publisher: stop the manual publisher/controller first')
            if node.count_subscribers('/ctrl_cmd') == 0:
                raise RuntimeError('No MORAI /ctrl_cmd subscriber')
            child = subprocess.Popen(['/usr/bin/python3', str(root/'tools/morai_goal_drive.py'),
                                      '--map-dir',str(args.map_dir),'--entry-file',str(args.entry_file),'--use-lattice', '--drive', '--max-kmh', str(args.max_kmh), '--control-hz', '60',
                                      '--steer-sign', str(args.steer_sign)],
                                     stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            print('Controller started. Watch MORAI; use Manual / P if motion is wrong.', flush=True)
        deadline = math.inf if (args.until_arrived or args.until_return_completed) else time.monotonic()+args.seconds
        print('Recording deliveries and returns until Ctrl+C.' if args.until_return_completed else
              ('Recording until ARRIVED or Ctrl+C.' if args.until_arrived else f'Timed test: controller will stop after {args.seconds:g} seconds.'),flush=True)
        last_text = None;last_kind=None;last_print=-math.inf
        while not stop_requested[0] and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            rows.prune(time.monotonic()-started)
            if latest_goal_status is not None:
                value = latest_goal_status
                kind=value.split(':',1)[0]
                if value!=last_text and (kind!=last_kind or time.monotonic()-last_print>=1.):
                    print(value,flush=True)
                    last_text=value;last_kind=kind;last_print=time.monotonic()
                if args.until_arrived and value.startswith('ARRIVED:'):
                    print('Destination reached; stopping controller and saving.', flush=True)
                    break
            if child is not None and child.poll() is not None:
                print(f'Controller exited (code {child.returncode}); saving evidence. '
                      f'Error details: {folder/"controller.log"}', flush=True)
                break
        else:
            print('Timed test finished; stopping controller and saving.', flush=True)
    except KeyboardInterrupt:
        print('Stopping and saving...', flush=True)
    except RuntimeError as error:
        print(f"{'RECORDING ERROR' if child is not None else 'NOT STARTED'}: {error}",flush=True)
    finally:
        if child is not None and child.poll() is None:
            child.send_signal(signal.SIGINT)
            deadline = time.monotonic()+3.
            while rclpy.ok() and time.monotonic() < deadline:
                try:
                    rclpy.spin_once(node, timeout_sec=.05)
                except KeyboardInterrupt:
                    continue
            if child.poll() is None:
                child.terminate()
            try:
                child.wait(timeout=2.)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
        stream.close()
        log.close()
        summary = summarize(rows.snapshot(time.monotonic()-started))
        summary['topic_counts'] = dict(rows.topic_counts)
        summary['input_topic_counts']=dict(input_counts)
        summary['history_scope'] = 'Recent retained events only; full history is in events.jsonl.'
        summary['retention'] = dict(seconds=rows.seconds, max_payload_bytes=rows.max_bytes,
                                    max_rows=rows.max_rows)
        (folder/'summary.json').write_text(json.dumps(summary, indent=2))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print(f'SAVED: {folder}\nSet MORAI to Manual / P and confirm standstill.', flush=True)


if __name__ == '__main__':
    main()
