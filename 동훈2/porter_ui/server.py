"""Local ROS 2 monitor and mission controls for the Porter2 simulator."""
import argparse
import json
import math
import os
from queue import Empty, Full, Queue
import re
import signal
from rclpy.signals import SignalHandlerOptions
from morai_ros2_msgs.msg import ObjectStatusList
from rclpy.qos import qos_profile_sensor_data
import subprocess
import sys
import threading
import time
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from uuid import uuid4

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as Route
from std_msgs.msg import String

ROOT = Path(__file__).resolve().parent
PROJECT = ROOT.parent
sys.path.insert(0, str(PROJECT))
from map_tools.morai_saved_places import PlacesStore


class Monitor:
    def __init__(self, node, folder):
        self.node = node
        info = json.loads((folder / 'global_info.json').read_text())
        return_stop = json.loads((PROJECT / 'routes/common_return_prepared.json').read_text())
        self.geo = dict(origin=info['local_origin_in_global'][:2],
                        projection=info['global_coordinate_system'],
                        return_point=return_stop['target_xy'])
        self.values = {}
        self.lock = threading.Lock()
        self.command_lock = threading.Lock()
        self.pending = None
        self.drive_process = None
        self.stopping_drive = None
        self.places = PlacesStore(PROJECT / 'recordings/saved_places.json', folder)
        self.command_pub = node.create_publisher(String, '/delivery/ui_command', 10)
        node.create_subscription(String, '/delivery/ui_result', self.command_result, 10)
        node.create_subscription(String, '/goal_drive/status', self.status, 1)
        node.create_subscription(String, '/delivery/mission', self.mission, 1)
        node.create_subscription(String, '/delivery/path_heartbeat', self.heartbeat, 1)
        sticky = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(Route, '/global_path', self.path, sticky)
        node.create_subscription(PoseStamped, '/planning/goal', self.goal, sticky)
        node.create_subscription(PoseStamped, '/gps/map_pose', self.pose, 1)

        for topic, source in [('/porter2/lidar/objects', 'lidar'), ('/object_status', 'sim')]:
            node.create_subscription(ObjectStatusList, topic,
                                     lambda msg, key=source: self.objects(msg, key),
                                     qos_profile_sensor_data)

    def objects(self, msg, key):
        if key == 'lidar' and msg.header.frame_id != 'map':
            return
        items = []
        for group in (msg.npc_list, msg.obstacle_list, msg.pedestrian_list):
            for obj in group:
                x, y = obj.position.x, obj.position.y
                if math.isfinite(x) and math.isfinite(y):
                    items.append([obj.name, obj.unique_id, round(x, 3), round(y, 3)])
        self.store(key, items, 1.)

    def store(self, name, value, ttl=1.5):
        with self.lock:
            self.values[name] = (time.monotonic() + ttl, value)

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            result = {k: v for k, (expires, v) in self.values.items() if expires > now}
        if 'heartbeat' not in result and 'recent_path' not in result:
            result.pop('route', None)
        if result.get('mission', {}).get('state') in (None, 'IDLE'):
            result.pop('destination', None)
        try:
            places = [{k: p[k] for k in ('name', 'x', 'y')} for p in self.places.load()]
        except (ValueError, OSError):
            places = []
        return {**self.geo, **result, 'places': places,
                'commands_ready': self.command_pub.get_subscription_count() == 1}

    def status(self, msg):
        state, _, reason = msg.data.split(' | ', 1)[0].partition(': ')
        fields = dict(re.findall(r'\b(remaining|actual)=(-?\d+(?:\.\d+)?)', msg.data))
        self.store('drive', dict(state=state, reason=reason,
                                 remaining=fields.get('remaining'), speed=fields.get('actual')))

    def mission(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(data, dict):
            self.store('mission', {k: data.get(k) for k in ('state', 'reason', 'session', 'trip',
                                                           'initial_position_saved', 'delivery_arrived')})

    def command_result(self, message):
        pending = self.pending
        if pending is None:
            return
        try:
            reply = json.loads(message.data)
            if isinstance(reply, dict) and reply.get('id') == pending[0]:
                pending[1].put_nowait(reply)
        except (ValueError, Full):
            pass

    def command(self, action, place):
        if not self.command_lock.acquire(blocking=False):
            raise ValueError('이전 요청을 처리 중입니다.')
        try:
            if action != 'reset' and self.drive_process is not None and self.stopping_drive is self.drive_process:
                self.stop_owned_drive()
            state = self.snapshot()
            mission = state.get('mission')
            if not mission or not state['commands_ready']:
                raise ValueError('지도 서비스 연결을 확인하세요.')
            publishers = self.control_publishers()
            if publishers not in ([], ['morai_goal_drive']):
                raise ValueError('차량 제어 프로세스가 중복되어 있습니다.')
            if action == 'start' and not any(p['name'] == place for p in state['places']):
                raise ValueError('저장된 목적지를 선택하세요.')
            request = dict(id=uuid4().hex, action=action, place=place, deadline=time.monotonic()+5.,
                           session=mission['session'], trip=mission['trip'])
            response = Queue(maxsize=1)
            self.pending = (request['id'], response)
            self.command_pub.publish(String(data=json.dumps(request)))
            try:
                reply = response.get(timeout=6.)
            except Empty:
                raise ValueError('지도 서비스 응답을 받지 못했습니다. 현재 배송 상태를 확인하세요.') from None
            if not reply.get('ok'):
                raise ValueError(reply['message'])
            if action == 'reset':
                # The map has accepted the stationary reset and invalidated the trip.
                # A new trip needs a fresh Drive and its own brake confirmation.
                self.stop_owned_drive()
                with self.lock:
                    self.values.pop('drive', None)
                self.store('launch', None, 0.)
            if reply.get('drive') and not self.control_publishers():
                self.start_drive()
            return reply['message']
        finally:
            self.pending = None
            self.command_lock.release()

    def control_publishers(self):
        return [p.node_name for p in self.node.get_publishers_info_by_topic('/ctrl_cmd')]

    def stop_owned_drive(self):
        process = self.drive_process
        if process is None:
            return
        self.stopping_drive = process
        self.store('launch', None, 0.)
        try:
            if process.poll() is None:
                # Stop the dedicated launch group even during its brake preflight.
                try:
                    os.killpg(process.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                process.wait(timeout=2.)
            deadline = time.monotonic() + 1.
            while self.control_publishers():
                if time.monotonic() >= deadline:
                    raise ValueError('이전 차량 제어 연결이 남아 있습니다. 연결 종료 후 출발을 다시 누르세요.')
                time.sleep(.05)
        except (OSError, subprocess.TimeoutExpired) as error:
            raise ValueError('이전 Drive 종료를 확인하지 못했습니다. 종료 후 출발을 다시 누르세요.') from error
        self.drive_process = None

    def start_drive(self):
        if self.drive_process is not None and self.drive_process.poll() is None:
            return
        try:
            process = subprocess.Popen(
                ['/usr/bin/bash', '-c', 'bash "$1" hold && exec bash "$1" yield-drive20',
                 'porter-web-drive', str(PROJECT / 'tools/lidar_hybrid/run.sh')],
                cwd=PROJECT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True,
            )
        except OSError as error:
            raise ValueError(f'Drive를 시작하지 못했습니다. {error}') from error
        self.drive_process = process
        self.store('launch', {'pending': True}, 30.)
        print('Web Drive: verifying brake hold before starting Drive', flush=True)
        threading.Thread(target=self.watch_drive, args=(process,), daemon=True).start()

    def watch_drive(self, process):
        last = ''
        with process.stdout:
            for line in process.stdout:
                if line.strip():
                    last = line.strip()
        if process.wait() != 0 and self.drive_process is process and self.stopping_drive is not process:
            error = last or 'Drive가 종료됐습니다.'
            print(f'Web Drive: {error}', flush=True)
            self.store('launch', {'error': error}, 30.)

    def heartbeat(self, msg):
        self.store('heartbeat', True)

    def path(self, msg):
        points = msg.poses if msg.header.frame_id == 'map' else []
        stride = max(1, len(points) // 500)
        samples = points[:-1:stride] + points[-1:]
        route = [[p.pose.position.x, p.pose.position.y] for p in samples]
        if not all(math.isfinite(n) for xy in route for n in xy):
            route = []
        self.store('route', route, math.inf)
        self.store('recent_path', True, 3)

    def goal(self, msg):
        p = msg.pose.position
        valid = msg.header.frame_id == 'map' and math.isfinite(p.x) and math.isfinite(p.y)
        self.store('destination', [p.x, p.y] if valid else None, math.inf)

    def pose(self, msg):
        p = msg.pose.position
        if msg.header.frame_id == 'map' and math.isfinite(p.x) and math.isfinite(p.y):
            self.store('gps', [p.x, p.y], .8)


class Handler(SimpleHTTPRequestHandler):
    def __init__(self, *args):
        super().__init__(*args, directory=str(ROOT / 'dist'))

    def log_message(self, *args):
        pass

    def do_GET(self):
        if self.path != '/status.json':
            return super().do_GET()
        if not self.local_host():
            return self.send_json(403, {'error': '로컬 주소로 접속하세요.'})
        self.send_json(200, self.server.monitor.snapshot())

    def local_host(self):
        port = self.server.server_port
        return self.headers.get('Host') in (f'127.0.0.1:{port}', f'localhost:{port}')

    def do_POST(self):
        if self.path != '/command':
            return self.send_json(404, {'error': '알 수 없는 요청입니다.'})
        if not self.local_host() or self.headers.get('Origin') != f'http://{self.headers["Host"]}':
            return self.send_json(403, {'error': '로컬 실시간 화면에서 요청하세요.'})
        try:
            length = int(self.headers.get('Content-Length', '0'))
            if not 0 < length <= 1024 or self.headers.get_content_type() != 'application/json':
                raise ValueError
            self.connection.settimeout(3.)
            request = json.loads(self.rfile.read(length))
            if not isinstance(request, dict) or request.get('action') not in ('start', 'return', 'reset'):
                raise ValueError
        except (ValueError, OSError):
            return self.send_json(400, {'error': '요청 형식이 올바르지 않습니다.'})
        try:
            message = self.server.monitor.command(request['action'], request.get('place'))
        except ValueError as error:
            return self.send_json(409, {'error': str(error)})
        self.send_json(200, {'message': message})

    def send_json(self, status, data):
        body = json.dumps(data, ensure_ascii=False).encode()
        self.send_response(status)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--map-dir', type=Path, required=True)
    parser.add_argument('--parent', type=int)
    parser.add_argument('--port', type=int, default=0)
    parser.add_argument('--no-browser', action='store_true')
    args = parser.parse_args()
    stop = threading.Event()
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: stop.set())
    node = rclpy.create_node('porter_ui_monitor')
    with ThreadingHTTPServer(('127.0.0.1', args.port), Handler) as server:
        server.monitor = Monitor(node, args.map_dir)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        url = f'http://127.0.0.1:{server.server_port}/?live'
        print('Porter2 UI', url, flush=True)
        if not args.no_browser and (os.getenv('DISPLAY') or os.getenv('WAYLAND_DISPLAY')):
            try:
                subprocess.Popen(['xdg-open', url], start_new_session=True)
            except OSError as error:
                print(error, flush=True)
        try:
            while not stop.is_set() and rclpy.ok() and (not args.parent or args.parent == os.getppid()):
                rclpy.spin_once(node, timeout_sec=.25)
        except (ExternalShutdownException, KeyboardInterrupt):
            pass
        finally:
            server.shutdown()
            with server.monitor.command_lock:
                try:
                    server.monitor.stop_owned_drive()
                except ValueError as error:
                    print(f'Web Drive: {error}', flush=True)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
