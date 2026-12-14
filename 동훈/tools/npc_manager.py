"""One oncoming NPC per outbound trip, triggered by a GNSS road segment."""
import argparse
import json
import math
import time
from pathlib import Path
from npc_spawn_client import Client, models

ROOT = Path(__file__).resolve().parents[1]


def angle(a, b):
    return abs((a-b+180) % 360-180)


class Scenario:
    def __init__(self, config):
        links = {l['idx']: l['points'] for l in json.loads(
            (ROOT/'map_data/chungbuk_uni/link_set.json').read_text()) if not l.get('lazy_init')}
        t, p = config['trigger'], config['spawn']
        self.trigger, self.spawn = t, p
        road = links[t['link']]
        i, j = t['start_index'], t['end_index']
        lane = links[p['link']]
        k = p['index']
        end = p['destination_index']
        if not k < end < len(lane):
            raise ValueError('destination_index는 생성 지점보다 앞쪽의 같은 링크 인덱스여야 합니다.')
        self.destination = lane[end][:3]
        if not (0 <= i < j < len(road) and 0 <= k < len(lane)-1):
            raise ValueError('MGeo waypoint index 범위 오류')
        self.origin = road[i][:2]
        dx, dy = (road[j][n]-road[i][n] for n in range(2))
        self.length = math.hypot(dx, dy)
        self.unit = dx/self.length, dy/self.length
        self.bearing = math.degrees(math.atan2(dy, dx))
        x, y, z = lane[k]
        self.xyz = x, y, z+p['z_offset_m']
        self.heading = p['heading_deg']
        if self.heading is None:
            self.heading = math.degrees(math.atan2(lane[k+1][1]-y, lane[k+1][0]-x))
        if not (0 < p['speed_kmh'] <= 60 and 0 < p['clearance_m'] and
                0 < t['heading_tolerance_deg'] < 90 and t['min_speed_mps'] >= 0 and
                0 < t['lateral_tolerance_m'] and all(map(math.isfinite, (*self.xyz,self.heading)))):
            raise ValueError('NPC 설정값 오류')
        self.previous = None
        self.fired = set()

    def coordinates(self, x, y):
        dx, dy = x-self.origin[0], y-self.origin[1]
        u, v = self.unit
        return dx*u+dy*v, dy*u-dx*v

    def update(self, trip, x, y, heading, speed, now, offset=0.):
        t = self.trigger
        s,lateral = self.coordinates(x,y)
        # Keep the original right boundary. A matching left avoidance extends
        # only the left edge, including the entry and return transitions.
        tol = t['lateral_tolerance_m']
        if not (-tol <= lateral <= max(tol,offset+.5 if offset>0 else tol) and
                angle(heading,self.bearing) <= t['heading_tolerance_deg']):
            self.previous = None
            return False
        prev = self.previous
        self.previous = trip, s, now
        if (trip in self.fired or not prev or prev[0] != trip or
                not 0 < now-prev[2] <= .75 or not (prev[1] < s and 0 <= s <= self.length)
                or s-prev[1] > 2 + 9*(now-prev[2]) or not speed >= t['min_speed_mps']):
            return False
        self.fired.add(trip)
        return True


def replay(scenario):
    route = json.loads((ROOT/'recordings/global_path.json').read_text())
    points = route['points']
    count = 0
    for i, (a,b) in enumerate(zip(points,points[1:])):
        yaw = math.degrees(math.atan2(b[1]-a[1],b[0]-a[0]))
        if scenario.update(('replay',1),*a[:2],yaw,4.,i*.1):
            print(f'생성 조건 통과 GPS ({a[0]:.3f}, {a[1]:.3f})')
            count += 1
    print(f'저장 경로 모의 검사 {count}회, 실제 생성 없음')


def avoidance_offset(mission, latest, now):
    if 'bundle' not in latest or now-latest['bundle'][0]>.5:
        return 0.
    try:
        packet=json.loads(latest['bundle'][1].data)
        if any(packet[k]!=mission[k] for k in ('session','trip','digest')):
            return 0.
        if packet['planner_state'] not in ('AVOID_LEFT','RETURN') or packet['stop']:
            return 0.
        offset=float(packet['offset'])
        return offset if 0.<offset<=3.5 else 0.
    except (ValueError,KeyError,TypeError):
        return 0.


def run(scenario, dry, model):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import PoseStamped
    from morai_ros2_msgs.msg import EgoVehicleStatus, ObjectStatusList
    from std_msgs.msg import String

    client = Client()
    rclpy.init()
    node = Node('porter2_npc_preview' if dry else 'porter2_npc_manager')
    log = node.get_logger()
    latest = {}
    current = None
    pending = None
    last_report = -math.inf
    status = None

    def receive(key, msg):
        latest[key] = time.monotonic(), msg

    def tick():
        nonlocal current, pending, last_report, status
        now = time.monotonic()
        stale = [key for key in ('mission','gps','ego','objects')
                 if key not in latest or now-latest[key][0] > .5]
        if stale:
            scenario.previous = None
            if status!=tuple(stale) or now-last_report > 5:
                status=tuple(stale)
                log.info('입력 대기 ' + ', '.join(stale))
                last_report = now
            return
        mission = json.loads(latest['mission'][1].data)
        trip = mission['session'], mission['trip']
        if status!=(trip,mission['state']):
            log.info(f"입력 정상 (mission, gps, ego, objects) | {mission['state']} trip={trip[1]}")
            status=(trip,mission['state'])
            last_report=-math.inf
        if current != trip or mission['state'] != 'DRIVING_TO_DESTINATION':
            scenario.previous = None
            if client.actor is not None:
                client.cleanup()
                log.info('이전 시험 NPC 제거 완료')
            current, pending = trip, None
        if mission['state'] != 'DRIVING_TO_DESTINATION':
            return
        gps_time, gps = latest['gps']
        ego, objects = latest['ego'][1], latest['objects'][1]
        if pending:
            actor_id, started = pending
            npc = next((o for o in objects.npc_list if str(o.unique_id)==actor_id),None)
            if npc and latest['objects'][0]>started:
                dx,dy=npc.position.x-scenario.xyz[0],npc.position.y-scenario.xyz[1]
                yaw=math.radians(scenario.heading)
                forward=dx*math.cos(yaw)+dy*math.sin(yaw)
                if angle(npc.heading,scenario.heading)>45 or forward<-.5:
                    log.error('NPC 방향 불일치, 시험 차량 제거')
                    client.cleanup()
                    pending=None
                elif forward>=.5:
                    log.info(f'NPC {actor_id} 실제 전진 확인 {forward:.2f}m heading={npc.heading:.1f}')
                    pending=None
            if pending and now-started>5:
                log.error('5초간 NPC 실제 전진 미확인. 시험 차량을 정리합니다.')
                client.cleanup()
                pending=None
        if gps.header.frame_id != 'map' or (scenario.previous and gps_time == scenario.previous[2]):
            return
        pos = gps.pose.position
        offset=avoidance_offset(mission,latest,now)
        if trip not in scenario.fired and now-last_report>=3:
            s,d=scenario.coordinates(pos.x,pos.y)
            state='구간 통과, 다음 회차 대기' if s>scenario.length else '생성 구간 감시'
            log.info(f'{state} | 시작선까지 {-s:.1f}m, 횡편차 {d:+.2f}m, 회피량 {offset:.2f}m')
            last_report=now
        if not scenario.update(trip,pos.x,pos.y,ego.heading,
                               math.hypot(ego.velocity.x,ego.velocity.y),gps_time,offset):
            return
        log.info(f'GNSS 구간 진입 trip={trip[1]}')
        p = scenario.spawn
        for obj in objects.npc_list+objects.obstacle_list+objects.pedestrian_list+[ego]:
            if math.hypot(obj.position.x-scenario.xyz[0],obj.position.y-scenario.xyz[1]) < p['clearance_m']:
                log.warning('생성 지점 점유, 이번 회차 생략')
                return
        if dry:
            log.info('모의 모드, NPC 생성 요청 생략')
            return
        try:
            actor_id = client.spawn(scenario.xyz,scenario.heading,p['speed_kmh'],model,
                                    p['clearance_m'],scenario.destination)
        except Exception as exc:
            log.error(f'NPC 생성 또는 출발 실패 {exc}. 이번 회차에는 중복 요청하지 않습니다.')
            client.cleanup()
            return
        if client.recovered:
            log.warning(f'생성 응답 오류 후 신규 NPC {actor_id} 확인, 출발 설정 복구')
        pending = actor_id, time.monotonic()
        log.info(f'NPC 생성 및 목적지·출발 설정 완료 ID={actor_id}, /object_status 이동 확인 대기')

    try:
        for key, topic, kind in [('gps','/gps/map_pose',PoseStamped),
                                 ('ego','/ego_vehicle_status',EgoVehicleStatus),
                                 ('objects','/object_status',ObjectStatusList),
                                 ('bundle','/delivery/lattice_bundle',String),
                                 ('mission','/delivery/mission',String)]:
            node.create_subscription(kind,topic,lambda msg,k=key:receive(k,msg),qos_profile_sensor_data)
        node.create_timer(.04,tick)
        log.info(f'GNSS 진입 대기 model={model} dry_run={dry}')
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            client.cleanup()
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',type=Path,default=ROOT/'config/npc_scenario.json')
    parser.add_argument('--model')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--list-models',action='store_true')
    mode.add_argument('--dry-run',action='store_true')
    mode.add_argument('--replay',action='store_true')
    args = parser.parse_args()
    if args.list_models:
        print(*models(),sep='\n')
        return
    sc = Scenario(json.loads(args.config.read_text()))
    print(f"GNSS {sc.trigger['link']} → NPC {sc.spawn['link']} {sc.xyz} heading={sc.heading:.2f} {sc.spawn['speed_kmh']}km/h",flush=True)
    if args.replay:
        replay(sc)
        return
    model = args.model or sc.spawn['model']
    if not model and not args.dry_run:
        names = models()
        model = next((n for n in names if any(s in n.lower() for s in ('k5','sonata','avante'))),names[0])
    run(sc,args.dry_run,model)


if __name__ == '__main__':
    main()
