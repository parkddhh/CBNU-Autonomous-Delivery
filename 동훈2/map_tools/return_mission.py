"""배송/복귀 상태와 경로 검사. ROS와 제어 알고리즘에 의존하지 않는다."""
import hashlib
import math
import struct
import uuid
from pathlib import Path
import sys
sys.path.append(str(Path(__file__).resolve().parents[1]/'tools'))


def route_digest(points):
    return hashlib.sha256(b''.join(struct.pack('ddd', *p) for p in points)).hexdigest()


class Mission:
    def __init__(self):
        # 초기 위치 저장 여부는 배송 상태와 별도로 관리한다. 재시작 시 재확인한다.
        self.trip=0
        self.start = None
        self.state = 'IDLE'
        self.session = uuid.uuid4().hex
        self.digest = None
        self.delivery_arrived = False
        self.reason = '목적지를 선택하세요. 제어 입력 적용 확인 후 첫 출발 직전에 초기 위치를 자동 저장합니다.'

    def restore_start_for_return(self, saved):
        # 명시적 --resume-return에서만 이전 출발점을 복원한다. 자동 주행/목적지 재개는 하지 않는다.
        start=saved.get('start')
        if (not saved.get('initial_position_saved') or not isinstance(start,dict) or
                start.get('frame_id')!='map' or start.get('source')!='first_drive_command' or
                not all(isinstance(start.get(k),(int,float)) and math.isfinite(start[k])
                        for k in ('x','y','heading_deg'))):
            raise ValueError('복원할 유효한 자율주행 출발 위치가 없습니다.')
        self.start=dict(start)
        self.state='RETURN_BLOCKED'
        self.reason=f"저장 출발점 ({start['x']:.2f}, {start['y']:.2f}) 복원. 목적지 선택으로 배송 / r로 초기 위치 복귀."

    def save_start(self, x, y, heading):
        if self.state != 'IDLE':
            raise ValueError('배송 시작 후에는 초기 위치를 덮어쓸 수 없습니다.')
        if not all(math.isfinite(v) for v in (x, y, heading)):
            raise ValueError('유효하지 않은 초기 자세입니다.')
        self.start = dict(x=x, y=y, heading_deg=heading, frame_id='map')
        self.reason = 'INITIAL_POSITION_SAVED: 목적지를 선택하세요.'

    def replace_destination(self):
        # 목적지 재선택은 이전 경로/도착 승인을 취소한다. 복귀용 초기 위치는 유지한다.
        self.trip+=1;self.digest=None;self.delivery_arrived=False
        self.state='DESTINATION_REPLANNING'
        self.reason='새 목적지 선택: 이전 경로 초기화 후 현재 위치에서 다시 계산 중'

    def prepare_departure(self, points):
        # 목적지 선택은 출발 준비만 한다. 최초 출발 명령 전에는 초기 위치를 정하지 않는다.
        if self.state in ('DESTINATION_REPLANNING','DESTINATION_BLOCKED'):
            if len(points)<2 or any(len(p)!=3 or not all(math.isfinite(v) for v in p) for p in points):
                raise ValueError('유효한 경로가 없습니다.')
            self.digest=route_digest(points)
            self.state='DRIVING_TO_DESTINATION' if self.start is not None else 'READY_TO_DEPART'
            self.reason='마지막 선택 목적지 경로 생성 완료'
            return
        new_trip=self.state in ('RETURN_COMPLETED','RETURN_BLOCKED') and self.start is not None
        if not new_trip and (self.state not in ('IDLE','READY_TO_DEPART') or self.start is not None):
            raise ValueError('배송 시작 후 목적지를 변경할 수 없습니다.')
        if len(points)<2 or any(len(p)!=3 or not all(math.isfinite(v) for v in p) for p in points):
            raise ValueError('유효한 경로가 없습니다.')
        self.digest=route_digest(points)
        if new_trip:
            # 복귀 완료/출발점 복원 대기에서 사용자가 고른 새 목적지는 배송으로 승인한다. 원래 출발점은 유지한다.
            self.trip+=1;self.delivery_arrived=False
            self.state='DRIVING_TO_DESTINATION'
            self.reason='새 목적지 배송 시작: 기존 초기 위치 유지'
        else:
            self.state='READY_TO_DEPART'
            self.reason='출발 준비: ExternalCtrl에서 제어 입력 적용 확인 후 초기 위치 자동 저장'

    def accept_departure(self, event):
        if (self.state!='READY_TO_DEPART' or self.start is not None or
                event.get('session')!=self.session or event.get('digest')!=self.digest or event.get('trip',0)!=self.trip):
            return False
        start=event.get('start',{})
        if (not isinstance(start,dict) or start.get('frame_id')!='map' or
                not all(isinstance(start.get(k),(int,float)) and math.isfinite(start[k])
                        for k in ('x','y','heading_deg'))):
            return False
        self.start=dict(start)
        self.state='DRIVING_TO_DESTINATION'
        self.reason='초기 위치 자동 저장 완료: 배송 주행 중'
        return True

    def activate(self, points, returning=False):
        if self.start is None:
            raise ValueError('초기 위치가 저장되지 않았습니다.')
        if returning and self.state not in ('WAITING_FOR_RETURN','STOPPING_FOR_RETURN','RETURN_BLOCKED'):
            raise ValueError('복귀 요청 후 실제 정차를 확인해야 합니다.')
        if not returning and self.state != 'IDLE':
            raise ValueError('진행 중인 배송의 목적지는 변경할 수 없습니다.')
        if len(points) < 2 or any(len(p) != 3 or not all(math.isfinite(v) for v in p) for p in points):
            raise ValueError('유효한 경로가 없습니다.')
        self.digest = route_digest(points)
        self.state = 'RETURNING_TO_START' if returning else 'DRIVING_TO_DESTINATION'
        self.reason = self.state

    def arrive(self, session, digest, speed):
        if session != self.session or digest != self.digest or not math.isfinite(speed) or speed >= .15:
            return False
        if self.state == 'DRIVING_TO_DESTINATION':
            self.delivery_arrived = True
            self.state = 'WAITING_FOR_RETURN'
            self.reason = '배송 완료: 정차 유지. 지도 창 r 또는 복귀 버튼을 누르세요.'
        elif self.state == 'RETURNING_TO_START':
            self.state = 'RETURN_COMPLETED'
            self.reason = '초기 위치 복귀 완료: 정차 유지.'
        else:
            return False
        return True

    def record(self):
        return dict(session=self.session,trip=self.trip, state=self.state, digest=self.digest,
                    initial_position_saved=self.start is not None, start=self.start,
                    delivery_arrived=self.delivery_arrived, reason=self.reason)


def _route_from_match(router, start, goal):
    # 방향을 확인한 시작 링크를 고정하고 기존 MGeo 단방향 그래프 탐색을 재사용한다.
    from mgeo_routing import length
    if hasattr(router,'plan_from_match'):return router.plan_from_match(start,goal)
    first,_,tail,at=router.split(start);last,head,_,end=router.split(goal)
    a,b=router.links[start['link_id']],router.links[goal['link_id']]
    if a['idx']==b['idx'] and end>=at:
        ids=[a['idx']]
        points=[first]+a['points'][start['segment_index']+1:goal['segment_index']+1]+[last]
    else:
        middle=router.node_route(a['to_node_idx'],b['from_node_idx'])
        ids=[a['idx']]+middle+[b['idx']];points=list(tail)
        for idx in middle:router.append_connected(points,router.links[idx]['points'])
        router.append_connected(points,head)
    clean=[]
    for p in points:
        if not clean or math.dist(clean[-1],p)>1e-7:clean.append(list(p))
    return dict(status='ok',frame_id='map',start=start,goal=goal,link_ids=ids,points=clean,length_m=length(clean))


def plan_return(router, xy, start, heading_deg, entry_file=None, *, original_links=None):
    """현재 위치/방향에서 MGeo 그래프와 별도 복귀 진입 연결을 통해 출발점으로 간다."""
    from mgeo_routing import nearest_road,length
    from home_return_connections import build_connections
    if start is None:raise ValueError('초기 위치가 저장되지 않았습니다.')
    if not all(math.isfinite(v) for v in (*xy,heading_deg,start['x'],start['y'])):
        raise ValueError('현재 위치/초기 위치/방향이 유효하지 않습니다.')
    roads=list(router.links.values())
    goal=nearest_road(roads,start['x'],start['y'])
    connections=None
    entry_file=entry_file or Path(__file__).resolve().parents[1]/'routes/common_entry_prepared.json'
    manual_exists=(Path(entry_file).parent/'common_return_prepared.json').exists()
    if goal['distance_m']<=.35 and not manual_exists:
        goals=[(goal,None)]
    else:
        reference_roads=roads if original_links is None else original_links
        connections=build_connections(reference_roads,start,entry_file)
        goals=[(c['source_match'],c) for c in connections['connections']]
        # 이미 공통 복귀 경로 안에 있으면 처음 합류점으로 되돌아가지 않고 남은 수동 경로를 따른다.
        from left_lattice import Reference,angle
        c=connections['connections'][0];ref=Reference(c['points'])
        station,_,theta,distance=ref.project(*xy,math.radians(heading_deg))
        if distance<=1. and abs(angle(math.radians(heading_deg)-theta))<=math.radians(65):
            point,_=ref.at(station)
            import bisect
            suffix=[list(point)]+[list(p) for p in ref.points[bisect.bisect_right(ref.s,station):]]
            if len(suffix)>=2:
                return dict(status='ok',frame_id='map',start=c['source_match'],goal=goal,
                    link_ids=[c['id']],points=suffix,length_m=length(suffix),return_connections=connections,
                    manual_return_suffix=True)
    origins=[]
    for road in roads:
        m=nearest_road([road],*xy)
        delta=abs((heading_deg-math.degrees(m['road_heading'])+180)%360-180)
        if m['distance_m']<=3. and delta<=65.:
            origins.append((m,delta,None))
    # 공통 진입 구간에서 요청한 경우에도 출발 방향으로 도로까지 진행한 뒤 그래프로 복귀한다.
    import json
    entry_path=Path(entry_file) if entry_file else Path(__file__).resolve().parents[1]/'routes/common_entry_prepared.json'
    if entry_path.exists():
        entry=json.loads(entry_path.read_text())
        if entry.get('target_link') in router.links:
            match=nearest_road([dict(idx='COMMON_ENTRY',points=entry['points'])],*xy)
            delta=abs((heading_deg-math.degrees(match['road_heading'])+180)%360-180)
            if match['distance_m']<=1. and delta<=65.:
                i=match['segment_index'];f=match['fraction'];a,b=entry['points'][i:i+2]
                prefix=[[a[k]+(b[k]-a[k])*f for k in range(3)]]+entry['points'][i+1:]
                road=router.links[entry['target_link']]
                origin=nearest_road([road],*prefix[-1][:2])
                origins.append((origin,delta,prefix))
    if not origins:raise ValueError('현재 위치/방향에 연결되는 주행 도로가 없습니다.')
    options=[]
    for origin,delta,prefix in origins:
        for destination,connector in goals:
            try:
                route=_route_from_match(router,origin,destination)
                if route.get('legs'):
                    legs=route['legs']
                    if prefix is not None:
                        legs[0]['points']=prefix+legs[0]['points'][1:]
                        legs[0]['link_ids'].insert(0,'COMMON_ENTRY_FORWARD')
                    if connector:
                        if legs[-1]['kind']=='road':
                            legs[-1]['points']+=connector['points'][1:]
                            legs[-1]['link_ids'].append(connector['id'])
                        else:
                            legs.append(dict(kind='road',direction='forward',points=connector['points'],link_ids=[connector['id']]))
                        route['return_connections']=connections
                    if math.dist(legs[-1]['points'][-1][:2],(start['x'],start['y']))>.35:continue
                    route.update(points=legs[0]['points'],display_points=[p for leg in legs for p in leg['points']],
                                 length_m=sum(length(leg['points']) for leg in legs),
                                 link_ids=[key for leg in legs for key in leg['link_ids']])
                    options.append((route['length_m']+10*origin['distance_m']+.01*delta,route))
                    continue
                if prefix is not None:
                    route['points']=prefix+route['points'][1:]
                    route['link_ids'].insert(0,'COMMON_ENTRY_FORWARD')
                if connector:
                    route['points']+=connector['points'][1:]
                    route['link_ids'].append(connector['id'])
                    route['return_connections']=connections
                points=route['points']
                if len(points)<2:continue
                # 최종 구간도 제어기가 받는 실제 샘플로 저장한다. 큰 경로 조각을 뒤집지 않는다.
                sampled=[points[0]]
                for a,b in zip(points,points[1:]):
                    n=max(1,math.ceil(math.dist(a[:2],b[:2])/.25))
                    for i in range(1,n+1):
                        q=[a[k]+(b[k]-a[k])*i/n for k in range(3)]
                        if math.dist(sampled[-1],q)>1e-7:sampled.append(q)
                route['points']=sampled;route['length_m']=length(sampled)
                if math.dist(sampled[-1][:2],(start['x'],start['y']))>.35:continue
                options.append((route['length_m']+10*origin['distance_m']+.01*delta,route))
            except ValueError:continue
    if not options:raise ValueError('현재 도로에서 출발점까지 연결되는 단방향 경로가 없습니다.')
    return min(options,key=lambda item:item[0])[1]
