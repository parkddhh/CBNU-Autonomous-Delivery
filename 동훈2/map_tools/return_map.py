#!/usr/bin/env python3
"""기존 지도를 확장하는 배송/복귀 시험용 조정자. 차량 제어는 발행하지 않는다."""
import json
import math
import time
from pathlib import Path
from rclpy.qos import DurabilityPolicy
from std_msgs.msg import String
from map_with_common_entry import EntryMapGoal
import morai_map_window as window
from return_mission import Mission, plan_return, route_digest
from mgeo_routing import nearest_road
from maneuver_routing import ManeuverRouter
from common_entry_routing import EntryRouter
from map_ros_pump import map_call


class ReturnMap(EntryMapGoal):
    background_ros = True
    path_on_demand = False
    maneuver_file = Path(__file__).resolve().parents[1] / 'routes/three_point_maneuver_prepared.json'
    fixed_return_stop = None
    def __init__(self, args):
        super().__init__(args)
        self.path_digest=None;self.last_full_path_publish=-math.inf
        self.path_readers=set();self.path_resend=False
        self.path_heartbeat_pub=self.create_publisher(String,'/delivery/path_heartbeat',1)
        self.mission = Mission()
        self.itinerary=None;self.leg_index=0;self.leg_changed=-math.inf
        if self.maneuver_file is not None:
            self.router=ManeuverRouter(self.links,self.maneuver_file)
            self.entry_router=EntryRouter(self.router,self.entry_file,args.map_dir)
        if getattr(args,'resume_return',False):
            saved=json.loads((args.goal_file.parent/'return_initial_position.json').read_text())
            self.mission.restore_start_for_return(saved)
        self.mission_pub = self.create_publisher(String, '/delivery/mission', 1)
        self.event_sub = self.create_subscription(String, '/delivery/event', self.on_event, 10)
        self.mission_timer = self.create_timer(.1, self.publish_mission)

    def publish_route(self,route):
        if route is not None and route.get('legs'):
            self.itinerary=route['legs'];self.leg_index=0;self.leg_changed=time.monotonic()
        elif route is None:
            self.itinerary=None;self.leg_index=0
        super().publish_route(route)
        self.path_digest=route_digest(route['points']) if route else None
        self.last_full_path_publish=time.monotonic()
        self.path_resend=route is not None

    def repeat_path(self):
        if self.path_message is None:
            return
        self.path_heartbeat_pub.publish(String(data=json.dumps(dict(digest=self.path_digest,session=self.mission.session,trip=self.mission.trip))))
        now=time.monotonic()
        readers=set()
        if self.path_on_demand:
            readers={tuple(endpoint.endpoint_gid) for endpoint in self.get_subscriptions_info_by_topic('/global_path')
                     if endpoint.qos_profile.durability != DurabilityPolicy.TRANSIENT_LOCAL}
        managed=(self.path_on_demand and self.mission.state in ('DRIVING_TO_DESTINATION','RETURNING_TO_START')
                 and [e.node_name for e in self.get_publishers_info_by_topic('/porter2/lidar/detections')]==['porter_hybrid_lidar'])
        if managed:
            # The transient-local path is already cached for durable readers.
            # Send once more after a mission change, and once for new volatile readers.
            self.path_readers.intersection_update(readers)
            if now-self.last_full_path_publish<.25 or not (self.path_resend or readers-self.path_readers):
                return
        elif now-self.last_full_path_publish<(.2 if now-self.leg_changed<1. else 2.):
            return
        self.path_message.header.stamp=self.get_clock().now().to_msg()
        self.path_pub.publish(self.path_message)
        self.last_full_path_publish=now
        self.path_readers=readers
        self.path_resend=False

    def stationary(self):
        now = time.monotonic()
        if (self.entry_ego_time is None or now-self.entry_ego_time > .5 or
                self.last_gps_monotonic is None or now-self.last_gps_monotonic > .5):
            raise ValueError('신선한 GNSS/차량 상태가 필요합니다.')
        e = self.entry_ego
        if not all(math.isfinite(v) for v in (*self.latest_xy, e.heading, e.velocity.x, e.velocity.y, e.position.x, e.position.y)):
            raise ValueError('GNSS/차량 상태가 유효하지 않습니다.')
        if abs(self.entry_ego_time-self.last_gps_monotonic) > .2:
            raise ValueError('GNSS/차량 수신 시각 차이가 큽니다.')
        if math.hypot(e.velocity.x, e.velocity.y) >= .15:
            raise ValueError('차량을 완전히 정차하세요.')
        if math.dist(self.latest_xy, (e.position.x, e.position.y)) > 3.:
            raise ValueError('GNSS와 ego 좌표계가 일치하지 않습니다.')
        return e

    def mission_record(self):
        record=self.mission.record()
        itinerary=getattr(self,'itinerary',None)
        if itinerary:
            leg=itinerary[self.leg_index]
            record.update(leg_index=self.leg_index,leg_count=len(itinerary),direction=leg['direction'],
                          maneuver_index=leg.get('maneuver_index'),
                          maneuver_artifact_sha256=leg.get('maneuver_artifact_sha256'))
        return record

    def advance_leg(self):
        itinerary=getattr(self,'itinerary',None)
        if not itinerary or self.leg_index>=len(itinerary)-1:return False
        self.leg_index+=1;self.leg_changed=time.monotonic();leg=itinerary[self.leg_index]
        # A new request number invalidates old paths, arrival reports, bundles,
        # and pending steering. Pose and original departure position stay intact.
        self.mission.trip+=1;self.mission.digest=route_digest(leg['points'])
        self.mission.reason=f"방향 전환 경로 {self.leg_index+1}/{len(itinerary)}: {leg['direction']}"
        self.plan_status=self.mission.reason
        self.mission_pub.publish(String(data=json.dumps(self.mission_record(),ensure_ascii=False)))
        route=dict(self.route,points=leg['points'],active_leg=self.leg_index)
        route.pop('legs',None)
        self.publish_route(route);self.route=route
        return True

    def publish_mission(self):
        # A button press may race the next GPS/ego callbacks. Retry on fresh
        # inputs here rather than relying solely on a separate driver's ACK.
        if self.mission.state=='STOPPING_FOR_RETURN':
            try:self.stationary()
            except ValueError as error:
                self.mission.reason='복귀 요청 접수 / 정차·입력 확인 대기: '+str(error)
                self.plan_status=self.mission.reason
            else:self.finish_return_request()
        self.mission_pub.publish(String(data=json.dumps(self.mission_record(), ensure_ascii=False)))

    def on_event(self, msg):
        try:
            event = json.loads(msg.data)
            if event.get('event')=='departure_captured':
                # 제어기가 첫 가속 직전에 저장한 자세를 사용한다. 정차 안정화 대기는 없다.
                if (self.mission.state!='READY_TO_DEPART' or event.get('session')!=self.mission.session or
                        event.get('digest')!=self.mission.digest or event.get('trip',0)!=self.mission.trip):return
                # 파일 저장 실패 시 승인하지 않아 제어기는 계속 브레이크를 유지한다.
                candidate=Mission()
                candidate.session=self.mission.session
                candidate.state=self.mission.state;candidate.digest=self.mission.digest;candidate.trip=self.mission.trip
                if not candidate.accept_departure(event):return
                target=self.args.goal_file.parent/'return_initial_position.json'
                target.parent.mkdir(parents=True,exist_ok=True)
                temporary=target.with_suffix('.tmp')
                temporary.write_text(json.dumps(candidate.record(),ensure_ascii=False,indent=2)+'\n')
                temporary.replace(target)
                self.mission.accept_departure(event)
                return
            if (event.get('event')=='return_stopped' and self.mission.state=='STOPPING_FOR_RETURN' and
                    event.get('session')==self.mission.session and event.get('digest')==self.mission.digest):
                self.finish_return_request()
                return
            e = self.stationary()
            if (event.get('event') == 'arrived' and event.get('phase') == self.mission.state and
                    event.get('trip',0)==self.mission.trip):
                if (event.get('session')==self.mission.session and event.get('digest')==self.mission.digest
                        and math.hypot(e.velocity.x,e.velocity.y)<.15 and self.advance_leg()):return
                self.mission.arrive(event.get('session'), event.get('digest'), math.hypot(e.velocity.x,e.velocity.y))
        except (ValueError, TypeError, OSError):
            pass

    def on_goal(self, msg):
        # 잘못된 클릭이나 이동 중 요청으로 기존 경로를 훼손하지 않는다.
        self.goal_rejection=None
        if msg.header.frame_id!='map':
            self.goal_rejection='목적지 좌표계는 map이어야 합니다.';return None
        p=msg.pose.position
        if not all(math.isfinite(v) for v in (p.x,p.y)):
            self.goal_rejection='목적지 좌표가 유효하지 않습니다.';return None
        fresh=self.entry_ego_time is not None and time.monotonic()-self.entry_ego_time<=.7
        speed=math.hypot(self.entry_ego.velocity.x,self.entry_ego.velocity.y) if fresh else math.nan
        if not math.isfinite(speed) or speed>=.15:
            self.goal_rejection='차량 정차 후 목적지를 변경하세요. 기존 경로는 유지합니다.';return None
        selected=nearest_road(self.links,p.x,p.y)
        if selected['distance_m']>min(self.args.max_snap,3.):
            self.goal_rejection='도로 가까운 목적지 또는 저장 장소를 선택하세요.';return None
        # 마지막으로 받은 유효한 선택만 남기고, 같은 좌표여도 새 배송 번호로 재계산한다.
        self.mission.replace_destination()
        self.route=None;self.route_pending=False;self.selected_goal=None
        self.plan_status=self.mission.reason
        self.mission_pub.publish(String(data=json.dumps(self.mission_record(),ensure_ascii=False)))
        self.publish_route(None)
        return super().on_goal(msg)

    def plan_route(self):
        super().plan_route()
        if self.route is not None:
            if self.mission.state in ('IDLE','READY_TO_DEPART','RETURN_COMPLETED','RETURN_BLOCKED','DESTINATION_REPLANNING','DESTINATION_BLOCKED'):
                try:self.mission.prepare_departure(self.route['points'])
                except ValueError as error:
                    self.route=None;self.route_pending=False;self.mission.digest=None
                    self.mission.state='DESTINATION_BLOCKED'
                    self.plan_status='새 목적지 경로 확인 실패: '+str(error)
                    self.mission.reason=self.plan_status;self.publish_route(None)
            else:
                # 복귀/도착 대기에서도 경로는 표시하되 주행 승인과 초기 위치는 유지한다.
                # 대기 상태는 제어기에서 항상 브레이크이므로 클릭만으로 재출발하지 않는다.
                self.mission.reason='목적지 경로 미리보기 완료 / 정차 유지. 복귀하려면 r을 누르세요.'
        else:
            # 실패한 새 목적지의 이전 준비 승인을 남기지 않는다.
            if self.mission.state=='DESTINATION_REPLANNING':
                self.mission.state='DESTINATION_BLOCKED';self.mission.digest=None
            elif self.mission.start is None:
                self.mission.state='IDLE';self.mission.digest=None
            self.mission.reason=self.plan_status

    def request_return(self):
        if self.mission.start is None:
            self.mission.reason='아직 자율주행 출발 위치가 저장되지 않았습니다.'
            return
        if self.mission.state not in ('DRIVING_TO_DESTINATION','WAITING_FOR_RETURN','RETURN_BLOCKED','DESTINATION_BLOCKED'):
            self.mission.reason='복귀 요청 처리 중이거나 이미 복귀 완료 상태입니다.'
            return
        # 배송 완료 여부와 무관하게 사용자 명령을 접수한다. 새 경로는 실제 정차 후에만 적용한다.
        self.route_pending=False;self.selected_goal=None
        self.mission.state='STOPPING_FOR_RETURN'
        self.mission.reason='복귀 요청 접수: 먼저 정차한 뒤 현재 위치에서 복귀 경로를 생성합니다.'
        self.plan_status=self.mission.reason
        # Publish the request before planning; the controller holds the brake.
        if getattr(self,'mission_pub',None) is not None:
            self.mission_pub.publish(String(data=json.dumps(self.mission_record(),ensure_ascii=False)))
        try:self.stationary()
        except ValueError as error:
            self.mission.reason='복귀 요청 접수 / 정차·입력 확인 대기: '+str(error)
            self.plan_status=self.mission.reason
            return
        self.finish_return_request()

    def finish_return_request(self):
        try:
            e=self.stationary()
            stop = self.fixed_return_stop or self.mission.start
            if math.dist(self.latest_xy,(stop['x'],stop['y']))<=1.2:
                self.mission.state='RETURN_COMPLETED'
                self.mission.reason='이미 복귀 정지점에 도착하여 정차 중입니다.'
                self.plan_status=self.mission.reason
                self.publish_route(None);self.route=None
                return
            route=plan_return(self.router,self.latest_xy,stop,e.heading,self.entry_file,
                              original_links=self.original_links)
            connections=route.get('return_connections')
            if connections is not None:
                target=self.entry_file.parent/'return_connections.json'
                temporary=target.with_suffix('.tmp')
                temporary.write_text(json.dumps(connections,ensure_ascii=False,indent=2)+'\n')
                temporary.replace(target)
            self.publish_route(route)
            self.route=route
            self.mission.activate(route['points'],returning=True)
            self.mission.reason=f"복귀 중: 새 Global Path {route['length_m']:.1f}m"
            self.plan_status=self.mission.reason
        except (ValueError,OSError) as error:
            self.mission.state='RETURN_BLOCKED'
            self.mission.reason='복귀 경로 생성 대기 / 정차 유지: '+str(error)
            self.plan_status=self.mission.reason
            self.get_logger().warning(self.mission.reason)


class ReturnWindow(window.MapWindow):
    maneuver_file = ReturnMap.maneuver_file
    def __init__(self, root, args, links, node=None):
        self.maneuver_preview=None;self.maneuver_preview_error=None
        try:
            from maneuver_geometry import load_preview
            if self.maneuver_file is not None:
                self.maneuver_preview=load_preview(self.maneuver_file,links)
        except (OSError,ValueError,KeyError,TypeError) as error:
            self.maneuver_preview_error=str(error)
        super().__init__(root, args, links, node)
        if node is not None:
            bar = window.tk.Frame(root)
            bar.pack(fill='x',before=self.canvas)
            window.tk.Button(bar, text='복귀 (r)', command=self.request_return).pack(side='left')
            self.mission_text=window.tk.StringVar(value=node.mission.reason)
            window.tk.Label(bar,textvariable=self.mission_text,anchor='w').pack(side='left',padx=8)
            self.update_mission_text()
            # r은 지도 창에 포커스가 있을 때만 처리하여 MORAI 내부 키와 충돌하지 않는다.
            root.bind('<KeyPress-r>', self.request_return)
            root.bind('<KeyPress-R>', self.request_return)

    def fit_maneuver(self):
        preview=getattr(self,'maneuver_preview',None)
        if preview is None:return
        points=[p for segment in preview['segments'] for p in segment['points']]
        xs=[p[0] for p in points];ys=[p[1] for p in points]
        self.cx=(min(xs)+max(xs))/2;self.cy=(min(ys)+max(ys))/2
        self.scale=.8*min(self.canvas.winfo_width()/max(15.,max(xs)-min(xs)+8.),
                          self.canvas.winfo_height()/max(15.,max(ys)-min(ys)+8.))
        self.redraw()

    def redraw(self):
        super().redraw()
        if self.route and self.route.get('display_points'):
            coords=[v for p in self.route['display_points'] for v in self.screen(*p[:2])]
            self.canvas.create_line(*coords,fill='#ffe066',width=5,arrow=window.tk.LAST)
        preview=getattr(self,'maneuver_preview',None)
        if preview is not None:
            colors=('#2196f3',)*3
            for i,segment in enumerate(preview['segments']):
                coords=[v for p in segment['points'] for v in self.screen(*p[:2])]
                if len(coords)>=4:
                    self.canvas.create_line(*coords,fill=colors[i],width=4,arrow=window.tk.LAST,
                                            dash=(8,4) if segment['direction']=='reverse' else ())
                if i<2:
                    x,y=self.screen(*segment['points'][-1][:2])
                    self.canvas.create_oval(x-6,y-6,x+6,y+6,fill=colors[i],outline='white')
        elif getattr(self,'maneuver_preview_error',None):
            self.canvas.create_text(12,34,anchor='nw',fill='#ff7979',text='전후진 경로 표시 실패: '+self.maneuver_preview_error)

    def request_return(self,event=None):
        map_call(self.node, self.request_return_serialized)
        self.route=self.node.route
        self.route_text.set(self.node.plan_status)
        self.mission_text.set(self.node.mission.reason)
        self.redraw()
        return 'break'

    def request_return_serialized(self):
        try:
            self.node.request_return()
        except Exception as error:
            # Tk otherwise prints a traceback outside the map while leaving the
            # old "arrived" text visible. Expose the error and keep brake hold.
            import traceback
            self.node.mission.state='RETURN_BLOCKED'
            self.node.mission.reason='복귀 처리 오류 / 정차 유지: '+str(error)
            self.node.plan_status=self.node.mission.reason
            self.node.get_logger().error(traceback.format_exc())

    def update_mission_text(self):
        self.mission_text.set(self.node.mission.reason)
        self.root.after(100,self.update_mission_text)


if __name__ == '__main__':
    window.MapGoal = ReturnMap
    window.MapWindow = ReturnWindow
    window.main()
