#!/usr/bin/env python3
"""Obstacle-free click-to-goal demo. Dynamic PP/PID; --drive publishes controls."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from delivery_gate import DeliveryGate
import hashlib
import math
import struct
import signal
import time
from pathlib import Path as FilePath

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import Bool,String
from visualization_msgs.msg import Marker
from morai_ros2_msgs.msg import EgoVehicleStatus,CtrlCmd,ObjectStatusList
from morai_ros2_msgs.srv import EventCmd
from goal_control import GoalControl,DriveConfig
from morai_path_message import path_message
from drive_safety import RollbackGuard,FeedbackGuard,normalized_steering,planner_fingerprint
from installed_path_guard import InstalledPathGuard
from map_speed_zones import MapSpeedZones
from front_axle_turn_gate import FrontAxleTurnGates
from maneuver_control import ManeuverControl,GearShift
from maneuver_request import resolve_leg
from npc_departure import NPC_STANDSTILL_MPS,NpcStop,TEST_NPC_SPEED_KMH,brake_npc,raise_running_npc_speed,select_parked_npcs,start_npc
from mgeo_routing import load_links


class GoalDrive(Node):
    def __init__(self,args):
        super().__init__('morai_goal_drive');self.args=args
        self.control=None;self.digest=None;self.ego=None;self.gps=None
        # 배송 승인/정차 래치는 기존 PP/PID 계산과 별도로 관리한다.
        self.departure_event=None
        self.delivery_gate=DeliveryGate()
        self.delivery_sub=self.create_subscription(String,'/delivery/mission',self.on_delivery,1)
        self.delivery_event_pub=self.create_publisher(String,'/delivery/event',10)
        self.bundle_sub=self.create_subscription(String,'/delivery/lattice_bundle',self.on_bundle,1)
        self.bundle=None;self.bundle_time=-math.inf
        self.current_points=None;self.maneuver_controller=None;self.maneuver_key=None
        self.gear_shift=GearShift();self.gear_client=None
        self.received={};self.last_tick=time.monotonic();self.last_log=0.;self.stopping=False
        self.last_visual=0.
        self.use_lattice=getattr(args,'use_lattice',False)
        self.return_file = getattr(args, 'return_file', None) or FilePath(__file__).resolve().parents[1]/'routes/common_return_prepared.json'
        self.path_guard=InstalledPathGuard(args.map_dir,args.entry_file,return_file=self.return_file)
        self.map_speed_zones=MapSpeedZones(args.map_dir,return_file=self.return_file,
                                           entry_file=args.entry_file,
                                           entry_limit_kmh=getattr(args,'entry_limit_kmh',None))
        self.route_speed_profile=None;self.turn_gates=None
        self.path_error=None
        self.expected_planner_revision=planner_fingerprint() if self.use_lattice else None
        self.planner_revision=None
        stop_above_kmh=getattr(args,'overspeed_stop_above_kmh',None)
        stop_kmh=stop_above_kmh if stop_above_kmh is not None else getattr(args,'overspeed_stop_kmh',None)
        self.feedback=FeedbackGuard(overspeed_stop_mps=stop_kmh/3.6 if stop_kmh is not None else None,
                                    overspeed_stop_exclusive=stop_above_kmh is not None) if args.drive else None
        self.rollback_guard=RollbackGuard() if args.max_kmh>5. else None
        self.mode_setup_pending=bool(args.drive and (args.set_external_control or getattr(args,"auto_external_control",False)))
        self.mode_setup_error=None
        self.lattice_path=None;self.lattice_stop=True;self.lattice_speed=0.
        self.path_sub=self.create_subscription(Path,'/global_path',self.on_path,1)
        self.path_heartbeat_sub=self.create_subscription(String,'/delivery/path_heartbeat',self.on_path_heartbeat,1)
        self.ego_sub=self.create_subscription(EgoVehicleStatus,args.ego_topic,self.on_ego,
            QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
        self.gps_sub=self.create_subscription(PoseStamped,'/gps/map_pose',self.on_gps,1)
        self.local_pub=self.create_publisher(Path,'/goal_drive/tracking_path' if self.use_lattice else '/local_path',1)
        if self.use_lattice:
            self.version_sub=self.create_subscription(String,'/lattice/code_revision',self.on_planner_revision,1)
            # 제어 입력은 atomic bundle 하나만 구독한다. 기존 별도 토픽은 lattice가 RViz/기록용으로 유지한다.
            self.lattice_status_sub=self.create_subscription(String,'/lattice/status',self.on_lattice_status,1)
        self.state_pub=self.create_publisher(String,'/goal_drive/status',1)
        self.arrival_pub=self.create_publisher(Bool,'/goal_drive/arrived',1)
        self.preview_pub=self.create_publisher(CtrlCmd,'/goal_drive/control_preview',1)
        self.vehicle_pub=self.create_publisher(Marker,'/goal_drive/vehicle',1)
        self.command_pub=self.create_publisher(CtrlCmd,'/ctrl_cmd',1) if args.drive else None
        if getattr(args,'start_npc',False):
            self.npc_objects=None
            self.npc_objects_at=-math.inf
            self.npc_starts={}
            self.npc_stops={}
            self.npc_started=False
            self.npc_departure_skipped=False
            self.npc_restart_gate_used=set()
            self.npc_restart_grace_until=-math.inf
            self.npc_pool=ThreadPoolExecutor(max_workers=16,thread_name_prefix='morai-npc')
            self.npc_braking_pub=self.create_publisher(String,'/goal_drive/test_npc_braking',32)
            self.npc_stop_pub=self.create_publisher(String,'/goal_drive/test_npc_stopped',32)
            self.npc_sub=self.create_subscription(ObjectStatusList,'/object_status',self.on_npc_objects,
                QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
        if getattr(args, 'raise_npc_speed', False):
            self.running_npc_id = None
            self.running_npc_request = None
            self.running_npc_feedback_at = None
            self.running_npc_wait_log_at = -math.inf
            self.npc_pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='morai-npc-speed')
            self.npc_sub = self.create_subscription(
                ObjectStatusList, '/object_status', self.on_running_npc_objects,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.control_period=1./args.control_hz
        self.timer=self.create_timer(self.control_period,self.tick)
        mode='lattice obstacle avoidance' if self.use_lattice else 'obstacle-free mode'
        self.get_logger().info(f"{'DRIVE' if args.drive else 'PREVIEW'}; {args.max_kmh:g} km/h limit; position={args.position_source}; {mode}; control={args.control_hz:g} Hz; steer_sign={args.steer_sign:+g}")

    def on_delivery(self,msg):
        try:
            old=(self.delivery_gate.session,self.delivery_gate.trip)
            self.delivery_gate.receive(json.loads(msg.data),time.monotonic())
            if old[0] is not None and old!=(self.delivery_gate.session,self.delivery_gate.trip):
                # 같은 경로 재선택에서도 PID/도착 상태/이전 local path를 재사용하지 않는다.
                self.control=None;self.digest=None;self.bundle=None;self.bundle_time=-math.inf
        except (ValueError,TypeError):pass

    def on_bundle(self,msg):
        try:
            bundle=json.loads(msg.data)
            if not isinstance(bundle,dict):return
            points=bundle['points'];speed=bundle['speed']
            if not isinstance(bundle['stop'],bool) or not math.isfinite(speed) or speed<0:return
            if any(len(p)!=3 or not all(math.isfinite(v) for v in p) for p in points):return
            self.bundle=bundle;self.bundle_time=time.monotonic()
        except (ValueError,KeyError,TypeError):pass

    def capture_departure(self,result,now,digest):
        m=self.delivery_gate.message
        if (m is None or now-self.delivery_gate.received>.5 or m.get('state')!='READY_TO_DEPART' or
                m.get('digest')!=digest or self.command_pub is None):return
        pending=getattr(self,'departure_event',None)
        if pending is not None and (pending.get('digest')!=digest or pending.get('trip',0)!=m.get('trip',0)):
            self.departure_event=None;pending=None
        if pending is None:
            # 모든 기존 안전 검사를 통과한 첫 가속 예정 틱에서만 저장한다.
            feedback=getattr(self,'feedback',None)
            if (feedback is None or not feedback.verified or feedback.fault or
                    result.get('state')!='DRIVING' or result.get('accel',0.)<=0. or
                    result.get('brake',1.)>0.):return
            if (self.gps is None or self.ego is None or self.gps.header.frame_id!='map' or
                    now-self.received.get('gps',-math.inf)>.7 or
                    now-self.received.get('ego',-math.inf)>.5):return
            p=self.gps.pose.position;e=self.ego
            heading=e.heading+getattr(self.args,'heading_offset_deg',0.)
            if not all(math.isfinite(v) for v in (p.x,p.y,heading)):return
            pending=dict(event='departure_captured',session=m['session'],trip=m.get('trip',0),digest=digest,
                start=dict(x=p.x,y=p.y,heading_deg=heading,frame_id='map',
                           source='first_drive_command',captured_monotonic=now))
            # 저장 실패 시 가속하지 않는다. 확인 응답을 받을 때까지 같은 자세를 재전송한다.
            target=FilePath(__file__).resolve().parents[1]/'recordings/departure_pose.json'
            target.parent.mkdir(parents=True,exist_ok=True)
            temporary=target.with_suffix('.tmp')
            temporary.write_text(json.dumps(pending,ensure_ascii=False,indent=2)+'\n')
            temporary.replace(target)
            self.departure_event=pending
        self.delivery_event_pub.publish(String(data=json.dumps(pending)))

    def delivery_filter(self,result,now):
        # 지도 승인 불일치 문구로 실제 경로 검증 실패 원인을 덮어쓰지 않는다.
        if getattr(self,'path_error',None):
            return dict(state='STOP',reason=self.path_error,accel=0.,brake=1.,steer=0.,points=[],target_speed=0.)
        digest=self.digest.hex() if self.digest is not None else None
        try:self.capture_departure(result,now,digest)
        except OSError as error:
            return self.control.halt('출발 위치 저장 실패: '+str(error))
        # 주행 중 복귀 요청도 먼저 브레이크를 적용하고 실제 정차를 확인한다.
        m=self.delivery_gate.message
        if m is not None and now-self.delivery_gate.received<=.5 and m.get('state')=='STOPPING_FOR_RETURN':
            e=self.ego
            if (e is not None and now-self.received.get('ego',-math.inf)<=.5 and
                    math.hypot(e.velocity.x,e.velocity.y)<.15 and e.brake>=.8):
                self.delivery_event_pub.publish(String(data=json.dumps(dict(
                    event='return_stopped',session=m['session'],digest=m['digest']))))
        reason=self.delivery_gate.reason(digest,now)
        if self.delivery_gate.active is not None:
            self.delivery_event_pub.publish(String(data=json.dumps(self.delivery_gate.active)))
        if reason:
            if (m and m.get('state')=='READY_TO_DEPART' and now-self.delivery_gate.received<=.5
                    and result.get('state')=='STOP' and result.get('reason')):
                return result
            return (self.control.halt(reason,'ARRIVED' if self.delivery_gate.arrival_hold(digest) else 'STOP') if self.control else
                    dict(state='STOP',reason=reason,accel=0.,brake=1.,steer=0.,points=[],target_speed=0.))
        if result['state']=='ARRIVED':
            # 기존 거리/실제 속도 조건으로 ARRIVED가 된 경우에만 임무를 완료한다.
            event=self.delivery_gate.arrived(digest)
            self.delivery_event_pub.publish(String(data=json.dumps(event)))
        return result

    def on_path_heartbeat(self,msg):
        try:
            digest=json.loads(msg.data).get('digest')
            packet=json.loads(msg.data);gate=getattr(self,'delivery_gate',None);m=gate.message if gate is not None else None
            if m is not None and (packet.get('session')!=m['session'] or packet.get('trip')!=self.delivery_gate.trip):return
            if self.digest is not None and digest==self.digest.hex():
                self.received['path']=time.monotonic()
        except (ValueError,TypeError,AttributeError):pass

    def on_path(self,msg):
        self.received['path']=time.monotonic()
        self.path_error=None
        if msg.header.frame_id!='map' or len(msg.poses)<2:
            self.control=None;self.digest=None;return
        points=[(p.pose.position.x,p.pose.position.y,p.pose.position.z) for p in msg.poses]
        self.current_points=points
        digest=hashlib.sha256(b''.join(struct.pack('ddd',*p) for p in points)).digest()
        guard=getattr(self,'path_guard',None)
        if guard is not None:
            self.path_error=guard.validate(points,digest)
            if self.path_error:
                self.control=None;self.digest=None;return
        if digest!=self.digest:
            try:
                a=self.args
                self.control=GoalControl(points,DriveConfig(max_speed=a.max_kmh/3.6,wheelbase=a.wheelbase,
                                                          kp=a.kp,ki=a.ki,kd=a.kd,
                                                          throttle_limit=getattr(a,'throttle_limit',.25),
                                                          lateral_acceleration=getattr(a,'curve_lateral_accel',.65),
                                                          comfort_deceleration=getattr(a,'curve_preview_deceleration',.6),
                                                          curve_min_speed=(a.curve_min_kmh/3.6
                                                                           if getattr(a,'curve_min_kmh',None) is not None
                                                                           else DriveConfig.curve_min_speed),
                                                          acceleration_limit=getattr(a,'target_acceleration',.35),
                                                          fixed_lookahead_m=getattr(a,'fixed_lookahead_m',None),
                                                          stanley=getattr(a,'stanley',False),
                                                          max_steer=math.radians(getattr(a,'max_steer_deg',36.25)),
                                                          max_cross_track=5.5 if getattr(self,'use_lattice',False) else 2.,
                                                          arrive_radius=1.2 if getattr(self,'use_lattice',False) else .9))
                zones=getattr(self,'map_speed_zones',None)
                if zones is not None:
                    zones=MapSpeedZones(a.map_dir,return_file=self.return_file,
                                        entry_file=a.entry_file,
                                        entry_limit_kmh=getattr(a,'entry_limit_kmh',None))
                self.route_speed_profile=zones.bind(points) if zones is not None else None
                self.turn_gates=(FrontAxleTurnGates(self.route_speed_profile.ref,self.route_speed_profile.gates)
                                 if self.route_speed_profile is not None else None)
                self.digest=digest
                self.get_logger().info(f'New route: {self.control.ref.length:.1f} m; destination {points[-1][:2]}')
            except ValueError:
                self.control=None;self.digest=None

    def on_ego(self,msg):
        now=time.monotonic();self.ego=msg;self.received['ego']=now
        speed=math.hypot(msg.velocity.x,msg.velocity.y)
        guard=getattr(self,'rollback_guard',None)
        if guard is not None:
            stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            shift=getattr(self,'gear_shift',None)
            expected_reverse=shift is not None and shift.gear==2
            yaw=math.radians(msg.heading+getattr(self.args,'heading_offset_deg',0.))+(math.pi if expected_reverse else 0.)
            allow_rollback=now<getattr(self,'npc_restart_grace_until',-math.inf)
            if allow_rollback:
                x0,y0,departure_yaw=self.npc_restart_origin
                displacement=((msg.position.x-x0)*math.cos(departure_yaw)
                              +(msg.position.y-y0)*math.sin(departure_yaw))
                if displacement<=-.5 or displacement>=.5:
                    self.npc_restart_grace_until=-math.inf
                    allow_rollback=False
                    if displacement<=-.5:guard.fault=True
            bundle=getattr(self,'bundle',None) or {}
            stationary_brake=(bundle.get('encounter')=='lidar_yield_only'
                              and msg.brake>=.8 and msg.accel<=.05 and speed<.3)
            guard.observe(stamp,msg.position.x,msg.position.y,yaw,allow_rollback=allow_rollback,
                          stationary_brake=stationary_brake)
        if self.control is not None:self.control.measured_speed=speed
        feedback=getattr(self,'feedback',None)
        if feedback is not None:feedback.observe(now,msg.accel,msg.brake,speed)
    def on_gps(self,msg):
        if msg.header.frame_id=='map':self.gps=msg;self.received['gps']=time.monotonic()

    def on_local_path(self,msg):
        self.lattice_path=msg if msg.header.frame_id=='map' else None
        self.received['local']=time.monotonic()
    def on_lattice_stop(self,msg):self.lattice_stop=msg.data;self.received['lattice_stop']=time.monotonic()
    def on_lattice_speed(self,msg):self.lattice_speed=msg.data;self.received['lattice_speed']=time.monotonic()
    def on_lattice_status(self,msg):
        self.lattice_status=msg.data
        self.received['lattice_status']=time.monotonic()

    def on_planner_revision(self,msg):
        self.planner_revision=msg.data;self.received['planner_revision']=time.monotonic()

    def request_maneuver_gear(self,gear):
        name=getattr(self.args,'event_service','/Service_MoraiEventCmd')
        if self.gear_client is None:
            names=[n for n,types in self.get_service_names_and_types() if 'morai_ros2_msgs/srv/EventCmd' in types]
            if name not in names:
                if len(names)!=1:return None
                name=names[0]
            self.gear_client=self.create_client(EventCmd,name)
        if not self.gear_client.service_is_ready():return None
        request=EventCmd.Request();request.request.header.stamp=self.get_clock().now().to_msg()
        request.request.option=2;request.request.gear=gear
        return self.gear_client.call_async(request)

    def ensure_maneuver_gear(self,desired,speed):
        shift=self.gear_shift;old=shift.gear
        ready,reason=shift.update(time.monotonic(),desired,speed,self.ego.brake,
                                  lambda gear:GoalDrive.request_maneuver_gear(self,gear))
        if shift.gear!=old:
            guard=getattr(self,'rollback_guard',None)
            if guard is not None:
                # Preserve a latched fault; only clear motion samples spanning
                # a confirmed stationary gear change.
                guard.poses.clear();guard.forward_mps=None
        return ready,reason

    def uphill_ahead(self, x, y, yaw):
        ref = self.control.ref
        at = ref.project(x, y, yaw, self.control.progress)[0]
        end = min(ref.length, at + 5.)
        return end - at >= 2. and ref.at(end)[0][2] - ref.at(at)[0][2] > .01 * (end - at)

    def calculate_control(self,x,y,yaw,speed,dt):
        # 경로 식별자와 stop/speed/points를 한 메시지로 수신하여 이전 회피 결과 혼입을 차단한다.
        if getattr(self,'use_lattice',False):
            b=self.bundle
            if (b is None or time.monotonic()-self.bundle_time>.5 or self.digest is None or
                    b.get('digest')!=self.digest.hex() or
                    (getattr(self,'delivery_gate',None) is not None and self.delivery_gate.message is not None and
                     (b.get('session')!=self.delivery_gate.session or b.get('trip')!=self.delivery_gate.trip))):
                return self.control.halt('새 경로의 Lattice 결과 대기')
            # Both processes use the laptop's monotonic clock. A freshly delivered
            # bundle can already contain an old oncoming-vehicle observation.
            observed=b.get('prediction_time')
            if observed is not None and (not isinstance(observed,(float,int)) or
                                         not 0.<=time.monotonic()-observed<=.5):
                return self.control.halt('Waiting for fresh oncoming vehicle prediction')
            self.lattice_stop=b['stop'] or b.get('planner_state')=='YIELD'
            self.lattice_speed=b['speed']
            # 제어용 좌표를 ROS Path로 왕복 변환하지 않는다. 동일 bundle의 선택점을 직접 쓴다.
        guard=getattr(self,'rollback_guard',None)
        if guard is not None and guard.fault:
            return self.control.halt('ROLLBACK: backward map displacement confirmed; brake hold, operator restart required')
        gate=getattr(self,'delivery_gate',None);m=gate.message if gate is not None else None
        index=m.get('maneuver_index') if m is not None else None
        if index is not None:
            if not getattr(self,'use_lattice',False):return self.control.halt('Signed maneuver requires atomic collision planner')
            approval=gate.reason(self.digest.hex() if self.digest else None,time.monotonic())
            if approval:return self.control.halt(approval)
            if b.get('maneuver_index')!=index or b.get('direction')!=m.get('direction'):
                return self.control.halt('Waiting for matching signed maneuver bundle')
            key=(m['session'],m.get('trip',0),self.digest,index,m.get('maneuver_artifact_sha256'))
            if getattr(self,'maneuver_key',None)!=key:
                try:
                    if abs(self.args.wheelbase-2.7)>1e-6 or abs(getattr(self.args,'max_steer_deg',36.25)-36.25)>1e-6:
                        raise ValueError('Signed maneuver vehicle calibration differs from prepared geometry')
                    segment=resolve_leg(m,self.current_points,load_links(self.args.map_dir),
                                        FilePath(__file__).resolve().parents[1]/'routes/three_point_maneuver_prepared.json')
                    self.maneuver_controller=ManeuverControl(segment['points'],segment['direction'],center_points=segment['center_points'])
                    self.maneuver_key=key
                except (OSError,ValueError,KeyError,TypeError) as error:return self.control.halt('Maneuver approval failed: '+str(error))
            ctrl=self.maneuver_controller
            if self.lattice_stop:return ctrl.halt('Fixed maneuver obstacle/input STOP')
            proposal=ctrl.update(x,y,yaw,speed,dt)
            if proposal['state']=='STOP':return proposal
            ready,reason=GoalDrive.ensure_maneuver_gear(self,2 if m['direction']=='reverse' else 4,speed)
            if not ready:return ctrl.halt(reason,'GEAR_HOLD')
            return proposal
        # A cancelled/replaced reverse leg must acknowledge D before ordinary
        # forward control can resume, even when the new route has no maneuver.
        shift=getattr(self,'gear_shift',None)
        if shift is not None and (shift.gear==2 or shift.future is not None or shift.fault):
            if gate is None or gate.reason(self.digest.hex() if self.digest else None,time.monotonic()) is not None:
                return self.control.halt('Waiting for approved forward route before D')
            ready,reason=GoalDrive.ensure_maneuver_gear(self,4,speed)
            if not ready:return self.control.halt(reason)
        precise=(m is not None and m.get('leg_index',0)<m.get('leg_count',1)-1)
        self.control.cfg.end_stop_margin=.03 if precise else .45
        self.control.cfg.arrive_radius=.2 if precise else (1.2 if getattr(self,'use_lattice',False) else .9)
        profile=getattr(self,'route_speed_profile',None)
        zone_cap=profile.limit(x,y,yaw,speed,self.control.progress) if profile is not None else None
        if not getattr(self,'use_lattice',False):
            return self.control.update(x,y,yaw,speed,dt,speed_limit=zone_cap)
        # Arm only on an actual uphill yield in this trip. Keep feedback,
        # rollback and the delivery stop filter authoritative.
        key=(b.get('session'),b.get('trip'),b['digest'])
        clock=time.monotonic()
        approach=(b.get('planner_state')=='APPROACH' and b.get('encounter')=='yield approach')
        # Drive runs faster than the planner. Hold the last metres if speed
        # collapses between two plans, until a validated path replaces APPROACH.
        if not approach or getattr(self,'approach_hold',None)!=key:
            self.approach_hold=None
        if approach and speed<.45 and self.lattice_speed<=1.2:
            self.approach_hold=key
        held=self.approach_hold==key
        lidar_return=(b.get('encounter')=='lidar_yield_only' and
                      (m or {}).get('state')=='RETURNING_TO_START' and abs(b.get('offset',0.))<.01)
        lidar_brake = lidar_return and self.ego.brake >= .8 and self.ego.accel <= .05
        if self.lattice_stop or held:
            self.launch_until=0.
            self.yield_launch=None
            if ((b.get('planner_state')=='YIELD' or held or lidar_brake) and speed<.12
                    and GoalDrive.uphill_ahead(self, x, y, yaw)):
                self.yield_launch=(key,clock)
            # The planner also requests stop at its endpoint; still latch physical arrival.
            fresh=time.monotonic()-self.received.get('lattice_status',-math.inf)<.5
            detail=': '+getattr(self,'lattice_status','') if fresh else ''
            reason='Yield approach brake hold' if held else 'Lattice requests stop'+detail
            result = self.control.stop_for_planner(x,y,yaw,speed,reason)
            if lidar_brake and self.yield_launch is not None and result['state'] == 'STOP':
                result['uphill_restart_armed'] = True
            return result
        armed=getattr(self,'yield_launch',None)
        self.yield_launch=None
        can_launch = (speed < .12 and b.get('direction','forward') == 'forward'
                      and self.lattice_speed >= .8
                      and b.get('planner_state') in ('FOLLOW','AVOID_LEFT','RETURN'))
        if can_launch and (
                (armed and armed[0] == key and clock - armed[1] < .25)
                or (lidar_brake and b.get('planner_state') == 'FOLLOW'
                    and self.control.ramped_target == 0. and GoalDrive.uphill_ahead(self, x, y, yaw))):
            # Start the ramp above breakaway speed. GoalControl still applies
            # curve, approach, local speed and arrival limits before PID.
            self.control.ramped_target=.65
            self.launch_until=clock+1.
            self.launch_key=key
        points=b['points'];gate_info=None
        gates=getattr(self,'turn_gates',None)
        # 회피 경로를 직선으로 덮어쓰지 않는다. Lattice의 정지/회피 판단을 우선한다.
        if gates is not None and b.get('planner_state','FOLLOW')=='FOLLOW' and abs(b.get('offset',0.))<.01:
            points,gate_info=gates.apply(x,y,yaw,points,self.control.progress)
        speed_limit=min(self.lattice_speed,zone_cap) if zone_cap is not None else self.lattice_speed
        smooth_curve=lidar_return and b.get('planner_state')=='FOLLOW' and gate_info is None
        result=self.control.update(x,y,yaw,speed,dt,local_points=points,speed_limit=speed_limit,
                                   smooth_curve=smooth_curve)
        if clock<getattr(self,'launch_until',0.):
            forward=getattr(guard,'forward_mps',None)
            if (key!=self.launch_key or speed>=.45 or (forward is not None and forward>=.45)
                    or result['state']!='DRIVING' or result['brake']>0 or result['accel']<=0
                    or result['target_speed']<.6 or b.get('direction','forward')!='forward'):
                self.launch_until=0.
            else:
                result=dict(result,accel=.8,reason=result['reason']+'; uphill yield restart')
        if gate_info is not None:
            result['reason']+=f"; FRONT_AXLE_BEFORE_LINE {gate_info['node']} d={gate_info['front_wheel_distance_m']:.2f}m"
        return result

    def on_running_npc_objects(self, msg):
        if self.stopping or self.running_npc_feedback_at == math.inf:
            return
        now = time.monotonic()
        candidates = {obj.unique_id: obj for obj in msg.npc_list
                      if obj.type == 1 and obj.unique_id > 0
                      and (self.ego is None or obj.unique_id != self.ego.unique_id)}
        if self.running_npc_request is None:
            npc_id = self.args.npc_id
            if npc_id is None and len(candidates) == 1:
                npc_id = next(iter(candidates))
            if npc_id not in candidates:
                if now - self.running_npc_wait_log_at >= 3.:
                    self.running_npc_wait_log_at = now
                    self.get_logger().warning(
                        f'NPC speed change waiting for one NPC or a matching --npc-id; visible IDs: {sorted(candidates)}')
                return
            self.running_npc_id = npc_id
            self.running_npc_request = self.npc_pool.submit(raise_running_npc_speed, npc_id)
            return
        if not self.running_npc_request.done():
            return
        npc_id = self.running_npc_id
        if self.running_npc_feedback_at is None:
            error = self.running_npc_request.exception()
            if error is not None:
                self.running_npc_feedback_at = math.inf
                self.get_logger().error(f'NPC {npc_id}: 10 km/h request failed: {error}')
                return
            self.running_npc_feedback_at = now + 3.
            self.get_logger().info(f'NPC {npc_id}: MORAI acknowledged the 10 km/h speed and limit requests')
            return
        if now >= self.running_npc_feedback_at and npc_id in candidates:
            self.running_npc_feedback_at = math.inf
            velocity = candidates[npc_id].velocity
            self.get_logger().info(
                f'NPC {npc_id}: measured {math.hypot(velocity.x, velocity.y):.2f} km/h after the request')

    def on_npc_objects(self,msg):
        self.npc_objects=msg
        self.npc_objects_at=time.monotonic()

    def stop_scenario_npc(self,now):
        if not getattr(self.args,'start_npc',False) or self.stopping:
            return
        fresh=self.npc_objects is not None and now-self.npc_objects_at<=.5
        objects={obj.unique_id:obj for obj in self.npc_objects.npc_list} if fresh else {}
        for npc_id, start in self.npc_starts.items():
            if start.done() and start.exception() is None:
                self.update_npc_stop(npc_id,self.npc_stops[npc_id],objects.get(npc_id),now)

    def update_npc_stop(self,npc_id,state,npc,now):
        if state.pending is not None:
            if not state.pending.done():
                return
            try:
                state.pending.result()
            except Exception as error:
                self.get_logger().error(f'NPC scenario stop failed. {error}')
                state.retry_at=now+1.
            state.pending=None
            state.checked_after=now
            return
        if npc is None:
            state.stationary_since=None
            return
        # MORAI ObjectStatus reports NPC velocity in km/h.
        speed=math.hypot(npc.velocity.x,npc.velocity.y)/3.6
        if not state.requested:
            if not math.isfinite(speed):
                return
            if state.moving_since is None:
                if speed<1./3.6:
                    return
                state.moving_since=now
            if now-state.moving_since<40.:
                return
            state.requested=True
            self.npc_braking_pub.publish(String(data=str(npc_id)))
        elif not math.isfinite(speed) or self.npc_objects_at<=state.checked_after:
            state.stationary_since=None
            return
        elif speed<=NPC_STANDSTILL_MPS:
            if state.stationary_since is None:
                state.stationary_since=self.npc_objects_at
            if not state.confirmed and self.npc_objects_at-state.stationary_since>=1.:
                state.confirmed=True
                self.npc_stop_pub.publish(String(data=str(npc_id)))
                self.get_logger().info(f'NPC {npc_id} standstill confirmed by /object_status')
            return

        if state.confirmed:
            self.npc_braking_pub.publish(String(data=str(npc_id)))
        state.stationary_since=None
        state.confirmed=False
        if now>=state.retry_at:
            state.retry_at=now+.5
            state.pending=self.npc_pool.submit(brake_npc,npc_id)
            self.get_logger().info(f'NPC {npc_id} stop requested; measured speed {speed:.3f} m/s')

    def coordinate_npc_departure(self,result,now):
        if not getattr(self.args,'start_npc',False) or self.npc_started or self.npc_departure_skipped:
            return result
        driving=result.get('state')=='DRIVING' and result['accel']>0.
        queued_behind_npcs=result.get('reason','').startswith((
            'Lattice requests stop: STOP: Additional obstruction while following lead',
            'Lattice requests stop: STOP: Lead vehicle hold'))
        if not driving and not queued_behind_npcs:
            return result
        if not self.npc_starts:
            if self.npc_objects is None or now-self.npc_objects_at>.5:
                return self.control.halt('NPC start: waiting for fresh /object_status')
            if not any(obj.type==1 and obj.unique_id>0 and obj.unique_id!=self.ego.unique_id
                       for obj in self.npc_objects.npc_list):
                self.npc_departure_skipped=True
                self.get_logger().info('No test NPC present at departure; continuing normal drive')
                return result
            try:
                npc_ids=select_parked_npcs(self.npc_objects,self.ego,self.control.ref,
                    self.args.sim_offset_x,self.args.sim_offset_y,self.args.heading_offset_deg)
            except ValueError as error:
                return self.control.halt('NPC start: '+str(error))
            held_npc_ids=(self.bundle or {}).get('held_test_npc_ids',[])
            if not set(npc_ids).issubset(held_npc_ids):
                return self.control.halt('NPC start: waiting for lattice --hold-test-npc acknowledgement')
            self.npc_stops={npc_id:NpcStop() for npc_id in npc_ids}
            self.npc_starts={npc_id:self.npc_pool.submit(start_npc,npc_id) for npc_id in npc_ids}
        if any(not start.done() for start in self.npc_starts.values()):
            return self.control.halt('NPC start: waiting for MORAI acknowledgement')
        for npc_id,start in self.npc_starts.items():
            if start.exception() is not None:
                return self.control.halt(f'NPC {npc_id} start: {start.exception()}')
        self.npc_started=True
        self.get_logger().info(f'NPCs {list(self.npc_starts)} start and {TEST_NPC_SPEED_KMH:g} km/h limit acknowledged by MORAI')
        return result

    def allow_test_pass_restart(self,result,now):
        if not getattr(self.args,'start_npc',False) or not self.npc_started:
            return
        if result.get('state')!='DRIVING':
            self.npc_restart_grace_until=-math.inf
            return
        guard=self.rollback_guard
        passing_id=(self.bundle or {}).get('passing_test_npc_id')
        if (result['accel']<=0. or passing_id in self.npc_restart_gate_used or guard is None or guard.fault
                or passing_id not in self.npc_starts
                or math.hypot(self.ego.velocity.x,self.ego.velocity.y)>=.12):
            return
        self.npc_restart_gate_used.add(passing_id)
        self.npc_restart_grace_until=now+3.
        self.npc_restart_origin=(self.ego.position.x,self.ego.position.y,
                                 math.radians(self.ego.heading+self.args.heading_offset_deg))
        self.get_logger().info('Test NPC pass restart: brief rollback grace active')

    def test_pass_launch_throttle(self,result,now):
        if (now>=getattr(self,'npc_restart_grace_until',-math.inf)
                or result['state']!='DRIVING' or result['brake']>0.
                or result['target_speed']<=0.):
            return result
        # The normal target ramp initially requests little torque. Use a
        # bounded launch input until we have confirmed forward motion.
        forward=self.rollback_guard.forward_mps
        if forward is not None and forward>=min(.45,result['target_speed']):
            return result
        if forward is None and math.hypot(self.ego.velocity.x,self.ego.velocity.y)>=.45:
            return result
        return dict(result,accel=.8,
                    reason=result['reason']+'; test pass launch assist')

    def tick(self):
        now=time.monotonic();dt=max(.01,min(.15,now-self.last_tick));self.last_tick=now
        self.stop_scenario_npc(now)
        if self.control is not None:self.control.control_dt=dt
        publish_visual=now-getattr(self,'last_visual',-math.inf)>=.1
        reason=None;a=self.args
        if self.stopping:reason='Operator stop'
        elif getattr(self,'path_error',None):reason=self.path_error
        elif self.command_pub and self.count_publishers('/global_path')!=1:reason='Keep exactly one map window; close the old map before restarting control'
        elif self.command_pub and getattr(self,'use_lattice',False) and self.count_publishers('/local_path')!=1:reason='Keep exactly one lattice process; close old lattice/preview publishers'
        elif self.control is None or now-self.received.get('path',-math.inf)>2.:reason='Waiting for valid /global_path (publisher must stay running)'
        elif self.ego is None or now-self.received.get('ego',-math.inf)>.5:reason=f'Waiting for fresh {a.ego_topic}'
        elif a.position_source=='gps' and (self.gps is None or now-self.received.get('gps',-math.inf)>.7):reason='Waiting for fresh /gps/map_pose from map window'
        elif getattr(self,'use_lattice',False) and (self.bundle is None or now-self.bundle_time>.5):reason='Waiting for fresh atomic lattice result'
        elif getattr(self,'expected_planner_revision',None) is not None and (self.planner_revision!=self.expected_planner_revision or now-self.received.get('planner_revision',-math.inf)>.5):reason='STALE_LATTICE: restart lattice to load current code before driving'
        elif self.command_pub and self.count_publishers('/ctrl_cmd')!=1:reason='Another /ctrl_cmd publisher detected'
        elif self.command_pub and self.command_pub.get_subscription_count()==0:reason='No /ctrl_cmd subscriber connected; check MORAI ROS2 Cmd Control'
        elif getattr(self,'mode_setup_pending',False):reason='Configuring ExternalCtrl and D through EventCmd'
        elif getattr(self,'mode_setup_error',None):reason=self.mode_setup_error
        elif self.command_pub and getattr(self,'feedback',None) is not None:
            if self.feedback.fault:reason=self.feedback.fault
            elif not self.feedback.verified:reason='VERIFY_CONTROL: applying brake; waiting for actual brake >= 0.8, accel <= 0.05 and standstill'
        if reason:
            if self.control is not None and now-self.received.get('ego',-math.inf)>.5:
                self.control.measured_speed=None
            result=self.control.halt(reason) if self.control else dict(state='STOP',reason=reason,accel=0.,brake=1.,steer=0.,points=[],remaining=None,target_speed=0.)
        else:
            e=self.ego;x,y=e.position.x+a.sim_offset_x,e.position.y+a.sim_offset_y
            z=e.position.z
            if a.position_source=='gps':
                # Both coordinates are already metres in the same map frame; do not rescale.
                gx,gy=self.gps.pose.position.x,self.gps.pose.position.y
                mismatch=math.hypot(gx-x,gy-y)
                if not math.isfinite(mismatch) or mismatch>a.max_gps_ego_error:
                    result=self.control.halt(f'GPS/ego coordinate mismatch: {mismatch:.2f} m; check origin/sensor offset')
                else:
                    x,y=gx,gy
                    result=self.calculate_control(x,y,math.radians(e.heading+a.heading_offset_deg),math.hypot(e.velocity.x,e.velocity.y),dt)
            else:
                result=self.calculate_control(x,y,math.radians(e.heading+a.heading_offset_deg),math.hypot(e.velocity.x,e.velocity.y),dt)
            marker=Marker();marker.header.frame_id='map';marker.header.stamp=self.get_clock().now().to_msg()
            marker.ns='ego';marker.id=0;marker.type=Marker.CUBE
            marker.pose.position.x=x;marker.pose.position.y=y;marker.pose.position.z=z+.5
            yaw=math.radians(e.heading+a.heading_offset_deg)
            marker.pose.orientation.z=math.sin(yaw/2);marker.pose.orientation.w=math.cos(yaw/2)
            marker.scale.x=4.8;marker.scale.y=1.9;marker.scale.z=1.
            marker.color.g=1.;marker.color.a=.8;marker.lifetime.sec=1
            if publish_visual and all(math.isfinite(v) for v in (x,y,z,yaw)):self.vehicle_pub.publish(marker)
        result=self.delivery_filter(result,now)
        if result['state']!='DRIVING':
            self.launch_until=0.
            if not (result.get('uphill_restart_armed') or
                    (self.bundle and (self.bundle.get('planner_state')=='YIELD'
                    or getattr(self,'approach_hold',None) is not None))):
                self.yield_launch=None
        result=self.coordinate_npc_departure(result,now)
        self.allow_test_pass_restart(result,now)
        result=self.test_pass_launch_throttle(result,now)
        cmd=CtrlCmd();cmd.header.stamp=self.get_clock().now().to_msg();cmd.longl_cmd_type=1
        cmd.accel=result['accel'];cmd.brake=result['brake']
        cmd.front_steer=normalized_steering(result['steer'],a.steer_sign,getattr(a,'max_steer_deg',36.25))
        self.preview_pub.publish(cmd)
        if self.command_pub:
            self.command_pub.publish(cmd)
            feedback=getattr(self,'feedback',None)
            if feedback is not None:feedback.sent(now,cmd.accel,cmd.brake)
        if publish_visual:
            self.last_visual=now
            self.local_pub.publish(path_message(result['points'],cmd.header.stamp))
        self.arrival_pub.publish(Bool(data=result['state']=='ARRIVED'))
        remaining=result.get('remaining')
        remaining_text=f'{remaining:.1f}' if remaining is not None else '?'
        text=f"{result['state']}: {result['reason']} | remaining={remaining_text} m | target={result['target_speed']*3.6:.1f} km/h"
        if self.ego is not None:
            e=self.ego
            text+=f" | actual={math.hypot(e.velocity.x,e.velocity.y)*3.6:.2f} km/h accel_cmd={cmd.accel:.3f} brake_cmd={cmd.brake:.3f} accel_actual={e.accel:.3f} brake_actual={e.brake:.3f}"
        text+=f" | loop_dt={dt:.3f}s path_age={now-self.received.get('path',now):.3f}s bundle_age={now-getattr(self,'bundle_time',now):.3f}s mission_age={now-self.delivery_gate.received:.3f}s trip={self.delivery_gate.trip}"
        rollback=getattr(self,'rollback_guard',None)
        if rollback is not None and rollback.forward_mps is not None:
            text+=f" | pose_forward={rollback.forward_mps:+.3f} m/s"
        if self.use_lattice and self.bundle and self.bundle.get('encounter','base')!='base':
            text+=f" | encounter={self.bundle['encounter']}"
        if result.get('lookahead_m') is not None:
            text+=f" | lookahead={result['lookahead_m']:.2f} m"
        if 'global_cross_track' in result:
            text+=f" | mgeo_cte={result['global_cross_track']:+.3f} m mgeo_yaw_err={result['global_heading_error_deg']:+.2f} deg"
        if 'cross_track' in result:
            text+=f" | cte={result['cross_track']:+.2f} m yaw_err={result['heading_error_deg']:+.1f} deg steer_cmd={cmd.front_steer:+.3f}"
            text+=f" desired_angle={math.degrees(a.steer_sign*result['steer']):+.1f} deg"
            text+=f" yaw={result['yaw_deg']:.1f} path_yaw={result['tracking_heading_deg']:.1f} deg"
        self.state_pub.publish(String(data=text))
        if now-self.last_log>1.:
            self.get_logger().info(text);self.last_log=now


def configure_external_mode(node,service_name):
    """Use the documented EventCmd API; leave pause, lamps and other actors alone."""
    deadline=time.monotonic()+4.
    automatic=getattr(node.args,'auto_external_control',False) and not node.args.set_external_control
    actual=service_name
    while rclpy.ok() and time.monotonic()<deadline:
        available=[name for name,types in node.get_service_names_and_types() if 'morai_ros2_msgs/srv/EventCmd' in types]
        if node.stopping:return
        if automatic:
            ego=node.ego
            if (service_name in available and ego is not None and
                    time.monotonic()-node.received.get('ego',-math.inf)<.5 and
                    math.hypot(ego.velocity.x,ego.velocity.y)<.1 and
                    node.count_publishers('/ctrl_cmd')==1 and node.command_pub.get_subscription_count()>0):
                break
        elif service_name in available or len(available)==1:
            actual=service_name if service_name in available else available[0]
            break
        rclpy.spin_once(node,timeout_sec=.05)
    else:
        if automatic:
            node.mode_setup_pending=False
            node.get_logger().warning('EventCmd 자동 설정 조건 미충족. MORAI ExternalCtrl 및 D 확인 필요')
            return
    client=node.create_client(EventCmd,actual)
    try:
        if not client.service_is_ready():
            raise RuntimeError('EventCmd service unavailable; enable MORAI Event Cmd ROS2 service or set ExternalCtrl/D manually without --set-external-control')
        request=EventCmd.Request()
        request.request.header.stamp=node.get_clock().now().to_msg()
        request.request.option=3  # control mode + gear only
        request.request.ctrl_mode=3
        request.request.gear=4
        future=client.call_async(request)
        deadline=time.monotonic()+3.
        while rclpy.ok() and not future.done() and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
        if not future.done():raise RuntimeError('EventCmd response timeout')
        response=future.result().response
        if response.ctrl_mode!=3 or response.gear!=4:
            raise RuntimeError(f'External control not acknowledged: mode={response.ctrl_mode}, gear={response.gear}')
        node.feedback.reset()
        node.get_logger().info('EventCmd acknowledged AutoMode and D; checking actual brake feedback before departure')
    except Exception as error:
        node.mode_setup_error=str(error)
    finally:
        node.mode_setup_pending=False
        node.destroy_client(client)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ui', action='store_true',
                        help='Open the local read-only CBNU Porter2 dashboard')
    parser.add_argument('--drive',action='store_true')
    npc_options = parser.add_mutually_exclusive_group()
    npc_options.add_argument('--start-npc', dest='raise_npc_speed', action='store_true',
                             help='Request 10 km/h for an already-running NPC when drive starts')
    npc_options.add_argument('--start-parked-npc', dest='start_npc', action='store_true',
                             help='Launch parked test NPCs after lattice hold acknowledgement')
    parser.add_argument('--npc-id', type=int, help='Target NPC ID for --start-npc when multiple NPCs are visible')
    parser.add_argument('--use-lattice',action='store_true',help='Follow /local_path and obey lattice stop/speed (required for obstacle demo)')
    parser.add_argument('--map-dir',type=FilePath,default=FilePath(__file__).resolve().parents[1]/'maps/chungbuk_uni')
    parser.add_argument('--entry-file',type=FilePath,default=FilePath('/home/a/MORAI_Map_15_Points/routes/common_entry_prepared.json'))
    parser.add_argument('--return-file',type=FilePath)
    parser.add_argument('--ego-topic',default='/ego_vehicle_status')
    parser.add_argument('--position-source',choices=['gps','ego'],default='gps')
    parser.add_argument('--max-kmh',type=float,default=5.)
    overspeed=parser.add_mutually_exclusive_group()
    overspeed.add_argument('--overspeed-stop-kmh',type=float,help='Latch full braking when actual speed reaches this threshold')
    overspeed.add_argument('--overspeed-stop-above-kmh',type=float,help='Latch full braking when actual speed exceeds this threshold')
    parser.add_argument('--entry-limit-kmh',type=float,help='Speed cap on the installed common entry')
    parser.add_argument('--curve-lateral-accel',type=float,default=.65,help='Curve speed calculation limit in m/s²')
    parser.add_argument('--curve-preview-deceleration',type=float,default=.6,
                        help='Deceleration used to schedule normal reference curve speed ahead (m/s²)')
    parser.add_argument('--curve-min-kmh',type=float,help='Minimum speed allowed by the curve cap alone')
    steering=parser.add_mutually_exclusive_group()
    steering.add_argument('--fixed-lookahead-m',type=float,help='Use a fixed Pure Pursuit steering lookahead in metres')
    steering.add_argument('--stanley',action='store_true',help='Compare Stanley steering with the existing speed PID')
    parser.add_argument('--target-acceleration',type=float,default=.35,
                        help='Maximum increase of the target speed in m/s²')
    parser.add_argument('--throttle-limit',type=float,default=.25,help='Maximum normalized throttle for ordinary path tracking')
    parser.add_argument('--control-hz',type=float,default=60.,help='Control computation and /ctrl_cmd publication rate')
    parser.add_argument('--auto-external-control',action='store_true',help='Use EventCmd when available at standstill')
    parser.add_argument('--manual-external-control',dest='auto_external_control',action='store_false')
    parser.add_argument('--set-external-control',action='store_true',help='Request AutoMode and D through MORAI EventCmd before departure')
    parser.add_argument('--event-service',default='/Service_MoraiEventCmd')
    parser.add_argument('--wheelbase',type=float,default=2.7)
    parser.add_argument('--kp',type=float,default=.32)
    parser.add_argument('--ki',type=float,default=.10)
    parser.add_argument('--kd',type=float,default=.015)
    parser.add_argument('--steer-sign',type=float,choices=[-1.,1.],default=-1.,help='Current MORAI: positive command turns clockwise; -1 converts PP-positive-left (verified driving log 2026-11-07)')
    parser.add_argument('--max-steer-deg',type=float,default=36.25,help='Vehicle maximum wheel angle for normalized front_steer; set for your vehicle')
    parser.add_argument('--heading-offset-deg',type=float,default=0.)
    parser.add_argument('--sim-offset-x',type=float,default=0.)
    parser.add_argument('--sim-offset-y',type=float,default=0.)
    parser.add_argument('--max-gps-ego-error',type=float,default=3.)
    args,ros_args=parser.parse_known_args()
    if (args.start_npc or args.raise_npc_speed) and not args.drive:
        parser.error('NPC options require --drive')
    if args.npc_id is not None and (args.npc_id <= 0 or not args.raise_npc_speed):
        parser.error('--npc-id requires --start-npc and a positive ID')
    if not 0.<args.throttle_limit<=1.:
        parser.error('--throttle-limit must be greater than 0 and at most 1')
    if args.entry_limit_kmh is not None and not 0.<args.entry_limit_kmh<=args.max_kmh:
        parser.error('--entry-limit-kmh must be positive and at most --max-kmh')
    for option, threshold in (('--overspeed-stop-kmh',args.overspeed_stop_kmh),
                              ('--overspeed-stop-above-kmh',args.overspeed_stop_above_kmh)):
        if threshold is not None and not args.max_kmh <= threshold:
            parser.error(f'{option} must be at least --max-kmh')
    if not 0.<args.curve_lateral_accel<=.8:
        parser.error('--curve-lateral-accel must be greater than 0 and at most 0.8')
    if not args.curve_preview_deceleration>0.:
        parser.error('--curve-preview-deceleration must be positive')
    if args.curve_min_kmh is not None and not 0.<args.curve_min_kmh<=args.max_kmh:
        parser.error('--curve-min-kmh must be positive and at most --max-kmh')
    if args.fixed_lookahead_m is not None and args.fixed_lookahead_m <= 0.:
        parser.error('--fixed-lookahead-m must be positive')
    if not math.isfinite(args.target_acceleration) or args.target_acceleration<=0.:
        parser.error('--target-acceleration must be finite and positive')
    if not all(math.isfinite(v) for v in vars(args).values() if isinstance(v,float)) or min(args.max_kmh,args.wheelbase,args.max_gps_ego_error,args.control_hz,args.max_steer_deg)<=0 or args.max_steer_deg>=90 or min(args.kp,args.ki,args.kd)<0:
        parser.error('Numeric options must be finite and valid positive dimensions/speed/nonnegative gains')
    rclpy.init(args=ros_args,signal_handler_options=SignalHandlerOptions.NO);node=GoalDrive(args)
    stop_requested=[False]
    def request_stop(signum,frame):
        # C확장take_message 중간에 KeyboardInterrupt를 넣지 않고 현재 콜백 완료 후 종료한다.
        stop_requested[0]=True;node.stopping=True
    for signum in (signal.SIGINT,signal.SIGTERM):signal.signal(signum,request_stop)
    try:
        if args.ui:
            import os
            import subprocess
            viewer = FilePath(__file__).resolve().parents[1] / 'porter_ui' / 'server.py'
            try:
                subprocess.Popen(['/usr/bin/python3', str(viewer), '--parent', str(os.getpid()),
                                  '--map-dir', str(args.map_dir)], start_new_session=True)
            except OSError as error:
                node.get_logger().warning(f'UI launch failed: {error}')
        if args.drive and (args.set_external_control or getattr(args,"auto_external_control",False)):configure_external_mode(node,args.event_service)
        while rclpy.ok() and not stop_requested[0]:
            rclpy.spin_once(node,timeout_sec=.02)
    except KeyboardInterrupt:
        node.stopping=True;until=time.monotonic()+1.
        while rclpy.ok() and time.monotonic()<until:
            rclpy.spin_once(node,timeout_sec=node.control_period)
    finally:
        if args.start_npc or args.raise_npc_speed:
            node.npc_pool.shutdown(wait=False,cancel_futures=True)
        # Send brake even if taking a ROS subscription raises. Do not spin the
        # failed executor again, and preserve steering until standstill is known.
        if node.command_pub is not None and rclpy.ok():
            cmd=CtrlCmd();cmd.longl_cmd_type=1;cmd.accel=0.;cmd.brake=1.
            if node.control is not None:
                cmd.front_steer=normalized_steering(node.control.steer,args.steer_sign,args.max_steer_deg)
            until=time.monotonic()+1.
            while rclpy.ok() and time.monotonic()<until:
                cmd.header.stamp=node.get_clock().now().to_msg()
                node.command_pub.publish(cmd)
                time.sleep(node.control_period)
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
