#!/usr/bin/env python3
"""ROS 2 left-only lattice planner. Publishes paths/stop requests, no controls."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import hashlib
import math
import struct
import time
from pathlib import Path as FilePath

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Point,PoseStamped,TransformStamped
from tf2_ros import TransformBroadcaster
from lattice_debug_view import debug_markers
from nav_msgs.msg import Path
from std_msgs.msg import Bool, Float32, String
from visualization_msgs.msg import Marker, MarkerArray
from morai_ros2_msgs.msg import EgoVehicleStatus, ObjectStatusList
from encounter import VelocityCheck
from left_lattice import Config, LeftLattice, Obstacle, Result
from morai_path_message import path_message
from road_corridor import RoadMap
from drive_safety import planner_fingerprint
from sensor_entry_gate import SensorEntryGate
from map_speed_zones import MapSpeedZones
from maneuver_control import fixed_maneuver_result,FixedManeuverPlanner,precise_approach_result
from maneuver_request import resolve_leg
from mgeo_routing import load_links
from npc_departure import brake_npc


class LatticeNode(Node):
    def __init__(self,args):
        super().__init__('morai_left_lattice')
        self.args=args
        self.sensor_mode=getattr(args,'planning_mode','')=='sensor-fused'
        self.sensor_bridge=None
        if self.sensor_mode:
            from sensor_road_ros import SensorRoadBridge
            self.sensor_bridge=SensorRoadBridge(self,args.sensor_config)
        self.road_map=RoadMap(args.map_dir) if getattr(args,'adaptive_road',False) and not self.sensor_mode else None
        self.planner=None
        self.return_file = getattr(args, 'return_file', None) or FilePath(__file__).resolve().parents[1]/'routes/common_return_prepared.json'
        self.map_speed_zones=MapSpeedZones(args.map_dir,return_file=self.return_file)
        self.route_speed_profile=None
        self.digest=None;self.mission_epoch=None
        self.mission_message=None;self.mission_time=-math.inf;self.current_points=None;self.fixed_progress=None
        self.fixed_segment=None;self.fixed_key=None
        self.mission_sub=self.create_subscription(String,'/delivery/mission',self.on_mission,1)
        self.ego=self.objects=None
        self.velocity_check=VelocityCheck()
        self.gps=None;self.gps_time=None
        self.ego_time=self.object_time=None
        self.path_valid=False
        self.path_time=None
        self.last_state=None
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.VOLATILE)
        # Volatile accepts both volatile and transient-local upstream publishers.
        self.path_sub=self.create_subscription(Path,'/global_path',self.on_path,qos)
        self.path_heartbeat_sub=self.create_subscription(String,'/delivery/path_heartbeat',self.on_path_heartbeat,1)
        self.ego_sub=self.create_subscription(EgoVehicleStatus,args.ego_topic,self.on_ego,qos_profile_sensor_data)
        self.gps_sub=self.create_subscription(PoseStamped,'/gps/map_pose',self.on_gps,1)
        self.object_sub=self.create_subscription(ObjectStatusList,args.object_topic,self.on_objects,qos_profile_sensor_data)
        self.test_npc_pool=None
        self.held_test_npc_ids=set()
        self.test_npc_stopped=set()
        self.test_npc_braking=set()
        if getattr(args,'hold_test_npc',False):
            self.test_npc_pool=ThreadPoolExecutor(max_workers=16,thread_name_prefix='morai-npc-hold')
            self.test_npc_holds={}
            self.test_npc_ack_at={}
            self.test_npc_hold_failed=set()
            self.test_npc_stop_sub=self.create_subscription(String,'/goal_drive/test_npc_stopped',
                                                             self.on_test_npc_stop,32)
            self.test_npc_braking_sub=self.create_subscription(String,'/goal_drive/test_npc_braking',
                                                                self.on_test_npc_braking,32)
            self.get_logger().info('Waiting for placed F2 NPCs to hold before drive')
        self.local_pub=self.create_publisher(Path,'/local_path',1)
        self.selected_pub=self.create_publisher(Path,'/lattice/selected_path',1)
        self.candidate_pub=self.create_publisher(MarkerArray,'/lattice/candidates',1)
        self.object_pub=self.create_publisher(MarkerArray,'/lattice/objects',1)
        self.debug_pub=self.create_publisher(MarkerArray,'/lattice/debug',1)
        self.view_tf=TransformBroadcaster(self)
        self.road_pub=self.create_publisher(MarkerArray,'/lattice/drivable_area',1)
        self.stop_pub=self.create_publisher(Bool,'/lattice/stop',1)
        self.speed_pub=self.create_publisher(Float32,'/lattice/target_speed_mps',1)
        # 기존 출력과 별도로 새 경로와 일치하는 원자적 제어 입력을 발행한다.
        self.delivery_bundle_pub=self.create_publisher(String,'/delivery/lattice_bundle',1)
        self.metrics_pub=self.create_publisher(String,'/lattice/trial_metrics',1)
        self.state_pub=self.create_publisher(String,'/lattice/status',1)
        self.version=planner_fingerprint()
        self.version_pub=self.create_publisher(String,'/lattice/code_revision',1)
        self.timer=self.create_timer(.1,self.tick)

    def on_mission(self,msg):
        try:
            m=json.loads(msg.data);epoch=(m['session'],m.get('trip',0))
            previous=getattr(self,'mission_epoch',None)
            if previous is not None and epoch[0]==previous[0] and epoch[1]<previous[1]:return
            self.mission_message=m;self.mission_time=time.monotonic()
            if epoch!=previous:
                self.fixed_progress=None;self.fixed_key=None;self.fixed_segment=None
                self.mission_epoch=epoch
                self.digest=None;self.planner=None;self.path_valid=False;self.path_time=None
                self.route_speed_profile=None
        except (ValueError,KeyError,TypeError):pass

    def on_path_heartbeat(self,msg):
        try:
            digest=json.loads(msg.data).get('digest')
            packet=json.loads(msg.data);epoch=getattr(self,'mission_epoch',None)
            if epoch is not None and (packet.get('session'),packet.get('trip'))!=epoch:return
            if self.path_valid and self.digest is not None and digest==self.digest.hex():
                self.path_time=time.monotonic()
        except (ValueError,TypeError,AttributeError):pass

    def on_path(self,msg):
        self.path_time=time.monotonic()
        if msg.header.frame_id!='map' or len(msg.poses)<2:
            self.path_valid=False
            self.digest=None
            self.planner=None
            return
        points=[(p.pose.position.x,p.pose.position.y,p.pose.position.z) for p in msg.poses]
        self.current_points=points
        digest=hashlib.sha256(b''.join(struct.pack('ddd',*p) for p in points)).digest()
        try:
            m=getattr(self,'mission_message',None)
            if m is not None and m.get('maneuver_index') is not None and m.get('digest')==digest.hex():
                segment=resolve_leg(m,points,load_links(self.args.map_dir),
                    FilePath(__file__).resolve().parents[1]/'routes/three_point_maneuver_prepared.json')
                if digest!=self.digest:
                    self.planner=FixedManeuverPlanner(segment,Config())
                    self.fixed_progress=None;self.fixed_key=None;self.route_speed_profile=None
                self.digest=digest;self.path_valid=True
                return
            if digest!=self.digest:
                config=Config(speed_adaptive_candidates=getattr(self.args,'speed_adaptive_candidates',False),planning_distance_limit_m=getattr(self.args,'planning_distance_limit_m',None),speed_trial=getattr(self.args,'speed_trial',False),stop_for_moving_objects=getattr(self.args,'stop_for_moving_objects',False),adaptive_road=getattr(self.args,'adaptive_road',False),max_left=self.args.max_left,cruise_mps=self.args.cruise_kmh/3.6,
                              avoid_mps=self.args.avoid_kmh/3.6,ego_length=self.args.ego_length,
                              follow_lead_vehicle=getattr(self.args,'follow_lead_vehicle',False),
                              ego_width=self.args.ego_width,margin=self.args.margin,
                              reference_lateral_acceleration=getattr(self.args,'curve_lateral_accel',.65),
                              reference_preview_uses_ego_speed=getattr(self.args,'reference_preview_uses_ego_speed',False),
                              max_curvature=math.tan(math.radians(getattr(self.args,'max_steer_deg',36.25)))/getattr(self.args,'wheelbase',2.7),
                              transition=getattr(self.args,'transition_m',5.),
                              min_transition=getattr(self.args,'transition_m',5.),
                              max_transition=getattr(self.args,'max_transition_m',12.))
                if getattr(self,'sensor_mode',False):
                    config.require_road_for_avoidance=True
                    config.group_known_static_obstacles=bool(self.sensor_bridge.config.get('lane_road_mode'))
                    self.entry_gate=(None if self.sensor_bridge.config.get('background_perception') else
                                     SensorEntryGate(points,self.sensor_bridge.config.get('common_entry_file')))
                    config.step=float(self.sensor_bridge.config.get('collision_step_m',.5))
                    if not .1<=config.step<=.5:raise ValueError('Sensor collision step must be in [0.1, 0.5] m')
                    if getattr(self.args,'position_source','gps')=='gps':
                        config.tracking_forward_m=self.sensor_bridge.config['gps_forward_m']
                        config.tracking_left_m=self.sensor_bridge.config['gps_left_m']
                if getattr(self.args,'lidar_input',False):
                    config.tracking_forward_m=2.178
                    config.tracking_left_m=-.125
                road_map=getattr(self,'road_map',None)
                area=road_map.for_route(points) if road_map is not None else None
                self.planner=LeftLattice(points,config,drivable_area=area)
                if config.adaptive_road:
                    self.get_logger().info('Road-aware planning: '+(area.source if area is not None else
                                           'boundaries unavailable; driving will remain stopped'))
                if self.planner.reference_smoothing_applied>0:
                    self.get_logger().info(f'Reference polyline smoothed within '
                                           f'{self.planner.reference_smoothing_applied:.3f} m; '
                                           f'steering and collision limits unchanged')
                zones=getattr(self,'map_speed_zones',None)
                if zones is not None:
                    zones=MapSpeedZones(self.args.map_dir,return_file=self.return_file)
                self.route_speed_profile=zones.bind(self.planner.ref.points) if zones is not None else None
                self.digest=digest
            self.path_valid=True
        except ValueError:
            self.path_valid=False

    def on_ego(self,msg):
        self.ego=msg
        self.ego_time=time.monotonic()

    def on_objects(self,msg):
        if getattr(self.args,'lidar_input',False):
            stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            age=(self.get_clock().now().nanoseconds-stamp)*1e-9
            if (msg.header.frame_id!='map' or not 0<=age<=.25 or
                    stamp<=getattr(self,'last_lidar_stamp',0)):
                self.object_time=None
                return
            self.last_lidar_stamp=stamp
            self.objects=msg
            self.object_time=time.monotonic()-age
            return
        self.velocity_check.observe(msg)
        self.objects=msg
        self.object_time=time.monotonic()

    def on_test_npc_stop(self,msg):
        if msg.data.isdecimal() and int(msg.data) in self.held_test_npc_ids:
            self.test_npc_stopped.add(int(msg.data))

    def on_test_npc_braking(self,msg):
        if msg.data.isdecimal() and int(msg.data) in self.held_test_npc_ids:
            npc_id=int(msg.data)
            self.test_npc_braking.add(npc_id)
            self.test_npc_stopped.discard(npc_id)

    def hold_placed_test_npc(self,now):
        pool=getattr(self,'test_npc_pool',None)
        if (pool is None or self.ego is None or self.objects is None
                or now-self.object_time>self.args.timeout):
            return
        candidates={obj.unique_id:obj for obj in self.objects.npc_list
                    if obj.type==1 and obj.unique_id>0 and obj.unique_id!=self.ego.unique_id}
        for npc_id in self.test_npc_holds.keys()-candidates.keys():
            if self.test_npc_holds[npc_id].done():
                del self.test_npc_holds[npc_id]
                self.test_npc_ack_at.pop(npc_id,None)
                self.test_npc_hold_failed.discard(npc_id)
                self.held_test_npc_ids.discard(npc_id)
                self.test_npc_stopped.discard(npc_id)
                self.test_npc_braking.discard(npc_id)
        for npc_id,npc in candidates.items():
            if npc_id not in self.test_npc_holds:
                self.test_npc_holds[npc_id]=pool.submit(brake_npc,npc_id)
            if npc_id in self.held_test_npc_ids or npc_id in self.test_npc_hold_failed:
                continue
            hold=self.test_npc_holds[npc_id]
            if not hold.done():
                continue
            if hold.exception() is not None:
                self.test_npc_hold_failed.add(npc_id)
                self.get_logger().error(f'NPC {npc_id} hold failed. {hold.exception()}')
                continue
            acknowledged_at=self.test_npc_ack_at.setdefault(npc_id,now)
            if self.object_time>acknowledged_at and math.hypot(npc.velocity.x,npc.velocity.y)<=.5:
                self.held_test_npc_ids.add(npc_id)
                self.get_logger().info(f'NPC {npc_id} hold confirmed by /object_status')

    def on_gps(self,msg):
        if msg.header.frame_id=='map':
            self.gps=msg
            self.gps_time=time.monotonic()

    def convert_objects(self):
        result=[]
        a=self.args
        for obj in self.objects.npc_list+self.objects.pedestrian_list+self.objects.obstacle_list:
            if (obj.type==1 and obj.unique_id==self.ego.unique_id) or obj.type==-1:
                continue
            values=(obj.position.x,obj.position.y,obj.position.z,obj.heading,obj.velocity.x,obj.velocity.y,
                    obj.size.x,obj.size.y,obj.size.z)
            if not all(math.isfinite(v) for v in values) or min(obj.size.x,obj.size.y)<0:
                raise ValueError('Invalid object coordinates/dimensions')
            if math.hypot(obj.position.x-self.ego.position.x,obj.position.y-self.ego.position.y)>100:
                continue
            # Compare height at the object's road station. Comparing against
            # the CURRENT ego altitude hides uphill cones until the car climbs,
            # invalidating an already committed path when they suddenly appear.
            road_z=self.ego.position.z
            planner=getattr(self,'planner',None)
            if planner is not None:
                station=planner.ref.project(obj.position.x+a.sim_offset_x,
                                            obj.position.y+a.sim_offset_y,None)[0]
                road_z=planner.ref.at(station)[0][2]
            if abs(obj.position.z-road_z)>max(3.,obj.size.z/2+1.5):
                continue
            # MORAI manual: size = (width, length, height). Explicit override for other publishers.
            length,width=(obj.size.y,obj.size.x) if a.object_size_order=='width-length' else (obj.size.x,obj.size.y)
            exact_size=bool(getattr(getattr(self,'sensor_bridge',None),'config',{}).get('lane_road_mode'))
            if exact_size and min(length,width)<=0:raise ValueError('Measured obstacle dimensions required for camera lane mode')
            vx,vy=(0.,0.) if obj.type==2 else (obj.velocity.x,obj.velocity.y)
            heading=math.radians(obj.heading+a.heading_offset_deg)
            # NPC default for this profile: body km/h. Check against ENU motion.
            if obj.type==1:
                mode=self.velocity_check.modes.get(obj.unique_id,(1/3.6,True))
                vx,vy=VelocityCheck.convert(vx,vy,heading,mode)
                length,width=max(length,width),min(length,width)
            elif getattr(a,'follow_lead_vehicle',False):
                vx,vy=vx/3.6,vy/3.6
            result.append(Obstacle(obj.position.x+a.sim_offset_x,obj.position.y+a.sim_offset_y,
                                   length if exact_size else max(length,1.),width if exact_size else max(width,.8),heading,
                                   vx,vy,obj.unique_id,is_vehicle=obj.type==1))
        return result

    def tick(self):
        now=time.monotonic()
        self.hold_placed_test_npc(now)
        if getattr(self,'version_pub',None) is not None:
            self.version_pub.publish(String(data=self.version))
        objects=[]
        sensor_snapshot=None;sensor_error=None;entry_result=None
        gate=getattr(self,'entry_gate',None)
        if gate is not None and self.planner is not None and self.ego is not None and self.gps is not None and math.hypot(self.gps.pose.position.x-self.ego.position.x-self.args.sim_offset_x,self.gps.pose.position.y-self.ego.position.y-self.args.sim_offset_y)<=3.:
            entry_result=gate.result(self.planner,self.gps.pose.position.x,self.gps.pose.position.y,
                                    math.radians(self.ego.heading+self.args.heading_offset_deg),
                                    math.hypot(self.ego.velocity.x,self.ego.velocity.y))
        if getattr(self,'sensor_mode',False):
            optional=self.sensor_bridge.config.get('background_perception',False)
            active=bool(self.planner is not None and self.planner.active)
            hazard=active
            try:
                self.sensor_bridge.reference_planner=self.planner
                self.sensor_bridge.extra_objects=(self.convert_objects() if self.ego is not None and self.object_time is not None
                                                   and now-self.object_time<=self.args.timeout else [])
                if optional:
                    # GPS is the default. Fresh simulator obstacle events can
                    # request avoidance without waiting for image/TF processing.
                    if self.planner is not None and self.sensor_bridge.extra_objects and self.ego is not None:
                        e=self.ego
                        px,py=e.position.x+self.args.sim_offset_x,e.position.y+self.args.sim_offset_y
                        if self.gps is not None:px,py=self.gps.pose.position.x,self.gps.pose.position.y
                        station=self.planner.ref.project(px,py,math.radians(e.heading+self.args.heading_offset_deg),self.planner.progress)[0]
                        samples=self.planner.samples(station,min(self.planner.ref.length,station+self.planner.cfg.horizon),lambda s:0.)
                        hazard=hazard or bool(self.planner.collisions(samples,self.sensor_bridge.extra_objects,
                            max(math.hypot(e.velocity.x,e.velocity.y),self.planner.cfg.cruise_mps)))
                    if callable(getattr(self.sensor_bridge,'poll',None)):
                        sensor_snapshot,detail,detected=self.sensor_bridge.poll(now)
                        hazard=hazard or detected
                        if sensor_snapshot is not None and self.planner is not None and getattr(sensor_snapshot,'reference_id',id(self.planner.ref))!=id(self.planner.ref):
                            sensor_snapshot=None;detail='Lane observation belongs to previous Global Path; waiting for current route geometry'
                    else:
                        sensor_snapshot=self.sensor_bridge.snapshot(now);detail=None
                        hazard=hazard or getattr(sensor_snapshot,'road_required',False)
                    if not hazard:
                        # Optional perception cannot stop normal GPS following.
                        sensor_snapshot=None
                    elif sensor_snapshot is None or not getattr(sensor_snapshot,'road_required',False) or sensor_snapshot.area is None:
                        sensor_snapshot=None
                        sensor_error='Obstacle/avoidance active; '+(detail or 'waiting for measured road')
                    elif self.sensor_bridge.config.get('lane_road_mode') and self.ego is not None and self.planner is not None:
                        # A camera may measure a valid strip entirely ahead of
                        # the body. Keep the established, obstacle-limited GPS
                        # APPROACH until history covers the body; do not freeze
                        # early just because that strip is not yet executable.
                        e=self.ego;heading=math.radians(e.heading+self.args.heading_offset_deg)
                        px,py=e.position.x+self.args.sim_offset_x,e.position.y+self.args.sim_offset_y
                        if self.gps is not None:px,py=self.gps.pose.position.x,self.gps.pose.position.y
                        bx,by=self.planner.body_center(px,py,heading)
                        cfg=self.planner.cfg
                        if not sensor_snapshot.area.footprint_observed(bx,by,heading,cfg.ego_length,cfg.ego_width,cfg.margin):
                            sensor_snapshot=None
                            sensor_error='Camera lane envelope ahead only; current body footprint / lane history unobserved'
                else:
                    sensor_snapshot=self.sensor_bridge.snapshot(now)
            except Exception as error:
                if not optional or hazard:sensor_error=str(error)
                self.sensor_bridge.invalidate(str(error))
                sensor_snapshot=None
            if self.planner is not None:
                road_required=sensor_snapshot is not None and getattr(sensor_snapshot,'road_required',True)
                self.planner.cfg.adaptive_road=road_required
                if not road_required:self.planner.cfg.observed_end_s=None
                area=sensor_snapshot.area if road_required else None
                if self.planner.drivable_area is not area:
                    self.planner.drivable_area=area;self.planner.road_limits_cache.clear()
        if not self.path_valid or self.planner is None or self.path_time is None or now-self.path_time>2.:
            result=Result('STOP','Waiting for valid /global_path in map frame',stop=True)
        elif self.ego_time is None or now-self.ego_time>self.args.timeout:
            result=Result('STOP','Ego status missing/stale',stop=True)
        elif getattr(self.args,'position_source','ego')=='gps' and (self.gps_time is None or now-self.gps_time>.7):
            result=Result('STOP','GPS map pose missing/stale; keep map window running',stop=True)
        elif entry_result is not None:
            result=entry_result
        elif sensor_error is not None:
            result=Result('STOP','Sensor road unavailable: '+sensor_error,stop=True)
            if self.sensor_bridge.config.get('background_perception') and not self.planner.active:
                known=list(getattr(self.sensor_bridge,'extra_objects',[]))+list(getattr(self.sensor_bridge,'pending_obstacles',[]))
                if known:
                    try:
                        e=self.ego;x=e.position.x+self.args.sim_offset_x;y=e.position.y+self.args.sim_offset_y
                        if getattr(self.args,'position_source','ego')=='gps':
                            gx,gy=self.gps.pose.position.x,self.gps.pose.position.y
                            if not math.isfinite(gx) or not math.isfinite(gy) or math.hypot(gx-x,gy-y)>3.:
                                raise ValueError('GPS/ego position mismatch exceeds 3 m')
                            x,y=gx,gy
                        approach=self.planner.plan(x,y,math.radians(e.heading+self.args.heading_offset_deg),
                            math.hypot(e.velocity.x,e.velocity.y),known)
                        if approach.state=='APPROACH':result=approach;objects=known
                        elif approach.stop:
                            nearest=min(math.hypot(o.x-x,o.y-y) for o in known)
                            result.reason+=f'; nearest known obstacle {nearest:.2f} m; GPS approach: {approach.reason}'
                    except (ValueError,ArithmeticError):pass
        elif not getattr(self,'sensor_mode',False) and (self.object_time is None or now-self.object_time>self.args.timeout):
            result=Result('STOP','Object stream missing/stale; empty fresh lists are required when clear',stop=True)
        elif (getattr(self,'mission_message',None) or {}).get('maneuver_index') is not None:
            try:
                m=self.mission_message
                if now-self.mission_time>.5 or m.get('digest')!=(self.digest.hex() if self.digest else None):
                    raise ValueError('Waiting for approved signed maneuver')
                key=(m['session'],m.get('trip',0),self.digest,m['maneuver_index'],m.get('maneuver_artifact_sha256'))
                if self.fixed_key!=key:
                    self.fixed_segment=resolve_leg(m,self.current_points,load_links(self.args.map_dir),
                        FilePath(__file__).resolve().parents[1]/'routes/three_point_maneuver_prepared.json')
                    self.fixed_key=key;self.fixed_progress=None
                objects=self.convert_objects()
                e=self.ego;x,y=e.position.x+self.args.sim_offset_x,e.position.y+self.args.sim_offset_y
                if getattr(self.args,'position_source','ego')=='gps':
                    gx,gy=self.gps.pose.position.x,self.gps.pose.position.y
                    if not math.isfinite(gx) or not math.isfinite(gy) or math.hypot(gx-x,gy-y)>3.:
                        raise ValueError('GPS/ego position mismatch exceeds 3 m')
                    x,y=gx,gy
                result,self.fixed_progress=fixed_maneuver_result(self.current_points,m['direction'],x,y,
                    math.radians(e.heading+self.args.heading_offset_deg),math.hypot(e.velocity.x,e.velocity.y),objects,
                    self.fixed_progress,center_points=self.fixed_segment['center_points'])
            except (OSError,ValueError,KeyError,TypeError,ArithmeticError) as error:
                result=Result('STOP','Fixed maneuver: '+str(error),stop=True)
        else:
            try:
                objects=self.convert_objects() if self.object_time is not None and now-self.object_time<=self.args.timeout else []
                if sensor_snapshot is not None:objects+=sensor_snapshot.objects
                e=self.ego
                x,y=e.position.x+self.args.sim_offset_x,e.position.y+self.args.sim_offset_y
                if getattr(self.args,'position_source','ego')=='gps':
                    gx,gy=self.gps.pose.position.x,self.gps.pose.position.y
                    if not math.isfinite(gx) or not math.isfinite(gy) or math.hypot(gx-x,gy-y)>3.:
                        raise ValueError('GPS/ego position mismatch exceeds 3 m; check map origin/sensor offset')
                    x,y=gx,gy
                if sensor_snapshot is not None and getattr(sensor_snapshot,'road_required',True):
                    cfg=self.planner.cfg
                    station=self.planner.ref.project(x,y,math.radians(e.heading+self.args.heading_offset_deg),self.planner.progress)[0]
                    # Find the observed route prefix using the actual body center.
                    end=station
                    for at in range(141):
                        s=min(self.planner.ref.length,station+at*.5);point,theta=self.planner.ref.at(s)
                        bx,by=self.planner.body_center(point[0],point[1],theta)
                        if not sensor_snapshot.area.footprint_observed(bx,by,theta,cfg.ego_length,cfg.ego_width,cfg.margin):break
                        end=s
                        if s>=self.planner.ref.length:break
                    cfg.observed_end_s=end
                profile=getattr(self,'route_speed_profile',None)
                zone_cap=(profile.limit(x,y,math.radians(e.heading+self.args.heading_offset_deg),
                                        math.hypot(e.velocity.x,e.velocity.y),self.planner.progress)
                          if profile is not None else None)
                result=self.planner.plan(x,y,
                                         math.radians(e.heading+self.args.heading_offset_deg),
                                         math.hypot(e.velocity.x,e.velocity.y),objects,
                                         object_age=max(0.,now-self.object_time) if self.object_time else 0.,
                                         zone_cap=zone_cap,
                                         test_npc_ids=self.test_npc_stopped,now=now,
                                         scenario_npc_ids=self.held_test_npc_ids,
                                         braking_npc_ids=self.test_npc_braking)
                if sensor_snapshot is not None and getattr(sensor_snapshot,'road_required',True) and not result.stop:
                    available=max(0.,self.planner.cfg.observed_end_s-station-.5-
                                  math.hypot(e.velocity.x,e.velocity.y)*self.planner.cfg.reaction_seconds)
                    result.speed_mps=min(result.speed_mps,math.sqrt(2*self.planner.cfg.braking_deceleration*available))
            except (ValueError,ArithmeticError) as error:
                result=Result('STOP',str(error),stop=True)
        m=getattr(self,'mission_message',None)
        if (result.state=='ARRIVED' and m is not None and m.get('maneuver_index') is None
                and m.get('leg_index',0)<m.get('leg_count',1)-1 and now-self.mission_time<=.5
                and m.get('digest')==(self.digest.hex() if self.digest else None)
                and m.get('state') in ('DRIVING_TO_DESTINATION','RETURNING_TO_START')
                and self.planner.active is None):
            e=self.ego;px,py=e.position.x+self.args.sim_offset_x,e.position.y+self.args.sim_offset_y
            if getattr(self.args,'position_source','ego')=='gps':px,py=self.gps.pose.position.x,self.gps.pose.position.y
            result=precise_approach_result(self.current_points,px,py,
                math.radians(e.heading+self.args.heading_offset_deg),math.hypot(e.velocity.x,e.velocity.y),objects)
        profile=getattr(self,'route_speed_profile',None)
        if profile is not None and not result.stop and self.ego is not None and (getattr(self,'mission_message',None) or {}).get('maneuver_index') is None:
            e=self.ego;px,py=e.position.x+self.args.sim_offset_x,e.position.y+self.args.sim_offset_y
            if getattr(self.args,'position_source','ego')=='gps' and self.gps is not None:
                px,py=self.gps.pose.position.x,self.gps.pose.position.y
            cap=profile.limit(px,py,math.radians(e.heading+self.args.heading_offset_deg),
                              math.hypot(e.velocity.x,e.velocity.y),self.planner.progress)
            if cap is not None:
                result.speed_mps=min(result.speed_mps,cap)
                result.reason+=f'; map speed limit {cap*3.6:.1f} km/h'
        if getattr(self.args,'lidar_input',False):
            if (self.object_time is None or time.monotonic()-self.object_time>.30
                    or self.count_publishers(self.args.object_topic)!=1):
                result=Result('STOP','LiDAR missing, invalid, ambiguous or stale',stop=True)
            elif not result.stop:
                result.speed_mps=min(result.speed_mps,self.args.cruise_kmh/3.6)
        stamp=self.get_clock().now().to_msg()
        message=path_message(result.points,stamp)
        self.delivery_bundle_pub.publish(String(data=json.dumps(dict(
            encounter=getattr(result,'diagnostics',{}).get('choice','base'),
            prediction_time=(self.object_time if getattr(result,'diagnostics',{}).get('oncoming') else None),
            held_test_npc_ids=sorted(self.held_test_npc_ids),
            passing_test_npc_id=(self.planner.test_passing_id
                                if self.planner is not None and self.planner.active is not None
                                and not result.stop and result.offset>0. else None),
            digest=self.digest.hex() if self.digest else None,
            session=getattr(self,'mission_epoch',None)[0] if getattr(self,'mission_epoch',None) is not None else None,
            trip=getattr(self,'mission_epoch',None)[1] if getattr(self,'mission_epoch',None) is not None else None,
            cruise_kmh=getattr(self.args,'cruise_kmh',5.),
            points=result.points,stop=bool(result.stop),speed=float(result.speed_mps),planner_state=result.state,offset=float(result.offset),
            maneuver_index=(getattr(self,'mission_message',None) or {}).get('maneuver_index'),
            direction=(getattr(self,'mission_message',None) or {}).get('direction','forward')))))
        self.local_pub.publish(message)
        self.selected_pub.publish(message)
        self.stop_pub.publish(Bool(data=result.stop))
        self.speed_pub.publish(Float32(data=float(result.speed_mps)))
        # 기록용 보수적 원형 차체 간격/TTC. 실제 충돌 판정은 MORAI에서 별도 확인한다.
        if getattr(self,'metrics_pub',None) is not None and self.ego is not None and self.planner is not None:
            e=self.ego
            ex,ey=e.position.x,e.position.y
            nearest=None;ttc=None
            for o in objects:
                dx,dy=o.x-ex,o.y-ey
                distance=math.hypot(dx,dy)
                gap=distance-.5*math.hypot(self.planner.cfg.ego_length,self.planner.cfg.ego_width)-.5*math.hypot(o.length,o.width)
                nearest=gap if nearest is None else min(nearest,gap)
                yaw=math.radians(e.heading+self.args.heading_offset_deg)
                ego_speed=math.hypot(e.velocity.x,e.velocity.y)
                closing=((ego_speed*math.cos(yaw)-o.vx)*dx+
                         (ego_speed*math.sin(yaw)-o.vy)*dy)/max(distance,.001)
                if closing>.01:
                    value=max(0.,gap)/closing
                    ttc=value if ttc is None else min(ttc,value)
            self.metrics_pub.publish(String(data=json.dumps(dict(state=result.state,
                candidate_count=len(result.candidates),selected_points=len(result.points),
                nearest_clearance_lower_bound_m=nearest,radial_ttc_s=ttc,
                target_mps=result.speed_mps,encounter=getattr(result,"diagnostics",{}),collision_confirmed=None))))
        text=f'{result.state}: {result.reason}; left offset={result.offset:.2f} m'
        self.state_pub.publish(String(data=text))
        info=getattr(result,'diagnostics',{})
        event=(result.state,info.get('choice'),bool(info.get('returned')))
        elapsed=now-getattr(self,'last_decision_at',-math.inf)
        if (elapsed>=2. or info.get('returned') or
                (event!=getattr(self,'last_decision',None) and elapsed>=.4)):
            rejected=[c.get('reason') for c in result.candidates if not c.get('valid')]
            summary=dict(info, velocity_overrides=self.velocity_check.modes, target_kmh=round(result.speed_mps*3.6,2),
                         objects=[(o.id,round(o.x,1),round(o.y,1),round(math.hypot(o.vx,o.vy),2))
                                  for o in objects[:8]],
                         static=sum(math.hypot(o.vx,o.vy)<.1 for o in objects),
                         dynamic=sum(math.hypot(o.vx,o.vy)>=.1 for o in objects),
                         rejected=list(dict.fromkeys(rejected)))
            self.get_logger().info(text+' '+json.dumps(summary,ensure_ascii=False))
            self.last_decision,self.last_decision_at=event,now
        self.last_state=text
        if getattr(self,'debug_pub',None) is not None and self.ego is not None and self.planner is not None:
            e=self.ego;heading=math.radians(e.heading+self.args.heading_offset_deg)
            x,y=e.position.x+self.args.sim_offset_x,e.position.y+self.args.sim_offset_y
            if self.gps is not None:x,y=self.gps.pose.position.x,self.gps.pose.position.y
            x,y=self.planner.body_center(x,y,heading)
            shown=list(objects)
            if not shown and getattr(self,'sensor_bridge',None) is not None:
                shown=list(getattr(self.sensor_bridge,'extra_objects',[]))+list(getattr(self.sensor_bridge,'pending_obstacles',[]))
            metrics=getattr(sensor_snapshot,'metrics',None)
            self.debug_pub.publish(debug_markers(stamp,x,y,heading,self.planner.cfg,result,shown,
                self.planner.drivable_area,metrics,self.planner.ref))
            view=TransformStamped();view.header.frame_id='map';view.header.stamp=stamp;view.child_frame_id='lattice_view'
            view.transform.translation.x=float(x+15*math.cos(heading));view.transform.translation.y=float(y+15*math.sin(heading))
            view.transform.rotation.w=1.;self.view_tf.sendTransform(view)
        self.publish_plan_markers(stamp,result,objects)

    def publish_plan_markers(self,stamp,result,objects):
        markers=MarkerArray()
        clear=Marker();clear.action=Marker.DELETEALL;markers.markers.append(clear)
        for i,candidate in enumerate(result.candidates):
            m=Marker();m.header.frame_id='map';m.header.stamp=stamp;m.ns='left_candidates';m.id=i
            m.type=Marker.LINE_STRIP;m.pose.orientation.w=1.;m.scale.x=.12
            m.color.a=.6 if not candidate.get('selected') else 1.
            if candidate['valid']:
                m.color.g=.8;m.color.b=1.;m.color.r=.1
            else:
                m.color.r=1.;m.color.g=.15;m.color.b=.15
            if not candidate.get('eligible',True):
                m.color.r=.65;m.color.g=.65;m.color.b=.65
            if candidate.get('selected') and candidate['valid']:
                m.color.r=.9;m.color.g=.2;m.color.b=1.;m.scale.x=.25
            m.points=[Point(x=float(p[0]),y=float(p[1]),z=float(p[2])+.1) for p in candidate['points']]
            markers.markers.append(m)
        self.candidate_pub.publish(markers)
        boxes=MarkerArray();boxes.markers.append(clear)
        for i,obj in enumerate(objects):
            m=Marker();m.header.frame_id='map';m.header.stamp=stamp;m.ns='obstacles';m.id=i
            m.type=Marker.CUBE;m.pose.position.x=obj.x;m.pose.position.y=obj.y
            m.pose.position.z=self.ego.position.z+.5
            m.pose.orientation.z=math.sin(obj.heading/2);m.pose.orientation.w=math.cos(obj.heading/2)
            m.scale.x=obj.length;m.scale.y=obj.width;m.scale.z=1.
            m.color.r=1.;m.color.g=.3;m.color.a=.6;boxes.markers.append(m)
        self.object_pub.publish(boxes)
        if getattr(self,'road_pub',None) is not None:
            road_markers=MarkerArray();road_markers.markers.append(clear)
            area=self.planner.drivable_area if self.planner else None
            if area is not None:
                index=0
                for polygon in area.polygons:
                    for ring in [polygon['outer']]+polygon.get('holes',[]):
                        m=Marker();m.header.frame_id='map';m.header.stamp=stamp;m.ns='drivable_area';m.id=index
                        m.type=Marker.LINE_STRIP;m.pose.orientation.w=1.;m.scale.x=.15
                        m.color.r=.9;m.color.g=.8;m.color.b=.2;m.color.a=.9
                        m.points=[Point(x=float(p[0]),y=float(p[1]),z=float(p[2]) if len(p)>2 else 0.) for p in list(ring)+[ring[0]]]
                        road_markers.markers.append(m);index+=1
            self.road_pub.publish(road_markers)


def main(*, lidar_max_kmh=5.):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--speed-adaptive-candidates',action='store_true')
    parser.add_argument('--reference-preview-uses-ego-speed',action='store_true',
                        help='Use measured speed for the reaction distance during ordinary following')
    parser.add_argument('--curve-lateral-accel',type=float,default=.65,help='Reference curve speed calculation limit in m/s²')
    parser.add_argument('--planning-distance-limit-m',type=float,default=None)
    parser.add_argument('--speed-trial',action='store_true',help='Speed trial: stable collision grid and pre-entry speed schedule')
    parser.add_argument('--stop-for-moving-objects',action='store_true',help='Conservative speed trial: stop for any received moving object')
    parser.add_argument('--follow-lead-vehicle',action='store_true',
                        help='Follow an aligned NPC on the reference path using MORAI ObjectStatus velocities in km/h')
    parser.add_argument('--hold-test-npc',action='store_true',
                        help='Hold the single placed NPC until run_drive.sh --start-npc; re-arm for a new NPC ID')
    parser.add_argument('--planning-mode',choices=['road-aware','demo','sensor-fused'],default='road-aware',
                        help='road-aware requires verified boundaries; demo restores the earlier experimental fixed-envelope planner')
    parser.add_argument('--map-dir',type=FilePath,default=FilePath(__file__).resolve().parents[1]/'maps/chungbuk_uni')
    parser.add_argument('--return-file',type=FilePath)
    parser.add_argument('--sensor-config',type=FilePath,default=FilePath(__file__).with_name('sensor_road_config.json'))
    parser.add_argument('--ego-topic',default='/ego_vehicle_status')
    parser.add_argument('--position-source',choices=['gps','ego'],default='gps',help='Use the same position source as morai_goal_drive')
    parser.add_argument('--lidar-input',action='store_true')
    parser.add_argument('--object-topic',default='/object_status')
    parser.add_argument('--object-size-order',choices=['width-length','length-width'],default='width-length')
    parser.add_argument('--max-left',type=float,default=3.5,help='Legacy standalone configuration; road-aware node derives limits from verified boundaries')
    parser.add_argument('--cruise-kmh',type=float,default=5.)
    parser.add_argument('--avoid-kmh',type=float,default=3.)
    parser.add_argument('--transition-m',type=float,default=5.,help='Minimum entry/return transition length to search (m)')
    parser.add_argument('--max-transition-m',type=float,default=12.,help='Maximum transition length in smooth feasible-path search; set 5 for strict 5 m')
    parser.add_argument('--ego-length',type=float,default=4.8)
    parser.add_argument('--ego-width',type=float,default=1.9)
    parser.add_argument('--wheelbase',type=float,default=2.7)
    parser.add_argument('--max-steer-deg',type=float,default=36.25,help='Physical wheel angle; must match morai_goal_drive')
    parser.add_argument('--margin',type=float,default=.5)
    parser.add_argument('--timeout',type=float,default=.5)
    parser.add_argument('--sim-offset-x',type=float,default=0.)
    parser.add_argument('--sim-offset-y',type=float,default=0.)
    parser.add_argument('--heading-offset-deg',type=float,default=0.)
    args,ros_args=parser.parse_known_args()
    if args.lidar_input:
        if (args.planning_mode!='demo' or args.position_source!='gps'
                or max(args.cruise_kmh,args.avoid_kmh)>lidar_max_kmh):
            parser.error(f'LiDAR trial requires demo GPS mode at up to {lidar_max_kmh:g} km/h')
        args.object_topic='/porter2/lidar/objects'
        args.timeout=.30
    args.adaptive_road=args.planning_mode in ('road-aware','sensor-fused')
    if not all(math.isfinite(v) for v in vars(args).values() if isinstance(v,float)):
        parser.error('All numeric options must be finite')
    if not 0.<args.curve_lateral_accel<=.8:
        parser.error('--curve-lateral-accel must be greater than 0 and at most 0.8')
    if min(args.max_left,args.cruise_kmh,args.avoid_kmh,args.ego_length,args.ego_width,args.timeout,args.transition_m,args.wheelbase,args.max_steer_deg)<=0 or args.max_steer_deg>=90 or args.margin<0 or args.max_transition_m<args.transition_m:
        parser.error('Dimensions, speeds and timeout must be positive; margin must be nonnegative')
    if args.planning_distance_limit_m is not None and args.planning_distance_limit_m<=0:
        parser.error('Planning distance limit must be positive')
    rclpy.init(args=ros_args);node=LatticeNode(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        if node.test_npc_pool is not None:node.test_npc_pool.shutdown(wait=False,cancel_futures=True)
        if node.sensor_bridge is not None and callable(getattr(node.sensor_bridge,'close',None)):node.sensor_bridge.close()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
