"""ROS adapter for calibrated, time-aligned camera/LiDAR road observations."""
import json
import copy
import math
from pathlib import Path
import time
from types import SimpleNamespace
import cv2
import numpy as np
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage,PointCloud2,CameraInfo
from std_msgs.msg import String
from tf2_ros import Buffer,TransformListener
from tf2_msgs.msg import TFMessage
from morai_sensor_frames import MoraiSensorFrames
from background_perception import BackgroundPerception
from sensor_pair_buffer import SensorPairBuffer
from camera_lane_corridor import LaneCorridorEstimator,marking_observations,calibrated_ipm_plane
from camera_road_model import camera_supported_corridor
from road_observation_history import RoadObservationHistory
from curve_lane_detector import detect_lanes
from cone_road_measurement import measure_cones,lattice_obstacles
from sensor_road_geometry import FusionConfig,fit_ground,lane_points,fuse_corridor,transform_points,lidar_obstacles,cloud_path_conflict,raised_points


def seconds(stamp):return stamp.sec+stamp.nanosec*1e-9


def matrix(transform):
    q=transform.rotation;t=transform.translation
    x,y,z,w=q.x,q.y,q.z,q.w
    norm=math.sqrt(x*x+y*y+z*z+w*w)
    if not math.isfinite(norm) or abs(norm-1.)>.01:raise ValueError('Invalid TF quaternion')
    x,y,z,w=x/norm,y/norm,z/norm,w/norm
    result=np.eye(4)
    result[:3,:3]=[[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                   [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                   [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
    result[:3,3]=[t.x,t.y,t.z]
    if not np.isfinite(result).all():raise ValueError('Invalid TF translation')
    return result


def cloud_xyz(message):
    fields={f.name:f for f in message.fields}
    if message.width*message.height<=0:raise ValueError('Empty LiDAR scan')
    order='>' if message.is_bigendian else '<';formats=[];offsets=[]
    for name in ('x','y','z'):
        f=fields.get(name)
        if f is None or f.count!=1 or f.datatype not in (7,8):raise ValueError('LiDAR XYZ float fields required')
        formats.append(order+('f4' if f.datatype==7 else 'f8'));offsets.append(f.offset)
    if message.row_step<message.point_step*message.width:raise ValueError('Invalid PointCloud2 row_step')
    required=message.row_step*(message.height-1)+message.point_step*message.width
    if len(message.data)<required:raise ValueError('Truncated PointCloud2')
    dtype=np.dtype(dict(names=['x','y','z'],formats=formats,offsets=offsets,itemsize=message.point_step))
    data=np.ndarray((message.height,message.width),dtype=dtype,buffer=bytes(message.data),
                    strides=(message.row_step,message.point_step))
    points=np.column_stack([data[name].ravel() for name in ('x','y','z')]).astype(float)
    return points[np.isfinite(points).all(axis=1)]


class SensorRoadBridge:
    def __init__(self,node,config_file):
        self.node=node;self.config=json.loads(Path(config_file).read_text())
        self.cfg=FusionConfig(**self.config.get('estimator',{}))
        self.morai_frames=None
        if self.config.get('frame_adapter')=='recorded_morai':
            self.morai_frames=MoraiSensorFrames(self.config['recorded_profile'])
            self.frame_sub=node.create_subscription(TFMessage,'/tf',self.morai_frames.ingest,qos_profile_sensor_data)
        else:
            self.tf=Buffer(cache_time=Duration(seconds=5.));self.listener=TransformListener(self.tf,node)
        self.input_buffer=SensorPairBuffer()
        self.image=self.cloud=self.camera_info=None;self.image_received=self.cloud_received=-math.inf
        self.image_seq=self.cloud_seq=0;self.cached_key=None;self.cached=None
        self.publisher=node.create_publisher(String,'/sensor_road/status',1)
        self.cones_publisher=node.create_publisher(String,'/sensor_road/cones',1)
        self.road_history=RoadObservationHistory() if self.config.get('use_road_history') else None
        self.lane_estimator=LaneCorridorEstimator() if self.config.get('lane_road_mode') else None
        self.background=BackgroundPerception(self) if self.config.get('background_perception') else None
        self.subscriptions=[
            node.create_subscription(CompressedImage,self.config['image_topic'],self.on_image,qos_profile_sensor_data),
            node.create_subscription(PointCloud2,self.config['lidar_topic'],self.on_cloud,qos_profile_sensor_data),
            node.create_subscription(CameraInfo,self.config['camera_info_topic'],self.on_info,qos_profile_sensor_data)]

    def on_image(self,msg):
        self.image=msg;self.image_received=time.monotonic();self.image_seq+=1
        self.input_buffer.add('image',msg,self.image_received,self.image_seq)
        if self.background is not None:self.background.wake.set()

    def on_cloud(self,msg):
        self.cloud=msg;self.cloud_received=time.monotonic();self.cloud_seq+=1
        self.input_buffer.add('cloud',msg,self.cloud_received,self.cloud_seq)
        if self.background is not None:self.background.wake.set()

    def freeze_snapshot(self,now):
        c=self.config;ros_now=self.node.get_clock().now().nanoseconds/1e9
        image,cloud=self.input_buffer.select(now,ros_now,c.get('max_age_s',.5),c.get('max_skew_s',.12))
        view=copy.copy(self)
        view.image,view.image_received,view.image_seq=image.message,image.received,image.sequence
        view.cloud,view.cloud_received,view.cloud_seq=cloud.message,cloud.received,cloud.sequence
        return view

    def poll(self,now):
        observation,error,hazard=self.background.poll(now)
        if observation is not None:
            age=self.node.get_clock().now().nanoseconds/1e9-observation.stamp
            if age<0 or age>self.config.get('max_age_s',.5):
                observation=None;error='Optional obstacle observation stale'
        return observation,error,hazard

    @property
    def pending_obstacles(self):
        if self.background is None:return []
        with self.background.lock:return list(self.background.obstacles)

    def close(self):
        if self.background is not None:self.background.close()
    def on_info(self,msg):self.camera_info=msg;self.cached_key=None

    def lookup(self,target,source,stamp):
        if getattr(self,'morai_frames',None) is not None:return self.morai_frames.lookup(target,source,stamp)
        try:return matrix(self.tf.lookup_transform(target,source,Time.from_msg(stamp),timeout=Duration(seconds=0.)).transform)
        except Exception as error:raise ValueError(f'Calibrated TF unavailable: {target} <- {source}: {error}')

    def snapshot(self,now):
        c=self.config
        if c.get('calibration_verified') is not True:
            raise ValueError('Sensor calibration not verified: check optical TF, LiDAR frame and camera intrinsics in '+c.get('config_name','sensor_road_config.json'))
        age=float(c.get('max_age_s',.5));skew=float(c.get('max_skew_s',.12))
        if self.image is None or self.cloud is None or max(now-self.image_received,now-self.cloud_received)>age:
            raise ValueError('Fresh camera and LiDAR are both required')
        it,lt=seconds(self.image.header.stamp),seconds(self.cloud.header.stamp)
        ros_now=self.node.get_clock().now().nanoseconds/1e9
        if min(it,lt)<=0 or max(abs(ros_now-it),abs(ros_now-lt))>age or abs(it-lt)>skew:
            raise ValueError('Camera/LiDAR acquisition timestamps stale or unsynchronized')
        expected_lidar=c.get('lidar_wire_frame',c['lidar_sensor_frame']) if c.get('frame_adapter')=='recorded_morai' else c['lidar_sensor_frame']
        if self.cloud.header.frame_id.strip('/')!=expected_lidar.strip('/'):
            raise ValueError('LiDAR frame mismatch; do not relabel sensor-local XYZ as map coordinates')
        if self.image.header.frame_id.strip('/')!=c['camera_input_frame'].strip('/'):
            raise ValueError('Camera frame mismatch')
        planner=getattr(self,'reference_planner',None)
        extras=getattr(self,'extra_objects',[])
        key=(self.image_seq,self.cloud_seq,id(planner),id(getattr(planner,'active',None)),
             tuple((o.id,o.x,o.y,o.length,o.width,o.vx,o.vy) for o in extras))
        if self.cached_key==key and self.cached is not None:return self.cached
        T_base_lidar=self.lookup(c['base_frame'],c['lidar_sensor_frame'],self.cloud.header.stamp)
        T_map_base=self.lookup(c['map_frame'],c['base_frame'],self.cloud.header.stamp)
        T_map_optical=self.lookup(c['map_frame'],c['camera_optical_frame'],self.image.header.stamp)
        points=transform_points(cloud_xyz(self.cloud),T_base_lidar)
        cfg=self.cfg
        keep=(points[:,0]>=-cfg.rear_m-1)&(points[:,0]<=cfg.front_m+1)&(abs(points[:,1])<12)&(abs(points[:,2]-cfg.ground_z)<3)
        points=points[keep];points=points[::max(1,math.ceil(len(points)/40000))]
        ground_error=None
        try:plane=fit_ground(points,cfg)
        except ValueError as exc:
            if not c.get('lane_road_mode'):raise
            ground_error=str(exc);plane=None
        if plane is not None:
            if self.road_history is not None:self.road_history.update(points,T_map_base,plane,lt)
            normal_map=T_map_base[:3,:3]@plane[0]
            plane_map=normal_map,plane[1]-float(normal_map@T_map_base[:3,3])
        frame=cv2.imdecode(np.frombuffer(bytes(self.image.data),dtype=np.uint8),cv2.IMREAD_COLOR)
        if frame is None:raise ValueError('Camera image decode failed')
        intr=c['intrinsics'];K=np.array([[intr['fx'],0,intr['cx']],[0,intr['fy'],intr['cy']],[0,0,1]],dtype=float)
        D=np.asarray(intr.get('distortion',[0]*5),dtype=float)
        expected_size=intr['height'],intr['width']
        if self.camera_info is not None and c.get('camera_info_source')!='verified_config':
            info=self.camera_info
            if info.distortion_model not in ('plumb_bob','rational_polynomial'):raise ValueError('Unsupported camera distortion model')
            if info.header.frame_id.strip('/')!=c['camera_optical_frame'].strip('/'):
                raise ValueError('CameraInfo must use the calibrated optical frame')
            K=np.asarray(info.k).reshape(3,3);D=np.asarray(info.d);expected_size=info.height,info.width
        if frame.shape[:2]!=expected_size or not np.isfinite(K).all() or not np.isfinite(D).all() or min(K[0,0],K[1,1])<=0:
            raise ValueError('Camera resolution/intrinsics mismatch')
        if c.get('lane_road_mode'):
            observation=self.lane_observation(frame,points,T_map_base,T_map_optical,K,D,plane,ground_error,lt,planner,extras)
            ros_end=self.node.get_clock().now().nanoseconds/1e9
            if max(time.monotonic()-self.image_received,time.monotonic()-self.cloud_received)>age or max(abs(ros_end-it),abs(ros_end-lt))>age:
                raise ValueError('Sensor processing exceeded freshness deadline')
            self.cached=observation;self.cached_key=key
            self.publisher.publish(String(data=json.dumps(dict(valid=True,**observation.metrics))))
            return observation
        cones=measure_cones(frame,points,np.linalg.inv(T_map_optical)@T_map_base,K,D,plane)
        self.cones_publisher.publish(String(data=json.dumps(dict(frame_id=c['base_frame'],stamp=lt,cones=cones))))
        objects=lattice_obstacles(cones,T_map_base)
        cone_only=c.get('obstacle_trigger_mode')=='confirmed_cones_or_objects'
        if not cone_only:objects+=lidar_obstacles(points,T_map_base,plane)
        all_objects=objects+extras
        road_required=bool(all_objects);cloud_conflict=False
        if planner is not None:
            # Check conflicts on the reference only. Width is not a prerequisite
            # for knowing that an obstacle is ahead on the intended path.
            pose=T_map_base[:3,3];yaw=math.atan2(T_map_base[1,0],T_map_base[0,0])
            station=planner.ref.project(float(pose[0]),float(pose[1]),yaw,planner.progress)[0]
            samples=planner.samples(station,min(planner.ref.length,station+planner.cfg.horizon),lambda s:0.)
            cloud_conflict=not cone_only and cloud_path_conflict(planner,samples,points,T_map_base,plane)
            road_required=bool(planner.active or cloud_conflict or planner.collisions(samples,all_objects,planner.cfg.cruise_mps))
        if getattr(self,'background',None) is not None:
            self.background.report_detection(road_required,self.cloud_seq,all_objects)
        area=None
        metrics=dict(road_required=road_required,cloud_conflict=cloud_conflict,obstacle_count=len(all_objects),
                     cone_candidates=len(cones),cones_with_measured_width=sum(d['road_width_m'] is not None for d in cones))
        if road_required:
            # Lanes and measured road boundaries are needed only for avoidance.
            _,_,_,_,curves=detect_lanes(frame,with_measurement=True,with_curves=True,metric_mode=True)
            boundaries=lane_points(curves,frame.shape[0],K,D,T_map_optical,np.linalg.inv(T_map_base),plane_map,allow_partial=True)
            geometry=(self.road_history.geometry(points,T_map_base,plane,lt) if self.road_history is not None else points)
            try:
                area,_,road_metrics=fuse_corridor(geometry,boundaries,T_map_base,cfg,ground_plane=plane,occupancy_points=points)
            except ValueError as original:
                if not c.get('camera_road_model_fallback'):raise
                try:
                    area,_,road_metrics=camera_supported_corridor(frame,points,np.linalg.inv(T_map_optical)@T_map_base,K,D,plane,T_map_base,cfg)
                    road_metrics['direct_corridor_rejection']=str(original)
                except ValueError as model_error:
                    raise ValueError(f'{original}; camera/LiDAR road model: {model_error}') from model_error
            road_metrics['historical_geometry_points']=len(geometry)-len(points)
            metrics.update(road_metrics)
        # Never publish a result that became stale during computation.
        ros_end=self.node.get_clock().now().nanoseconds/1e9
        if max(time.monotonic()-self.image_received,time.monotonic()-self.cloud_received)>age or max(abs(ros_end-it),abs(ros_end-lt))>age:
            raise ValueError('Sensor processing exceeded freshness deadline')
        self.cached=SimpleNamespace(area=area,objects=objects,metrics=metrics,stamp=lt,road_required=road_required)
        self.cached_key=key
        self.publisher.publish(String(data=json.dumps(dict(valid=True,**metrics))))
        return self.cached

    def lane_observation(self,frame,points,T_map_base,T_map_optical,K,D,plane,ground_error,stamp,planner,extras):
        c=self.config;ipm=c.get('lane_ipm',{});source='measured LiDAR plane'
        height_error=float(ipm.get('height_uncertainty_m',.03))
        angle_error=math.radians(float(ipm.get('angle_uncertainty_deg',.2)))
        if not 0<=height_error<=.1 or not 0<=angle_error<=math.radians(1.):
            raise ValueError('Camera IPM uncertainty outside trial limits')
        if plane is None:
            try:plane,height_error,angle_error=calibrated_ipm_plane(ipm)
            except ValueError as exc:raise ValueError(f'Camera IPM unavailable: {exc}; LiDAR ground: {ground_error}') from exc
            source='independently calibrated camera-road plane'
        T_optical_base=np.linalg.inv(T_map_optical)@T_map_base
        cones=measure_cones(frame,points,T_optical_base,K,D,plane)
        self.cones_publisher.publish(String(data=json.dumps(dict(frame_id=c['base_frame'],stamp=stamp,cones=cones))))
        detected=lattice_obstacles(cones,T_map_base);known=detected+extras
        road_required=bool(known)
        station=None
        if planner is not None:
            pose=T_map_base[:3,3];yaw=math.atan2(T_map_base[1,0],T_map_base[0,0])
            gx=pose[0]+c['gps_forward_m']*math.cos(yaw)-c['gps_left_m']*math.sin(yaw)
            gy=pose[1]+c['gps_forward_m']*math.sin(yaw)+c['gps_left_m']*math.cos(yaw)
            station=planner.ref.project(gx,gy,yaw,planner.progress)[0]
            samples=planner.samples(station,min(planner.ref.length,station+planner.cfg.horizon),lambda s:0.)
            road_required=bool(planner.active or planner.collisions(samples,known,planner.cfg.cruise_mps))
        if getattr(self,'background',None) is not None:self.background.report_detection(road_required,self.cloud_seq,known)
        observations=marking_observations(frame,K,D,np.linalg.inv(T_optical_base),plane)
        if planner is not None:
            # Plane uncertainty grows with distance; it erodes the observed
            # envelope rather than manufacturing a nominal lane width.
            camera_height=abs(float(plane[0]@np.linalg.inv(T_optical_base)[:3,3]+plane[1]))
            if camera_height<.3:raise ValueError('Camera IPM height implausible')
            def error(p):
                distance=np.linalg.norm(p[:,:2],axis=1)
                return height_error*distance/camera_height+angle_error*distance**2/camera_height
            self.lane_estimator.observe(observations,T_map_base,planner.ref,stamp,error)
        metrics=dict(road_required=road_required,cloud_conflict=False,cone_candidates=len(cones),
                     cones_with_measured_width=0,obstacle_count=len(known),marking_candidates=len(observations),
                     ipm_plane_source=source,lidar_ground_error=ground_error)
        area=None;objects=detected
        if road_required:
            if planner is None:raise ValueError('Global Path required for camera lane geometry')
            occupied=transform_points(raised_points(points,plane),T_map_base)[:,:2]
            area,road_metrics=self.lane_estimator.corridor(planner.ref,station,occupied,c.get('lane_contract',{}),
                planner.cfg.ego_width/2+planner.cfg.margin+planner.cfg.tracking_left_m)
            metrics.update(road_metrics)
            # Raw LiDAR occupancy and every simulator/sensor object are checked
            # along the whole selected path, including the opposing lane.
            objects=detected+lidar_obstacles(points,T_map_base,plane)
        return SimpleNamespace(area=area,objects=objects,metrics=metrics,stamp=stamp,road_required=road_required,
                               reference_id=id(planner.ref) if planner is not None else None)

    @staticmethod
    def detect(frame):
        _,_,_,_,curves=detect_lanes(frame,with_measurement=True,with_curves=True,metric_mode=True)
        if set(curves)!={'left','right'}:raise ValueError('Two observed camera lane boundaries unavailable')
        return None,None,None,curves

    def invalidate(self,reason):
        self.cached_key=None;self.cached=None
        self.publisher.publish(String(data=json.dumps(dict(valid=False,reason=str(reason)))))
