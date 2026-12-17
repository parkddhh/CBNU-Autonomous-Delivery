"""Independent LiDAR detections -> map-frame ObjectStatusList. No simulator truth."""
from collections import deque
from pathlib import Path as FilePath
import json,time,os
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import Path
from motion import route_segments
from morai_ros2_msgs.msg import ObjectStatus,ObjectStatusList
from morai_sensor_frames import transform_matrix
from tracking import Tracker,interpolate

def ns(stamp):
    return stamp.sec*10**9+stamp.nanosec

class Adapter(Node):
    def __init__(self):
        super().__init__('porter_lidar_adapter')
        self.poses=deque(maxlen=80)
        self.occupancy=None
        if os.getenv('PORTER_OCCUPANCY')=='1':
            from occupancy import Occupancy
            self.occupancy=Occupancy()
            self.last_cell_status=None
        else:
            self.tracker=Tracker()
        self.pending=None
        self.route=None
        self.entry=None
        self.entry_matches=False
        if os.getenv('PORTER_STATIC_ROUTE')=='1':
            try:
                path=FilePath(__file__).resolve().parents[2]/'routes/common_entry_prepared.json'
                points=np.asarray(json.loads(path.read_text())['points'],float)[:,:2]
                if len(points)>1 and np.isfinite(points).all():
                    self.entry=points
            except (OSError,ValueError,KeyError,IndexError,TypeError):
                self.get_logger().warning('Common entry unavailable; normal LiDAR checks active')
        self.route_at=-float('inf')
        if os.getenv('PORTER_STATIC_ROUTE')=='1' or os.getenv('PORTER_SINGLE_CONE_TRIAL')=='1':self.create_subscription(Path,'/global_path',self.on_path,1)
        self.pub=self.create_publisher(ObjectStatusList,'/porter2/lidar/objects',1)
        self.create_subscription(TFMessage,'/tf',self.pose,qos_profile_sensor_data)
        self.create_subscription(String,'/porter2/lidar/detections',self.receive,1)
        self.create_timer(.025,self.flush)

    def on_path(self,m):
        self.route=None
        if m.header.frame_id=='map':
            self.route=route_segments([(p.pose.position.x,p.pose.position.y) for p in m.poses])
            self.route_at=time.monotonic()
            self.entry_matches=(self.entry is not None and self.route is not None
                and len(self.route[0])>=len(self.entry)
                and np.allclose(self.route[0][:len(self.entry)],self.entry,atol=.01,rtol=0))

    def pose(self,m):
        pairs={(v.header.frame_id.strip('/'),v.child_frame_id.strip('/')):v for v in m.transforms}
        if ('map','base_link') not in pairs:return
        try:
            base=pairs['map','base_link']
            laser=pairs['base_link','map']
            stamp=ns(base.header.stamp)
            mount=transform_matrix(laser.transform)
            if (stamp!=ns(laser.header.stamp) or
                np.linalg.norm(mount[:3,3]-[2.389,.008,1.622])>.02 or
                not np.allclose(mount[:3,:3],np.eye(3),atol=.001)):
                raise ValueError('HDL32 mount mismatch')
            pose=transform_matrix(base.transform)
            self.mount=mount
            if self.poses and stamp<=self.poses[-1][0]:return
            self.poses.append((stamp,pose))
            self.flush()
        except (KeyError,ValueError) as e:
            self.poses.clear()
            self.get_logger().error(str(e),throttle_duration_sec=2.)

    def receive(self,m):
        self.pending=json.loads(m.data)
        self.flush()

    def publish_cells(self,packet,pose,age):
        stamp=packet['stamp']
        boxes,stop=self.occupancy.update(stamp/1e9,pose,packet.get('evidence'),packet['lost'])
        out=ObjectStatusList()
        out.header.stamp.sec,out.header.stamp.nanosec=divmod(stamp,10**9)
        out.header.frame_id='lidar_stop' if stop else 'map'
        status=', '.join(stop) if stop else 'scan ready'
        if status!=self.last_cell_status:
            self.get_logger().info(f'occupancy5 {status} | boxes={len(boxes)}')
            self.last_cell_status=status
        for i,(x,y,z,length,width) in enumerate(boxes,1):
            obj=ObjectStatus()
            obj.unique_id=i  # frame-local serialization index only
            obj.name='occupied'
            obj.type=2
            obj.position.x,obj.position.y,obj.position.z=x,y,z
            obj.heading=0.
            obj.size.x,obj.size.y,obj.size.z=width,length,1.
            out.obstacle_list.append(obj)
        out.num_of_obstacle=len(boxes)
        self.pub.publish(out)
        print(json.dumps(dict(stamp=stamp,pose=pose.tolist(),mode='occupancy',
              age_ms=age*1000,process_ms=packet['process_ms'],lost=packet['lost'],
              stop=stop,motion=[],cells=len(self.occupancy.cells),
              envelopes=[[i,x,y,0.,l,w] for i,(x,y,z,l,w) in enumerate(boxes,1)],
              objects=[[i,'occupied',x,y,w] for i,(x,y,z,l,w) in enumerate(boxes,1)])),flush=True)

    def flush(self):
        packet=self.pending
        if packet is None:return
        stamp=packet['stamp']
        age=(self.get_clock().now().nanoseconds-stamp)*1e-9
        if not 0<=age<=.18:
            self.pending=None
            return
        if not self.poses or self.poses[-1][0]<stamp:return
        self.pending=None
        try:
            pose=interpolate(self.poses,stamp)@self.mount
            if self.occupancy is not None:
                self.publish_cells(packet,pose,age)
                return
            route=self.route if time.monotonic()-self.route_at<2.5 and self.count_publishers('/global_path')==1 else None
            entry=False
            if route is not None and self.entry_matches:
                dist=np.linalg.norm(self.entry-pose[:2,3],axis=1)
                k=int(np.argmin(dist))
                if k<len(dist)-1 and dist[k]<1.:
                    tangent=self.entry[k+1]-self.entry[k]
                    entry=bool(tangent@pose[:2,0]>.85*np.linalg.norm(tangent))
            tracks,stop=self.tracker.update(stamp/1e9,pose,packet['boxes'],route,entry=entry)
        except ValueError as e:
            self.get_logger().warning(str(e),throttle_duration_sec=2.)
            return
        out=ObjectStatusList()
        out.header.stamp.sec,out.header.stamp.nanosec=divmod(stamp,10**9)
        out.header.frame_id='map' if not stop else 'lidar_stop'
        for track in tracks:
            o=ObjectStatus()
            o.unique_id=track.uid
            o.name=track.kind
            o.type=2
            center,yaw,length,width=track.motion.envelope(track)
            o.position.x,o.position.y=map(float,center)
            o.position.z=float(track.xyz[2])
            o.heading=float(yaw)
            o.size.x,o.size.y=float(width),float(length)
            o.size.z=float(track.height)
            out.obstacle_list.append(o)
        out.num_of_obstacle=len(tracks)
        self.pub.publish(out)
        print(json.dumps(dict(stamp=stamp,pose=pose.tolist(),
               motion=[[o.uid,o.motion.label,o.motion.speed,o.motion.cover] for o in self.tracker.items
                       if o.moving or o.uncertain or o.motion.label=='partial surface' or o.kind=='vehicle?'],
               age_ms=age*1000,process_ms=packet['process_ms'],
               lost=packet['lost'],stop=stop,entry=entry,
               envelopes=[[o.unique_id,o.position.x,o.position.y,o.heading,o.size.y,o.size.x]
                          for o in out.obstacle_list],objects=[[o.unique_id,o.name,o.position.x,o.position.y,o.size.x]
               for o in out.obstacle_list])),flush=True)

if __name__=='__main__':
    rclpy.init()
    node=Adapter()
    try:rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
