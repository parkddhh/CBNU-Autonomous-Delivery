"""Independent geometry-only detector. No vehicle control or ground truth input."""
import math,os
import time
import json
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos_event import SubscriptionEventCallbacks
from visualization_msgs.msg import Marker,MarkerArray
from sensor_msgs.msg import PointCloud2
from detect import detect
from std_msgs.msg import String


class Detector(Node):
    def __init__(self):
        super().__init__('porter_geometry')
        self.pub=self.create_publisher(MarkerArray,'/porter2/lidar/boxes',2)
        self.link=self.declare_parameter('lattice_link',False).value
        if self.link:
            self.raw=self.create_publisher(String,'/porter2/lidar/detections',1)
        self.lost=0
        self.capture=os.getenv('PORTER_CAPTURE_DIR')
        self.saved=0
        self.create_subscription(PointCloud2,'/lidar/points',self.cloud,qos_profile_sensor_data,
            event_callbacks=SubscriptionEventCallbacks(message_lost=self.loss))

    def loss(self,event):
        self.lost+=event.total_count_change

    def cloud(self,m):
        start=time.monotonic()
        if (m.header.frame_id!='/map' or m.is_bigendian or m.point_step!=16 or
            m.row_step!=m.width*16 or len(m.data)!=m.row_step*m.height or
            [(f.name,f.offset,f.datatype) for f in m.fields[:3]]!=[('x',0,7),('y',4,7),('z',8,7)]):
            self.get_logger().error('Unexpected HDL32 wire format', throttle_duration_sec=5.)
            return
        xyz=np.frombuffer(m.data,'<f4').reshape(-1,4)[:,:3]
        if self.link:
            valid=np.isfinite(xyz).all(axis=1)
            if len(xyz)!=69504 or np.count_nonzero(valid & (xyz[:,0]>2) & (xyz[:,2]<-.5))<100:
                self.get_logger().error('Invalid HDL32 coverage', throttle_duration_sec=2.)
                return
        evidence={'columns':[]} if self.link and os.getenv('PORTER_OCCUPANCY')=='1' else None
        boxes=detect(xyz,extended=self.link,evidence=evidence)
        if self.link:
            self.raw.publish(String(data=json.dumps(dict(
                stamp=m.header.stamp.sec*10**9+m.header.stamp.nanosec,boxes=boxes,
                **({"evidence":evidence} if evidence is not None else {}),
                process_ms=(time.monotonic()-start)*1000,lost=self.lost),allow_nan=False)))
        result=MarkerArray()
        clear=Marker()
        clear.header.stamp=m.header.stamp
        clear.header.frame_id='porter_hdl32'
        clear.action=Marker.DELETEALL
        result.markers.append(clear)
        for i,b in enumerate(boxes):
            for text in (False, True):
                marker=Marker()
                marker.header=clear.header
                marker.ns='label' if text else 'box'
                marker.id=i
                marker.type=Marker.TEXT_VIEW_FACING if text else Marker.CUBE
                marker.lifetime.nanosec=350000000
                pos=marker.pose.position
                pos.x,pos.y,pos.z=b['xyz']
                yaw=0 if text else b['yaw']
                marker.pose.orientation.w=math.cos(yaw/2)
                marker.pose.orientation.z=math.sin(yaw/2)
                marker.scale.x,marker.scale.y,marker.scale.z=b['size']
                color={'cone?':(1.,.43,.02),'vehicle?':(.08,1.,.5),'obstacle':(.35,.72,1.)}[b['kind']]
                marker.color.r,marker.color.g,marker.color.b=color
                marker.color.a=.6
                if text:
                    pos.z+=b['size'][2]/2+.32
                    marker.scale.z=.52
                    pos.y+=.72
                    marker.color.a=1.
                    marker.text=f"{b['kind']} {math.hypot(*b['xyz'][:2]):.1f}m"
                result.markers.append(marker)
        self.pub.publish(result)
        ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec
        if self.capture and self.saved<1200:
            try:
                with open(os.path.join(self.capture,str(ns)+'.bin'),'xb') as f:
                    f.write(memoryview(m.data))
                self.saved+=1
            except OSError as exc:
                self.get_logger().error(str(exc))
                self.capture=None
        print(json.dumps(dict(t=start,ns=ns,stamp=m.header.stamp.sec+m.header.stamp.nanosec/1e9,
              lost=self.lost,ms=(time.monotonic()-start)*1000,boxes=boxes,
              **({"evidence":evidence} if evidence is not None else {}))),flush=True)


if __name__=='__main__':
    rclpy.init()
    node=Detector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
