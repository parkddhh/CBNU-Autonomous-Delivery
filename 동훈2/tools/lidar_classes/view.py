"""Visualization only. No planner, control, TF or ground truth dependency."""
from core import *
import json
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import Marker,MarkerArray

FRAME='porter_hdl32'

def load_model(folder):
    info=json.loads((folder/'report.json').read_text())
    if info['fields']!=FIELDS or info['classes']!=CLASSES:
        raise ValueError('classifier/schema mismatch')
    model=cv2.ml.RTrees_load(str(folder/'forest.xml'))
    if not model.isTrained() or model.getVarCount()!=len(FIELDS):
        raise ValueError('invalid classifier')
    return model

def markers(stamp,boxes,labels,scores):
    clear=Marker()
    clear.header.stamp=stamp
    clear.header.frame_id=FRAME
    clear.action=Marker.DELETEALL
    result=MarkerArray(markers=[clear])
    for i,(b,label,score) in enumerate(zip(boxes,labels,scores,strict=True)):
        for text in (False,True):
            m=Marker()
            m.header=clear.header
            m.ns='label' if text else 'box'
            m.id=i
            m.type=Marker.TEXT_VIEW_FACING if text else Marker.CUBE
            m.lifetime.nanosec=400000000
            pos=m.pose.position
            pos.x,pos.y,pos.z=map(float,b['xyz'])
            yaw=0 if text else b['yaw']
            m.pose.orientation.w=math.cos(yaw/2)
            m.pose.orientation.z=math.sin(yaw/2)
            m.scale.x,m.scale.y,m.scale.z=[max(.04,float(v)) for v in b['size']]
            m.color.r,m.color.g,m.color.b=COLORS[label]
            m.color.a=1. if text else .48
            if text:
                pos.z+=m.scale.z/2+.32
                m.scale.z=.42
                m.text=f"{CLASSES[label]}{'?' if score<.7 else ''} {score:.0%}  {math.hypot(pos.x,pos.y):.1f}m"
            result.markers.append(m)
    return result

class Viewer(Node):
    def __init__(self):
        super().__init__('porter_classes_view')
        self.model=load_model(VALID/'classes_model_02')
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.box=self.create_publisher(MarkerArray,'/porter2/classes/boxes',1)
        self.cloud=self.create_publisher(PointCloud2,'/porter2/classes/points',qos)
        self.create_subscription(PointCloud2,'/lidar/points',self.show,qos)

    def show(self,m):
        if (m.header.frame_id.strip('/')!='map' or m.point_step!=16 or m.is_bigendian
            or m.row_step!=m.width*16 or len(m.data)!=m.row_step*m.height
            or [(f.name,f.offset,f.datatype) for f in m.fields[:4]]!=
            [('x',0,7),('y',4,7),('z',8,7),('intensity',12,7)]):
            self.get_logger().error('Expected MORAI 32-channel XYZI',throttle_duration_sec=3.)
            return
        cloud=np.frombuffer(m.data,'<f4').reshape(-1,4)
        boxes,x=extract(cloud)
        result=markers(m.header.stamp,boxes,*classify(self.model,x))
        m.header.frame_id=FRAME
        self.cloud.publish(m)
        self.box.publish(result)

if __name__=='__main__':
    rclpy.init()
    node=Viewer()
    try:rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
