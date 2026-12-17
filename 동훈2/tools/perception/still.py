"""Re-run the detector on one saved MORAI frame. Isolated RViz domain."""
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2,PointField
from node import Detector

rclpy.init()
node=Detector()
node.destroy_subscription(next(s for s in node.subscriptions if s.topic_name=='/lidar/points'))
pub=node.create_publisher(PointCloud2,'/porter2/lidar/points',qos_profile_sensor_data)
a=np.load('validation/perception/combined.npy')
assert a.shape==(69504,4) and a.dtype==np.float32
m=PointCloud2(height=1,width=len(a),point_step=16,row_step=a.nbytes,is_dense=True)
m.fields=[PointField(name=k,offset=4*i,datatype=PointField.FLOAT32,count=1)
          for i,k in enumerate(('x','y','z','intensity'))]
m.data=a.tobytes()
def tick():
    m.header.stamp=node.get_clock().now().to_msg()
    m.header.frame_id='/map'
    node.cloud(m)
    m.header.frame_id='porter_hdl32'
    pub.publish(m)
node.create_timer(.2,tick)
try:
    rclpy.spin(node)
except (KeyboardInterrupt,ExternalShutdownException):
    pass
finally:
    node.destroy_node()
    rclpy.try_shutdown()
