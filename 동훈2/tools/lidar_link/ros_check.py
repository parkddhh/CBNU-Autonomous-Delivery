"""Isolated ROS graph test using an actual cone cluster relocated to a straight course."""
import os, time, json
import numpy as np
import rclpy
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped,PoseStamped
from morai_ros2_msgs.msg import EgoVehicleStatus
from nav_msgs.msg import Path
from morai_path_message import path_message
from detect import detect
from sensor_msgs.msg import PointCloud2,PointField

assert os.environ['ROS_DOMAIN_ID']=='86' and os.environ['ROS_LOCALHOST_ONLY']=='1'
rclpy.init()
n=rclpy.create_node('isolated_cone_check')
tf=n.create_publisher(TFMessage,'/tf',10)
gps=n.create_publisher(PoseStamped,'/gps/map_pose',2)
ego=n.create_publisher(EgoVehicleStatus,'/ego_vehicle_status',2)
path=n.create_publisher(Path,'/global_path',1)
cloud=n.create_publisher(PointCloud2,'/lidar/points',2)
bundles=[]
n.create_subscription(String,'/delivery/lattice_bundle',lambda m:bundles.append((time.monotonic(),json.loads(m.data))),10)
raw=np.load('validation/lidar_link/range20.npz')['xyz'][0]
b,=[v for v in detect(raw,extended=True) if v['kind']=='cone?']
# This is a test fixture. Flat road plus observed raw points in a 0.45 m disk.
cluster=raw[np.linalg.norm(raw[:,:2]-b['xyz'][:2],axis=1)<.45].copy()
cluster[:,:2]+=[19.5-b['xyz'][0],-b['xyz'][1]]
xx,yy=np.mgrid[2:31:.12,-9:9:.12]
ground=np.column_stack([xx.ravel(),yy.ravel(),np.full(xx.size,-1.85)])
xyz=np.zeros((69504,4),np.float32)
xyz[:len(cluster),:3]=cluster
xyz[len(cluster):len(cluster)+len(ground),:3]=ground
msg=PointCloud2(height=1,width=len(xyz),point_step=16,row_step=xyz.nbytes,is_dense=True)
msg.fields=[PointField(name=k,offset=4*i,datatype=7,count=1) for i,k in enumerate(['x','y','z','intensity'])]
msg.data=xyz.tobytes()
msg.header.frame_id='/map'
def transform(a,b,x,y,z,stamp):
    m=TransformStamped()
    m.header.frame_id=a;m.child_frame_id=b;m.header.stamp=stamp
    m.transform.translation.x=x;m.transform.translation.y=y;m.transform.translation.z=z
    m.transform.rotation.w=1.
    return m
start=time.monotonic()
for k in range(70):
    stamp=n.get_clock().now().to_msg()
    tf.publish(TFMessage(transforms=[transform('map','base_link',0.,.125,10.,stamp),
                                     transform('base_link','map',2.389,.008,1.622,stamp)]))
    g=PoseStamped();g.header.frame_id='map';g.pose.position.x=2.178;gps.publish(g)
    e=EgoVehicleStatus();e.position.z=10.;e.position.y=.125;ego.publish(e)
    if k%5==0:path.publish(path_message([(float(i),0.,10.) for i in range(100)],stamp))
    if k<50:
        msg.header.stamp=stamp
        cloud.publish(msg)
        last=time.monotonic()
    while time.monotonic()<start+(k+1)*.1:rclpy.spin_once(n,timeout_sec=.005)
ready=[m for t,m in bundles if last-2<t<last and not m['stop']]
stopped=[m for t,m in bundles if t>last+.5]
print('ready',len(ready),'after cutoff',len(stopped))
assert ready and stopped
print('max planned lateral offset',max(p[1] for m in ready for p in m['points']))
assert any(max(p[1] for p in m['points'])>2 for m in ready)
assert all(m['stop'] and m['speed']==0 for m in stopped)
print('cutoff to STOP ms',1000*min(t-last for t,m in bundles if t>last and m['stop']))
n.destroy_node()
rclpy.shutdown()
