"""Stationary MORAI evaluation. Ground truth is only saved for offline scoring."""
import sys,time
import rclpy,numpy as np
from rclpy.qos import qos_profile_sensor_data as qos
from morai_ros2_msgs.msg import ObjectStatusList
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage
from morai_sensor_frames import transform_matrix
rclpy.init()
n=rclpy.create_node('range_sample')
truth=[];poses=[];frames=[]
def objects(m):
    truth.append([[o.position.x,o.position.y,o.position.z] for o in m.obstacle_list if 'Cone' in o.name])
def tf(m):
    d={(v.header.frame_id.strip('/'),v.child_frame_id.strip('/')):v for v in m.transforms}
    if ('map','base_link') in d:poses.append(transform_matrix(d['map','base_link'].transform)@transform_matrix(d['base_link','map'].transform))
def cloud(m):
    frames.append(np.frombuffer(m.data,'<f4').reshape(-1,4).copy())
n.create_subscription(PointCloud2,'/lidar/points',cloud,qos)
n.create_subscription(ObjectStatusList,'/object_status',objects,qos)
n.create_subscription(TFMessage,'/tf',tf,qos)
end=time.monotonic()+6
while time.monotonic()<end and (len(frames)<int(sys.argv[2]) or not poses or not truth):
    rclpy.spin_once(n,timeout_sec=.1)
assert frames and poses and truth
assert max(np.linalg.norm(p-poses[0]) for p in poses)<.02 and truth[0]==truth[-1]
target=np.array(truth[-1]).reshape(-1,3)
relative=(target-poses[-1][:3,3])@poses[-1][:3,:3]
print(sys.argv[1],len(frames),target.round(2),relative.round(2),np.linalg.norm(relative[:,:2],axis=1))
np.savez_compressed('validation/lidar_link/'+sys.argv[1],xyz=np.array(frames)[:,:,:3],world=poses[-1],target=target)
n.destroy_node()
rclpy.shutdown()
