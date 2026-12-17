"""Static scene evaluation only. Compares RViz boxes against MORAI reference points."""
import sys,time
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import MarkerArray,Marker
from morai_ros2_msgs.msg import ObjectStatusList
from morai_sensor_frames import transform_matrix

rclpy.init()
node=rclpy.create_node('porter_static_score')
poses=[];refs=[];results={}
def tf(m):
    d={(v.header.frame_id.strip('/'),v.child_frame_id.strip('/')):v for v in m.transforms}
    if ('map','base_link') in d:
        poses.append(transform_matrix(d['map','base_link'].transform)@transform_matrix(d['base_link','map'].transform))
def boxes(m):
    if not poses or not refs:return
    truth=refs[-1]
    for o in list(truth.npc_list)+list(truth.obstacle_list):
        label='vehicle?' if o.type==1 else 'cone?'
        err=[]
        for b in m.markers:
            if b.type!=Marker.TEXT_VIEW_FACING or not b.text.startswith(label):continue
            c=next(x for x in m.markers if x.ns=='box' and x.id==b.id)
            p=c.pose.position
            xy=(poses[-1]@[p.x,p.y,p.z,1])[:2]
            err.append(np.linalg.norm(xy-[o.position.x,o.position.y]))
        results.setdefault(o.name,[]).append(min(err,default=np.inf))
node.create_subscription(TFMessage,'/tf',tf,qos)
node.create_subscription(ObjectStatusList,'/object_status',refs.append,qos)
node.create_subscription(MarkerArray,'/porter2/lidar/boxes',boxes,qos)
if len(sys.argv)>1:
    saved=[]
    def sample(m):
        if not saved:
            np.save(sys.argv[1],np.frombuffer(m.data,'<f4').reshape(-1,4))
            saved.append(True)
    node.create_subscription(PointCloud2,'/lidar/points',sample,qos)
until=time.monotonic()+6
while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.1)
assert poses and max(np.linalg.norm(p[:3,3]-poses[0][:3,3]) for p in poses)<.05
for name,values in results.items():
    threshold=.5 if 'Cone' in name else 2.
    hits=[v for v in values if v<threshold]
    print(name,'hits',len(hits),'/',len(values),'threshold',threshold,'median xy m',np.median(hits) if hits else None)
node.destroy_node()
rclpy.shutdown()
