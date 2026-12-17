"""Stationary MORAI-only evaluation. Keep truth separate from the tracker."""
import math,time,tempfile
from pathlib import Path
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage
from morai_ros2_msgs.msg import EgoVehicleStatus,ObjectStatusList
from morai_sensor_frames import transform_matrix
from npc_spawn_client import Client,call,M

class Rolling(Client):
    def start(self,destination,speed):
        call('SetAI',M['Enable'](actor_info=self.actor,enable=False))
        call('SetPause',M['Enable'](actor_info=self.actor,enable=False))
        call('SetVelocity',M['Speed'](actor_info=self.actor,velocity=speed))

def stamp(m):
    return m.header.stamp.sec*10**9+m.header.stamp.nanosec

rclpy.init()
n=rclpy.create_node('stationary_npc_trial')
ego=[];truth=[];tf=[];clouds=[];seen=[]
def status(m):
    seen.append(len(m.npc_list)+len(m.pedestrian_list))
    for o in m.npc_list:
        truth.append((stamp(m),o.position.x,o.position.y,o.velocity.x,o.velocity.y))
def pose(m):
    d={(e.header.frame_id.strip('/'),e.child_frame_id.strip('/')):e for e in m.transforms}
    if ('map','base_link') in d and ('base_link','map') in d:
        a,b=d['map','base_link'],d['base_link','map']
        if stamp(a)==stamp(b):tf.append((stamp(a),transform_matrix(a.transform),transform_matrix(b.transform)))
def spin(seconds):
    until=time.monotonic()+seconds
    while time.monotonic()<until:
        rclpy.spin_once(n,timeout_sec=.05)
        if ego and (math.hypot(ego[-1].velocity.x,ego[-1].velocity.y)>.05 or
                    math.hypot(ego[-1].position.x+5.89,ego[-1].position.y-4.065)>.1):
            raise RuntimeError('Ego moved')
n.create_subscription(EgoVehicleStatus,'/ego_vehicle_status',ego.append,qos)
n.create_subscription(ObjectStatusList,'/object_status',status,qos)
n.create_subscription(TFMessage,'/tf',pose,qos)
n.create_subscription(PointCloud2,'/lidar/points',lambda m:clouds.append((stamp(m),np.frombuffer(m.data,'<f4').reshape(-1,4).copy())),qos)
spin(1.5)
if len(ego)<30 or not seen or max(seen) or not clouds or not tf or n.count_publishers('/ctrl_cmd'):
    raise RuntimeError('Need isolated stationary simulator')
out=Path(tempfile.mkdtemp(dir='validation/motion',prefix='npc.'))
print(out,flush=True)
client=Rolling()
try:
    print(client.spawn([10.07,4.21,10.23],-122,6,'2015_Kia_K5',7,None),flush=True)
    spin(6)
finally:
    client.cleanup()
    print('cleanup complete',flush=True)
    np.savez(out/'raw.npz',stamps=[c[0] for c in clouds],points=[c[1] for c in clouds],
             times=[v[0] for v in tf],base=[v[1] for v in tf],mount=[v[2] for v in tf],truth=truth)
    n.destroy_node()
    rclpy.shutdown()
print(len(clouds),len(truth),truth[:1],truth[-1:])
