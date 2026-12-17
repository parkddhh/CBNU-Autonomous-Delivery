"""One temporary paused vehicle. Run only in a stationary simulator."""
import math,time,json
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from morai_ros2_msgs.msg import EgoVehicleStatus,ObjectStatusList
from npc_spawn_client import Client
import numpy as np
from sensor_msgs.msg import PointCloud2

class Parked(Client):
    def start(self,destination,speed):
        pass

rclpy.init()
n=rclpy.create_node('porter_target_check')
ego=[]
n.create_subscription(EgoVehicleStatus,'/ego_vehicle_status',ego.append,qos)
until=time.monotonic()+3
while len(ego)<65 and time.monotonic()<until:
    rclpy.spin_once(n,timeout_sec=.1)
if len(ego)<65 or any(math.hypot(m.position.x-ego[0].position.x,m.position.y-ego[0].position.y)>.03 for m in ego):
    raise RuntimeError('Need stationary ego')
e=ego[-1]
a=math.radians(e.heading)
x,y,z=e.position.x,e.position.y,e.position.z
if math.hypot(x-1.923,y-.046)>.5:
    raise RuntimeError('Initial position changed')
xyz=[x+8*math.cos(a)+5*math.sin(a),y+8*math.sin(a)-5*math.cos(a),z-.31]
client=Parked()
out=Path('validation/perception')
def check(m):
    for obj in m.npc_list:
        print(obj.name,[obj.position.x,obj.position.y,obj.position.z],
              [obj.size.x,obj.size.y,obj.size.z],flush=True)
def sample(m):
    np.save(out/'combined.npy',np.frombuffer(m.data,'<f4').reshape(-1,4))
try:
    print('spawn',xyz,e.heading,client.spawn(xyz,e.heading+90,0,'2015_Kia_K5',6,None),flush=True)
    time.sleep(2)
    n.create_subscription(ObjectStatusList,'/object_status',check,qos)
    n.create_subscription(PointCloud2,'/lidar/points',sample,qos)
    until=time.monotonic()+1
    while time.monotonic()<until:
        rclpy.spin_once(n,timeout_sec=.1)
    time.sleep(13)
finally:
    client.cleanup()
    print('cleaned',flush=True)
    n.destroy_node()
    rclpy.shutdown()
