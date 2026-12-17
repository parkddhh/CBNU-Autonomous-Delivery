"""Check fresh, continuous, non-inhibited LiDAR data before starting Drive."""
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from morai_ros2_msgs.msg import ObjectStatusList

rclpy.init()
n=rclpy.create_node('lidar_start_check')
name='/porter2/lidar/objects'
samples=[]
def receive(m):
    t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
    samples.append((time.monotonic(),t,n.get_clock().now().nanoseconds*1e-9-t,m.header.frame_id))
n.create_subscription(ObjectStatusList,name,receive,qos_profile_sensor_data)
end=time.monotonic()+4
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
def publishers(topic):
    return [p.node_name for p in n.get_publishers_info_by_topic(topic)]

controllers=publishers('/ctrl_cmd')
ok=(not controllers and publishers(name)==['porter_lidar_adapter'] and
    publishers('/delivery/lattice_bundle')==['morai_left_lattice'] and
    sum(p.node_name=='morai_left_lattice' for p in n.get_subscriptions_info_by_topic(name))==1 and
    len(samples)>=25 and time.monotonic()-samples[-1][0]<.2 and
    all(0<=age<.18 and frame=='map' for _,_,age,frame in samples[-25:]) and
    all(0<b[1]-a[1]<.2 and b[0]-a[0]<.2 for a,b in zip(samples[-25:],samples[-24:])))
n.destroy_node()
rclpy.shutdown()
if controllers:raise SystemExit(f'Drive not started. /ctrl_cmd already active: {controllers}')
if not ok:
    inhibited=sum(frame!='map' for _,_,_,frame in samples[-25:])
    if inhibited:
        raise SystemExit(f'Drive not started. LiDAR adapter stop in {inhibited}/25 frames. See objects.jsonl stop field.')
    raise SystemExit(f'Drive not started. Received {len(samples)} samples. Check timing and LiDAR/Lattice connections.')
