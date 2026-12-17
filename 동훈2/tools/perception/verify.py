"""Read-only pose and timing check. Use from repository root."""
import json,time,sys,math
from pathlib import Path
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from morai_ros2_msgs.msg import GPSMessage,EgoVehicleStatus,CtrlCmd
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray
from morai_map_goal import Projection
from morai_sensor_frames import transform_matrix,stamp_seconds
from detect import MOUNT

def errors():
    lines=[s.split() for s in Path('/proc/net/snmp').read_text().splitlines() if s.startswith('Udp:')]
    return int(lines[1][lines[0].index('RcvbufErrors')])

info=json.loads(Path('map_data/chungbuk_uni/global_info.json').read_text())
proj=Projection(info['global_coordinate_system'])
origin=np.array(info['local_origin_in_global'][:2])
rclpy.init()
node=rclpy.create_node('porter_alignment_check')
poses=[];gps=[];ego=[];mount=[];times={};stamps=[]
gps_mount=np.array([2.178,-.125,1.389,1.])
def tf(m):
    pairs={(v.header.frame_id.strip('/'),v.child_frame_id.strip('/')):v for v in m.transforms}
    if ('map','base_link') not in pairs:return
    b=pairs['map','base_link']
    l=pairs['base_link','map']
    mount.append(np.linalg.norm(transform_matrix(l.transform)[:3,3]-MOUNT))
    poses.append((stamp_seconds(b.header.stamp),transform_matrix(b.transform)))
def fix(m):
    gps.append((stamp_seconds(m.header.stamp),np.array(proj.xy(m.longitude,m.latitude))-origin))
def status(m):
    ego.append((stamp_seconds(m.header.stamp),np.array([m.position.x,m.position.y])))
def timed(k,m):
    times.setdefault(k,[]).append(time.monotonic())
    if k=='boxes':stamps.append(stamp_seconds(m.markers[0].header.stamp))
node.create_subscription(TFMessage,'/tf',tf,qos)
node.create_subscription(GPSMessage,'/gps',fix,qos)
node.create_subscription(EgoVehicleStatus,'/ego_vehicle_status',status,qos)
for k,t,typ in [('drive','/ctrl_cmd',CtrlCmd),('lattice','/lattice/stop',Bool),('boxes','/porter2/lidar/boxes',MarkerArray)]:
    node.create_subscription(typ,t,lambda m,key=k:timed(key,m),qos)
start=errors()
until=time.monotonic()+float(sys.argv[1])
while time.monotonic()<until:
    rclpy.spin_once(node,timeout_sec=.1)
print('UDP errors',errors()-start)
for name,t in times.items():
    if len(t)>1:print(name,len(t),(len(t)-1)/(t[-1]-t[0]),'Hz max_ms',max(np.diff(t))*1000)
pt=np.array([t for t,p in poses])
def closest(t):
    return poses[np.argmin(abs(pt-t))]
print('base displacement m',np.linalg.norm(poses[-1][1][:2,3]-poses[0][1][:2,3]))
print('mount error m max',max(mount))
if stamps:print('cloud TF ms p50/p95/max',np.percentile([1000*abs(closest(t)[0]-t) for t in stamps],[50,95,100]))
residual=[np.linalg.norm((closest(t)[1]@gps_mount)[:2]-p) for t,p in gps if abs(closest(t)[0]-t)<.06]
if residual:print("GPS mount adjusted xy m",np.percentile(residual,[50,95,100]))
for name,data in [('gps',gps),('ego',ego)]:
    residual=[np.linalg.norm(closest(t)[1][:2,3]-p) for t,p in data if abs(closest(t)[0]-t)<.06]
    if residual:print(name,'xy error m p50/p95/max',len(residual),np.percentile(residual,[50,95,100]))
node.destroy_node()
rclpy.shutdown()
