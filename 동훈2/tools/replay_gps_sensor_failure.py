#!/usr/bin/env python3
"""Replay captured stopped pose/route through GPS planning, without ROS sockets."""
import argparse,json
from pathlib import Path
from types import SimpleNamespace
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
from morai_ros2_msgs.msg import EgoVehicleStatus,ObjectStatusList
from rosidl_runtime_py.set_message import set_message_fields
from morai_path_message import path_message
from test_lattice_ros import MessageTests

p=argparse.ArgumentParser(description=__doc__);p.add_argument('events');p.add_argument('--output',required=True);a=p.parse_args()
latest={};counts=[]
for line in open(a.events):
    event=json.loads(line);latest[event['topic']]=event['msg']
    if event['topic']=='/sensor_road/cones':counts.append(len(json.loads(event['msg']['data'])['cones']))
fixture=MessageTests();fixture.setUp();n=fixture.node
n.args.adaptive_road=True;n.args.position_source='gps';n.args.cruise_kmh=5.;n.args.avoid_kmh=3.;n.sensor_mode=True
cfg=json.loads(Path(__file__).with_name('sensor_road_trial_config.json').read_text())
n.sensor_bridge=SimpleNamespace(config=cfg,poll=lambda now:(None,'',False),invalidate=lambda error:None)
points=[[d['pose']['position'][k] for k in ('x','y','z')] for d in latest['/global_path']['poses']]
n.on_path(path_message(points,Time()))
ego=EgoVehicleStatus();set_message_fields(ego,latest['/ego_vehicle_status'])
gps=PoseStamped();set_message_fields(gps,latest['/gps/map_pose'])
objects=ObjectStatusList();set_message_fields(objects,latest['/object_status'])
results=[]
for reason in ('Near-field left/right boundaries unavailable','MORAI pose interpolation gap too large',
               'MORAI acquisition pose missing/stale','Camera/LiDAR acquisition timestamps stale or unsynchronized'):
    n.sensor_bridge.poll=lambda now,r=reason:(None,r,False)
    n.on_ego(ego);n.on_gps(gps);n.on_objects(objects);n.on_path(path_message(points,Time()));n.tick()
    results.append(dict(injected_sensor_failure=reason,stop=n.stop_pub.messages[-1].data,
                        speed_mps=n.speed_pub.messages[-1].data,state=n.state_pub.messages[-1].data))
assert counts and max(counts)==0
assert objects.num_of_obstacle==0 and objects.num_of_npcs==0 and objects.num_of_pedestrian==0
assert all(not r['stop'] and r['speed_mps']>0 and r['state'].startswith('FOLLOW:') for r in results),results
report=dict(scope='Component replay of actual captured pose/global route and empty obstacle events; no real simulator movement',
            route_points=len(points),gps_xy=[gps.pose.position.x,gps.pose.position.y],captured_cone_messages=len(counts),
            captured_cone_candidates=sum(counts),cases=results,passed=True)
Path(a.output).write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
