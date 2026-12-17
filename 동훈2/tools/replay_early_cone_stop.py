#!/usr/bin/env python3
"""Replay actual early stop with distant Rubber_Cone events; no ROS networking."""
import argparse,gzip,json,math
from pathlib import Path
from types import SimpleNamespace
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
from morai_ros2_msgs.msg import EgoVehicleStatus,ObjectStatusList
from rosidl_runtime_py.set_message import set_message_fields
from morai_path_message import path_message
from test_lattice_ros import MessageTests

p=argparse.ArgumentParser(description=__doc__);p.add_argument('case');p.add_argument('--output',required=True);a=p.parse_args()
with gzip.open(a.case,'rt') as f:case=json.load(f)
m=case['messages'];fixture=MessageTests();fixture.setUp();n=fixture.node
n.args.adaptive_road=True;n.args.position_source='gps';n.args.cruise_kmh=5.;n.args.avoid_kmh=3.;n.sensor_mode=True
cfg=json.loads(Path(__file__).with_name('sensor_road_trial_config.json').read_text())
n.sensor_bridge=SimpleNamespace(config=cfg,poll=lambda now:(None,'Ground support has inadequate spatial coverage',False),invalidate=lambda reason:None)
pts=[[d['pose']['position'][k] for k in ('x','y','z')] for d in m['/global_path']['poses']]
n.on_path(path_message(pts,Time()))
ego=EgoVehicleStatus();set_message_fields(ego,m['/ego_vehicle_status'])
gps=PoseStamped();set_message_fields(gps,m['/gps/map_pose'])
objects=ObjectStatusList();set_message_fields(objects,m['/object_status'])
n.on_ego(ego);n.on_gps(gps);n.on_objects(objects);n.tick()
first=dict(state=n.state_pub.messages[-1].data,stop=n.stop_pub.messages[-1].data,speed_mps=n.speed_pub.messages[-1].data)
assert not first['stop'] and first['state'].startswith('APPROACH:'),first
station=n.planner.ref.project(gps.pose.position.x,gps.pose.position.y,math.radians(ego.heading))[0]
samples=n.planner.samples(station,min(n.planner.ref.length,station+110),lambda s:0.)
obstacles=n.convert_objects();details=[];first_hit=None
for o in obstacles:
    hits=n.planner.collisions(samples,[o],5/3.6)
    details.append(dict(id=o.id,xy=[o.x,o.y],euclidean_distance_m=math.hypot(o.x-gps.pose.position.x,o.y-gps.pose.position.y),first_path_collision_m=None if not hits else min(hits)-station))
    if hits:first_hit=min(hits) if first_hit is None else min(first_hit,min(hits))
n.sensor_bridge.poll=lambda now:(None,'Road width not yet observed',True)
n.on_ego(ego);n.on_gps(gps);n.on_objects(objects);n.tick()
assert not n.stop_pub.messages[-1].data,n.state_pub.messages[-1].data
# A virtual pose near the actual cone must still stop with no measured width.
point,heading=n.planner.ref.at(first_hit-1.)
gps.pose.position.x,gps.pose.position.y=point[:2]
x,y=n.planner.body_center(*point[:2],heading);ego.position.x=x;ego.position.y=y;ego.heading=math.degrees(heading)
n.on_ego(ego);n.on_gps(gps);n.on_objects(objects);n.tick()
close=dict(state=n.state_pub.messages[-1].data,stop=n.stop_pub.messages[-1].data)
assert close['stop'],close
report=dict(scope='Actual captured early-stop pose/route/objects replay; near-cone pose is virtual; no real simulator drive',
    original_state=m['/lattice/status']['data'],actual_gps=m['/gps/map_pose']['pose']['position'],
    objects=details,distant_obstacle_replay=first,close_obstacle_without_road=close,passed=True)
Path(a.output).write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
