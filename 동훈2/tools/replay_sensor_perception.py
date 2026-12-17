#!/usr/bin/env python3
"""Run production perception on a recorded bag; does not execute generated paths."""
import argparse,bisect,json,sqlite3,time
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from left_lattice import Config,LeftLattice
from sensor_road_ros import SensorRoadBridge,seconds
from morai_left_lattice import LatticeNode

class Publisher:
    def publish(self,message):pass

p=argparse.ArgumentParser(description=__doc__);p.add_argument('bag');p.add_argument('--output',required=True);p.add_argument('--max-clouds',type=int,default=0);p.add_argument('--camera-road-model',action='store_true');p.add_argument('--config',type=Path,default=Path(__file__).with_name('sensor_road_trial_config.json'));a=p.parse_args()
path=Path(a.bag)
if path.is_dir():path=next(path.glob('*.db3'))
c=sqlite3.connect('file:'+str(path.resolve())+'?mode=ro',uri=True)
selected={'/tf','/camera/image/compressed','/lidar/points','/global_path','/ego_vehicle_status','/object_status'}
topics={r[0]:(r[1],get_message(r[2])) for r in c.execute('select id,name,type from topics') if r[1] in selected}
tf_id=next(i for i,t in topics.items() if t[0]=='/tf')
transforms=[deserialize_message(data,topics[tf_id][1]) for data, in c.execute('select data from messages where topic_id=? order by timestamp',(tf_id,))]
times=[seconds(m.transforms[0].header.stamp) for m in transforms if m.transforms]
clock=SimpleNamespace(ros=0.,mono=time.monotonic())
node=SimpleNamespace(create_publisher=lambda *args:Publisher(),create_subscription=lambda *args:object(),
    get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=int((clock.ros+time.monotonic()-clock.mono)*1e9))))
bridge=SensorRoadBridge(node,a.config)
if a.camera_road_model:bridge.config['camera_road_model_fallback']=True
planner=None;latest_ego=latest_objects=None;last_route=None;results=[];pose_index=0
for topic_id,stamp,data in c.execute('select topic_id,timestamp,data from messages order by timestamp'):
    if topic_id not in topics or topic_id==tf_id:continue
    name,cls=topics[topic_id];m=deserialize_message(data,cls)
    clock.ros=stamp/1e9;clock.mono=time.monotonic()
    if name=='/camera/image/compressed':bridge.on_image(m);continue
    if name=='/ego_vehicle_status':latest_ego=m;continue
    if name=='/object_status':latest_objects=m;continue
    if name=='/global_path':
        points=np.array([[p.pose.position.x,p.pose.position.y,p.pose.position.z] for p in m.poses])
        digest=hash(points.tobytes())
        if digest!=last_route and len(points)>1:
            planner=LeftLattice(points.tolist(),Config(step=.5,cruise_mps=5/3.6,avoid_mps=3/3.6,
                tracking_forward_m=.942,tracking_left_m=-.049,require_road_for_avoidance=True,
                group_known_static_obstacles=bool(bridge.config.get('lane_road_mode'))))
            last_route=digest
        continue
    if name!='/lidar/points':continue
    bridge.on_cloud(m);target=seconds(m.header.stamp)
    # Offline geometry replay has the acquired bracketing poses available. This
    # does not claim their packets arrived on time in the live run.
    while pose_index<len(transforms) and times[pose_index]<=target+.06:
        bridge.morai_frames.ingest(transforms[pose_index]);pose_index+=1
    bridge.reference_planner=planner;bridge.extra_objects=[]
    if latest_ego is not None and latest_objects is not None:
        context=SimpleNamespace(ego=latest_ego,objects=latest_objects,sensor_bridge=bridge,args=SimpleNamespace(sim_offset_x=0.,sim_offset_y=0.,object_size_order='width-length',heading_offset_deg=0.))
        bridge.extra_objects=LatticeNode.convert_objects(context)
    row=dict(stamp=target)
    try:
        view=bridge.freeze_snapshot(time.monotonic());observation=view.snapshot(time.monotonic())
        row.update(valid=True,**observation.metrics)
        if observation.road_required and planner is not None:
            planner.active=None;planner.active_candidates=[];planner.cfg.adaptive_road=True;planner.drivable_area=observation.area;planner.road_limits_cache.clear()
            transform=bridge.morai_frames.pose(m.header.stamp);heading=float(np.arctan2(transform[1,0],transform[0,0]))
            x,y=transform[:2,3];x+=.942*np.cos(heading)+.049*np.sin(heading);y+=.942*np.sin(heading)-.049*np.cos(heading)
            station=planner.ref.project(x,y,heading)[0];end=station
            for s in np.arange(station,min(planner.ref.length,station+70)+.01,.5):
                point,theta=planner.ref.at(s);bx,by=planner.body_center(*point[:2],theta)
                if not observation.area.footprint_observed(bx,by,theta,4.8,1.9,.5):break
                end=float(s)
            planner.cfg.observed_end_s=end
            result=planner.plan(float(x),float(y),heading,0.,observation.objects+bridge.extra_objects)
            row.update(plan_state=result.state,plan_reason=result.reason,candidate_count=len(result.candidates),offset_m=result.offset)
    except (ValueError,ArithmeticError) as exc:row.update(valid=False,reason=str(exc))
    results.append(row)
    if a.max_clouds and len(results)>=a.max_clouds:break
out=dict(scope='Recorded-input geometry replay with acquired bracketing poses; paths are not executed and live arrival/performance is not verified',
         frames=len(results),valid_frames=sum(r['valid'] for r in results),avoidance_candidate_frames=sum(r.get('candidate_count',0)>0 for r in results),results=results)
Path(a.output).write_text(json.dumps(out,indent=2)+'\n')
print(json.dumps({k:v for k,v in out.items() if k!='results'}))
