#!/usr/bin/env python3
"""Offline geometric hypotheses on recorded data; never marks calibration verified."""
import json,sqlite3,argparse
from pathlib import Path
import numpy as np
import cv2
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_road_ros import matrix,cloud_xyz,SensorRoadBridge,seconds
from sensor_road_geometry import transform_points,fit_ground,FusionConfig,lane_points,fuse_corridor
from cone_road_measurement import measure_cones,measured_edges,camera_candidates

p=argparse.ArgumentParser(description=__doc__);p.add_argument('bag');p.add_argument('--output',required=True);args=p.parse_args()
c=sqlite3.connect('file:'+str(Path(args.bag).resolve())+'?mode=ro',uri=True)
def rows(name):
    t=c.execute('select id,type from topics where name=?',(name,)).fetchone()
    return [(stamp,deserialize_message(data,get_message(t[1]))) for stamp,data in c.execute('select timestamp,data from messages where topic_id=? order by timestamp',(t[0],))]
clouds=rows('/lidar/points');images=rows('/camera/image/compressed');tfs=rows('/tf')
records=[]
for idx in np.linspace(0,len(clouds)-1,min(10,len(clouds)),dtype=int):
    _,cloud=clouds[idx];stamp=seconds(cloud.header.stamp)
    _,image=min(images,key=lambda r:abs(seconds(r[1].header.stamp)-stamp))
    _,tf=min(tfs,key=lambda r:abs(seconds(r[1].transforms[0].header.stamp)-stamp))
    transforms={(t.header.frame_id.strip('/'),t.child_frame_id.strip('/')):matrix(t.transform) for t in tf.transforms}
    record=dict(stamp=stamp,camera_skew_s=abs(seconds(image.header.stamp)-stamp),hypothesis='Recorded base_link->map mount is sensor-local LiDAR extrinsic; not live validated')
    try:
        base_lidar=transforms['base_link','map'];map_base=transforms['map','base_link']
        points=transform_points(cloud_xyz(cloud),base_lidar)
        points=points[(points[:,0]>-5)&(points[:,0]<36)&(abs(points[:,1])<12)]
        cfg=FusionConfig(ground_z=-.3)
        normal,offset=fit_ground(points,cfg)
        record['ground_z_at_base_m']=-offset/normal[2];record['ground_normal']=normal.tolist()
        frame=cv2.imdecode(np.frombuffer(bytes(image.data),dtype=np.uint8),cv2.IMREAD_COLOR)
        record['image_size']=list(frame.shape[:2])
        optical=np.eye(4);optical[:3,:3]=[[0,0,1],[-1,0,0],[0,-1,0]]
        map_optical=map_base@transforms['base_link','Camera-1']@optical
        record['orange_candidates']=len(camera_candidates(frame))
        record['cone_candidates']=measure_cones(frame,points,np.linalg.inv(map_optical)@map_base,np.array([[320.,0,320],[0,320.,240],[0,0,1.]]),np.zeros(5),(normal,offset))
        record['lidar_cross_sections']=[dict(station_m=x,edges_m=measured_edges(points,(normal,offset),x)) for x in (5.,10.,15.,20.)]
        _,_,_,curves=SensorRoadBridge.detect(frame)
        normal_map=map_base[:3,:3]@normal;plane_map=(normal_map,offset-float(normal_map@map_base[:3,3]))
        boundaries=lane_points(curves,frame.shape[0],np.array([[320,0,320],[0,320,240],[0,0,1.]]),np.zeros(5),map_optical,np.linalg.inv(map_base),plane_map)
        area,objects,metrics=fuse_corridor(points,boundaries,map_base,cfg,ground_plane=(normal,offset))
        record['corridor']=metrics;record['obstacles']=len(objects)
    except ValueError as exc:record['failure']=str(exc)
    records.append(record)
result=dict(scope='Offline geometry hypotheses using current recorded TF mount; no drive, no live calibration activation',calibration_verified=False,frames=records)
Path(args.output).write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result,indent=2))
