#!/usr/bin/env python3
"""Verify recorded MORAI trial mount/pose/ground contract without ROS networking."""
import argparse,json,sqlite3,hashlib
from pathlib import Path
import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from morai_sensor_frames import MoraiSensorFrames
from sensor_road_ros import cloud_xyz,seconds
from sensor_road_geometry import fit_ground,FusionConfig,transform_points


def verify(bag,config):
    c=sqlite3.connect('file:'+str(Path(bag).resolve())+'?mode=ro',uri=True)
    def rows(name):
        t=c.execute('select id,type from topics where name=?',(name,)).fetchone()
        return [deserialize_message(r[0],get_message(t[1])) for r in c.execute('select data from messages where topic_id=? order by timestamp',(t[0],))]
    frames=MoraiSensorFrames(config['recorded_profile']);ego=rows('/ego_vehicle_status');tfs=rows('/tf')
    errors=[];heading_errors=[]
    for msg in tfs:
        frames.ingest(msg)
        if frames.error:raise ValueError(frames.error)
        ts=msg.transforms[0].header.stamp;pose=frames.pose(ts)
        e=min(ego,key=lambda m:abs(seconds(m.header.stamp)-seconds(ts)))
        errors.append(float(np.linalg.norm(pose[:3,3]-[e.position.x,e.position.y,e.position.z])))
        yaw=np.degrees(np.arctan2(pose[1,0],pose[0,0]));heading_errors.append(float(abs((yaw-e.heading+180)%360-180)))
    assert len(tfs)>0 and max(errors)<.05 and max(heading_errors)<.1
    cloud_rows=rows('/lidar/points');ground=[]
    for cloud in cloud_rows:
        assert cloud.header.frame_id==config['lidar_wire_frame']
        points=transform_points(cloud_xyz(cloud),frames.base_lidar)
        normal,offset=fit_ground(points,FusionConfig(**config['estimator']))
        ground.append(float(-offset/normal[2]))
    assert ground and max(abs(z-config['estimator']['ground_z']) for z in ground)<.05
    images=rows('/camera/image/compressed');skews=[]
    for cloud in cloud_rows:skews.append(min(abs(seconds(i.header.stamp)-seconds(cloud.header.stamp)) for i in images))
    assert max(skews)<=config['max_skew_s']
    return dict(recorded_profile_verified=True,tf_messages=len(tfs),clouds_ground_checked=len(ground),
        max_pose_error_vs_ego_m=max(errors),max_yaw_error_vs_ego_deg=max(heading_errors),
        ground_z_min_m=min(ground),ground_z_max_m=max(ground),max_nearest_camera_skew_s=max(skews),
        bag_sha256=hashlib.sha256(Path(bag).read_bytes()).hexdigest(),
        limits='Stationary recorded geometry only. Camera intrinsics from saved simulator settings. No real avoidance-drive success claimed.')

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('bag');p.add_argument('--config',default=str(Path(__file__).with_name('sensor_road_trial_config.json')));p.add_argument('--output',required=True);a=p.parse_args()
    report=verify(a.bag,json.loads(Path(a.config).read_text()));Path(a.output).write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
