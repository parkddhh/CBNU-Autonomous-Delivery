"""Single passive capture. Only subscribe to MORAI point cloud, object list and TF."""
import json,time,tempfile,sys
from pathlib import Path
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from morai_ros2_msgs.msg import ObjectStatusList
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage
root=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(root/'tools'))
from morai_sensor_frames import transform_matrix

def stamp(m):
    return m.header.stamp.sec*10**9+m.header.stamp.nanosec

def main():
    out=Path(tempfile.mkdtemp(dir=root/'validation',prefix='people.'))
    print(out,flush=True)
    rclpy.init()
    n=rclpy.create_node('porter_training_observer',enable_rosout=False,start_parameter_services=False)
    truth=[];poses=[];scans=[];everyone=set()
    def objects(m):
        labels=[]
        for key,group in [('pedestrian',m.pedestrian_list),('vehicle',m.npc_list),('other',m.obstacle_list)]:
            for o in group:
                everyone.add((key,o.name,o.type))
                labels.append([key,o.name,o.unique_id,o.position.x,o.position.y,o.position.z,
                               o.size.x,o.size.y,o.size.z,o.heading])
        truth.append([stamp(m),time.time_ns(),m.num_of_pedestrian,labels])
    def pose(m):
        pairs={(e.header.frame_id.strip('/'),e.child_frame_id.strip('/')):e for e in m.transforms}
        if ('map','base_link') in pairs and ('base_link','map') in pairs:
            b,l=pairs['map','base_link'],pairs['base_link','map']
            if stamp(b)==stamp(l):
                poses.append([stamp(b),transform_matrix(b.transform).tolist(),transform_matrix(l.transform).tolist()])
    def cloud(m):
        if m.point_step!=16 or m.is_bigendian or [f.name for f in m.fields[:3]]!=['x','y','z']:return
        t=stamp(m)
        if t<=0:return
        scans.append(t)
        (out/f'{t}.bin').write_bytes(bytes(m.data))
    n.create_subscription(ObjectStatusList,'/object_status',objects,qos)
    n.create_subscription(TFMessage,'/tf',pose,qos)
    n.create_subscription(PointCloud2,'/lidar/points',cloud,qos)
    end=time.monotonic()+29.8
    try:
        while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
    finally:
        n.destroy_node();rclpy.shutdown()
        (out/'sync.json').write_text(json.dumps(dict(poses=poses,truth=truth,scans=scans)))
        print(len(scans),'clouds',len(poses),'TF',len(truth),'truth',max((r[2] for r in truth),default=0),'pedestrians',sorted(everyone)[:20])
if __name__=='__main__':main()
