#!/usr/bin/env python3
"""Read recorded sensor/TF evidence without ROS networking; never enables driving."""
import argparse
import collections
import json
import sqlite3
from pathlib import Path
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def audit(path):
    connection=sqlite3.connect('file:'+str(Path(path).resolve())+'?mode=ro',uri=True)
    selected={'/tf','/tf_static','/camera/image/compressed','/camera/image/compressed/info','/camera/camera_info','/lidar/points'}
    topics={row[0]:(row[1],get_message(row[2])) for row in connection.execute('select id,name,type from topics') if row[1] in selected}
    counts=collections.Counter();frames=collections.defaultdict(collections.Counter)
    edges=collections.Counter();invalid_info=0;zero_stamps=collections.Counter();info=[]
    for topic_id,data in connection.execute('select topic_id,data from messages order by timestamp'):
        if topic_id not in topics:continue
        name,cls=topics[topic_id];m=deserialize_message(data,cls);counts[name]+=1
        if name in ('/tf','/tf_static'):
            for t in m.transforms:edges[(t.header.frame_id,t.child_frame_id)]+=1
        else:
            frames[name][m.header.frame_id]+=1
            if not m.header.stamp.sec and not m.header.stamp.nanosec:zero_stamps[name]+=1
            if name.endswith('/info') or name.endswith('camera_info'):
                valid=m.width>0 and m.height>0 and m.k[0]>0 and m.k[4]>0 and m.k[8]==1
                invalid_info+=not valid
                if not info:info.append(dict(width=m.width,height=m.height,K=list(m.k),D=list(m.d),valid=bool(valid)))
    connection.close()
    graph=collections.defaultdict(set)
    for parent,child in edges:graph[parent.lstrip('/')].add(child.lstrip('/'))
    cycles=[]
    def visit(node,chain):
        if node in chain:
            cycle=chain[chain.index(node):]+[node]
            if cycle not in cycles:cycles.append(cycle)
            return
        for child in sorted(graph[node]):visit(child,chain+[node])
    for node in list(graph):visit(node,[])
    faults=[]
    for required in ('/tf','/camera/image/compressed','/lidar/points'):
        if not counts[required]:faults.append('No recorded messages: '+required)
    if cycles:faults.append('TF graph contains a cycle: sensor frame collides with world frame')
    if invalid_info:faults.append('CameraInfo has invalid calibration; verified config or valid CameraInfo required')
    if any(f.lstrip('/')=='map' for f in frames['/lidar/points']):faults.append('LiDAR uses world frame name; XYZ semantics must be established before using TF')
    if not any('optical' in child for _,child in edges):faults.append('No camera optical frame recorded')
    return dict(bag=str(path),counts=dict(counts),frames={k:dict(v) for k,v in frames.items()},
                zero_stamps=dict(zero_stamps),camera_info=info,invalid_camera_info_count=invalid_info,
                tf_edges=[dict(parent=p,child=c,count=n) for (p,c),n in sorted(edges.items())],cycles=cycles,
                faults=faults,calibration_verified=False,scope='Recorded evidence only; no live cone avoidance drive performed')


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('bag');p.add_argument('--output',required=True);a=p.parse_args()
    path=Path(a.bag);bags=sorted(path.glob('*.db3')) if path.is_dir() else [path]
    if not bags: p.error('No SQLite bag files found; capture did not produce sensor data')
    result=dict(bags=[audit(b) for b in bags]);Path(a.output).write_text(json.dumps(result,indent=2)+'\n')
    for report in result['bags']:
        print(report['bag'])
        for fault in report['faults']:print('  '+fault)
    print('Saved '+a.output)


if __name__=='__main__':main()
