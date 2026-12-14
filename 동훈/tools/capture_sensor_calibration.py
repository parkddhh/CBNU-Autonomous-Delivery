#!/usr/bin/env python3
"""Bounded sensor capture without ros2 CLI keyboard or timeout signal handling."""
import argparse
import collections
import datetime
import json
import math
from pathlib import Path
import time

TOPICS={'/tf','/tf_static','/camera/image/compressed','/camera/image/compressed/info',
        '/camera/camera_info','/lidar/points','/gps','/gps/map_pose','/ego_vehicle_status',
        '/lattice/debug','/sensor_road/cones','/object_status','/collision_data','/global_path','/lattice/status','/sensor_road/status','/ctrl_cmd'}
REQUIRED={'/tf','/camera/image/compressed','/lidar/points'}


def collect(node,writer,duration,spin,resolve,metadata,qos,clock=time.monotonic):
    """Use wall time so paused simulator/ROS clock cannot prevent termination."""
    if not math.isfinite(duration) or not 0<duration<=120:raise ValueError('duration must be in (0,120]')
    counts=collections.Counter();subscriptions={};start=clock();next_scan=start
    while clock()-start<duration:
        if clock()>=next_scan:
            for name,types in node.get_topic_names_and_types():
                if name not in TOPICS or name in subscriptions or len(types)!=1:continue
                cls=resolve(types[0])
                writer.create_topic(metadata(name=name,type=types[0],serialization_format='cdr'))
                def receive(data,topic=name):
                    writer.write(topic,data,node.get_clock().now().nanoseconds)
                    counts[topic]+=1
                subscriptions[name]=node.create_subscription(cls,name,receive,qos(name),raw=True)
            next_scan=clock()+.25
        spin(node,timeout_sec=min(.1,max(0.,duration-(clock()-start))))
    return dict(counts)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds',type=float,default=15.)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    if not math.isfinite(args.seconds) or not 0<args.seconds<=120:parser.error('--seconds must be in (0,120]')
    output=args.output or Path('/home/a/morai_ws/recordings')/datetime.datetime.now().strftime('sensor_calibration_%Y%m%d_%H%M%S_%f')
    if output.exists():parser.error('Output already exists; refusing to replace a recording')
    output.parent.mkdir(parents=True,exist_ok=True)
    import rclpy
    import rosbag2_py
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
    from rosidl_runtime_py.utilities import get_message
    from audit_sensor_bag import audit
    writer=None;node=None;counts={};error=None
    try:
        rclpy.init()
        node=rclpy.create_node('sensor_calibration_capture')
        writer=rosbag2_py.SequentialWriter()
        writer.open(rosbag2_py.StorageOptions(uri=str(output),storage_id='sqlite3'),
                    rosbag2_py.ConverterOptions('cdr','cdr'))
        def qos(name):
            return QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL if name=='/tf_static' else DurabilityPolicy.VOLATILE)
        print(f'Recording {args.seconds:g} seconds to {output}',flush=True)
        counts=collect(node,writer,args.seconds,rclpy.spin_once,get_message,rosbag2_py.TopicMetadata,qos)
    except (Exception,KeyboardInterrupt) as exc:
        error=f'{type(exc).__name__}: {exc}'
    finally:
        if node is not None:node.destroy_node()
        # Humble SequentialWriter flushes and writes metadata on destruction.
        writer=None
        if rclpy.ok():rclpy.shutdown()
    missing=sorted(REQUIRED-set(k for k,v in counts.items() if v))
    report=dict(counts=counts,missing_required_topics=missing,error=error,
                capture_complete=not missing and error is None,driving_test_performed=False)
    output.mkdir(parents=True,exist_ok=True)
    (output/'capture_result.json').write_text(json.dumps(report,indent=2)+'\n')
    bags=sorted(output.glob('*.db3'))
    (output/'sensor_tf_audit.json').write_text(json.dumps(dict(bags=[audit(b) for b in bags]),indent=2)+'\n')
    print(json.dumps(report,indent=2),flush=True)
    print('Saved '+str(output),flush=True)
    if missing or error:
        print('Capture FAILED: required sensor data missing or recorder error; not a driving validation.',flush=True)
        return 2
    print('Capture complete. TF/calibration faults are listed in sensor_tf_audit.json; calibration is not enabled.',flush=True)
    return 0


if __name__=='__main__':raise SystemExit(main())
