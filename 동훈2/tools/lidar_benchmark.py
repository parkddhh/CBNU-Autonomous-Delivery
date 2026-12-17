"""Read-only Humble telemetry. Run after sourcing morai_ws/install/setup.bash."""
import argparse
from collections import defaultdict
import json
import time

import numpy as np
import psutil
import rclpy
from morai_ros2_msgs.msg import EgoVehicleStatus, CtrlCmd
from nav_msgs.msg import Path
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.qos_event import SubscriptionEventCallbacks
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


def udp():
    with open('/proc/net/snmp') as f:
        keys, values = [line.split()[1:] for line in f if line.startswith('Udp:')]
    return dict(zip(keys, map(int, values)))


def stats(values):
    a = np.asarray(values)
    if not a.size:
        return None
    return [round(float(v), 3) for v in (a.min(), a.mean(), np.percentile(a, 95), a.max())]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=30)
    parser.add_argument('--depth', type=int, default=1)
    parser.add_argument('--no-cloud', action='store_true')
    parser.add_argument('--display', action='store_true', help='Measure relayed points instead of raw')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('porter_benchmark')
    qos = QoSProfile(depth=args.depth, reliability=ReliabilityPolicy.BEST_EFFORT)
    samples = defaultdict(list)
    lost = defaultdict(int)
    sizes, poses, stamps, cpu, ram = [], [], [], [], []
    state = {}

    def watch(topic, kind):
        def record(m):
            if time.monotonic() < start:
                return
            samples[topic].append(time.monotonic())
            if kind == PointCloud2:
                sizes.append(len(m.data))
                stamps.append(m.header.stamp.sec + m.header.stamp.nanosec / 1e9)
            elif kind == EgoVehicleStatus:
                poses.append([m.position.x, m.position.y, m.position.z, m.heading])
            elif kind == String:
                state[topic] = m.data[:130]
            elif kind == Path:
                state[topic] = len(m.poses)

        def dropped(event):
            if time.monotonic() >= start:
                lost[topic] += event.total_count_change

        node.create_subscription(kind, topic, record, qos,
            event_callbacks=SubscriptionEventCallbacks(message_lost=dropped))

    if not args.no_cloud:
        watch('/porter2/lidar/points' if args.display else '/lidar/points', PointCloud2)
    for topic, kind in [('/ego_vehicle_status', EgoVehicleStatus), ('/ctrl_cmd', CtrlCmd),
                        ('/global_path', Path), ('/local_path', Path),
                        ('/lattice/status', String), ('/goal_drive/status', String),
                        ('/porter2/lidar/tf', TFMessage)]:
        watch(topic, kind)
    start = time.monotonic() + 2
    while time.monotonic() < start:
        rclpy.spin_once(node, timeout_sec=.05)
    before = udp()
    psutil.cpu_percent()
    tick = start
    while time.monotonic() < start + args.seconds:
        rclpy.spin_once(node, timeout_sec=.05)
        if time.monotonic() >= tick + 1:
            cpu.append(psutil.cpu_percent())
            ram.append((psutil.virtual_memory().total - psutil.virtual_memory().available)/2**30)
            tick += 1
    print(json.dumps(dict(seconds=args.seconds, depth=args.depth, nodes=node.get_node_names(),
        order='min mean p95 max', cpu_pct=stats(cpu), ram_used_GiB=stats(ram),
        udp_delta={k:v-before[k] for k,v in udp().items()}, lost=lost,
        cloud_bytes=stats(sizes), stamp_ms=stats(np.diff(stamps)*1000),
        ego_range_xyzh=np.ptp(poses,axis=0).round(3).tolist() if poses else [],
        last=state, topics={t:dict(n=len(a), hz=round((len(a)-1)/(a[-1]-a[0]),3) if len(a)>1 else None,
        interval_ms=stats(np.diff(a)*1000)) for t,a in samples.items()}), ensure_ascii=False))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
