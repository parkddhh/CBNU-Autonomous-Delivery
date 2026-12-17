#!/usr/bin/env python3
"""Compare callback arrival gaps and header progression without decoding."""
import argparse
import time
from collections import OrderedDict

import numpy as np
import rclpy
from geometry_msgs.msg import Vector3Stamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image


class ArrivalStats:
    def __init__(self):
        self.count = 0
        self.last = None
        self.last_stamp = None
        self.gaps = []
        self.repeated_stamps = 0
        self.backward_stamps = 0

    def observe(self, now, stamp):
        if self.last is not None:
            self.gaps.append(now - self.last)
            self.repeated_stamps += int(stamp == self.last_stamp)
            self.backward_stamps += int(stamp < self.last_stamp)
        self.last, self.last_stamp = now, stamp
        self.count += 1

    def report(self, name, ended):
        print(f'[{name}] 수신 {self.count}개', flush=True)
        if not self.gaps:
            return
        gaps = np.asarray(self.gaps)
        print(f'  평균 {1 / gaps.mean():.2f} Hz | 간격 p95 {np.percentile(gaps, 95):.3f}s'
              f' | 최대 {gaps.max():.3f}s | 0.5초 초과 {int((gaps > 0.5).sum())}회', flush=True)
        print(f'  마지막 수신 후 {ended - self.last:.3f}s'
              f' | 동일 timestamp {self.repeated_stamps}회'
              f' | 역행 timestamp {self.backward_stamps}회', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--compare-raw-qos', action='store_true',
                        help='Add a Reliable raw receiver to compare with Best Effort')
    args = parser.parse_args()
    rclpy.init()
    node = Node('camera_timing_check')
    stats = {}
    subscriptions = []
    arrivals = {}
    latencies = {}
    profiles = [
        ('/camera/image/compressed', CompressedImage, 'compressed', ReliabilityPolicy.BEST_EFFORT),
        ('/camera/image/raw', Image, 'raw BEST_EFFORT', ReliabilityPolicy.BEST_EFFORT),
        ('/camera/lane/center_error', Vector3Stamped, 'lane error', ReliabilityPolicy.RELIABLE)]
    if args.compare_raw_qos:
        profiles.append(('/camera/image/raw', Image, 'raw RELIABLE', ReliabilityPolicy.RELIABLE))
    for topic, message_type, label, reliability in profiles:
        stats[label] = ArrivalStats()
        arrivals[label] = OrderedDict()

        def callback(message, label=label):
            stamp = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
            now = time.monotonic()
            stats[label].observe(now, stamp)
            arrivals[label][stamp] = now
            if len(arrivals[label]) > 512:
                arrivals[label].popitem(last=False)
            # Compare observer arrival times for matching source frame stamps.
            # This is not publisher execution timing; decoder logs measure that.
            for source in ('compressed', 'raw BEST_EFFORT', 'raw RELIABLE'):
                if source == label or source not in arrivals:
                    continue
                if label == 'compressed' or (label.startswith('raw') and source != 'compressed'):
                    continue
                if stamp in arrivals[source]:
                    key = f'{source} → {label}'
                    latencies.setdefault(key, []).append(now - arrivals[source][stamp])

        subscriptions.append(node.create_subscription(
            message_type, topic, callback, QoSProfile(
                depth=1, reliability=reliability, durability=DurabilityPolicy.VOLATILE)))
    print('20초 동안 원본 → raw → 차선 오차의 수신 간격을 비교합니다.', flush=True)
    print('차량은 P 기어 유지. 카메라·검출기는 계속 실행해주세요.', flush=True)
    deadline = time.monotonic() + 20
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        ended = time.monotonic()
        for label, sample in stats.items():
            sample.report(label, ended)
        for label, samples in latencies.items():
            values = np.asarray(samples) * 1000
            print(f'[{label}] 동일 프레임 {len(samples)}개: '
                  f'관측 도착차 p95 {np.percentile(values, 95):.1f} ms, '
                  f'최대 {values.max():.1f} ms', flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
