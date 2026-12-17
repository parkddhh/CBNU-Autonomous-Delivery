#!/usr/bin/env python3
"""Record lane overlay and vehicle telemetry; publishes no vehicle commands."""
import argparse
from datetime import datetime
import math
from pathlib import Path
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from morai_ros2_msgs.msg import EgoVehicleStatus
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class DemoRecorder(Node):
    def __init__(self, duration):
        super().__init__('morai_demo_recorder')
        self.duration = duration
        self.bridge = CvBridge()
        self.frame = None
        self.frame_received = None
        self.telemetry = None
        self.writer = None
        self.path = None
        self.started = None
        self.frames = 0
        self.done = False
        self.last_size = None
        self.image_subscription = self.create_subscription(
            Image, '/camera/lane/overlay', self.on_image, qos_profile_sensor_data)
        self.status_subscription = self.create_subscription(
            EgoVehicleStatus, '/ego_vehicle_status', self.on_status, 5)
        self.timer = self.create_timer(1 / 8, self.write_frame)

    def on_status(self, msg):
        self.telemetry = (time.monotonic(), math.hypot(msg.velocity.x, msg.velocity.y) * 3.6,
                          msg.brake, msg.front_steer_angle)

    def on_image(self, msg):
        try:
            self.frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self.frame_received = time.monotonic()
        except Exception as error:
            self.get_logger().error(f'Image conversion failed: {error}')

    def write_frame(self):
        if self.frame is None or self.done:
            return
        now = time.monotonic()
        if self.writer is None:
            directory = Path(__file__).resolve().parent.parent / 'recordings'
            directory.mkdir(exist_ok=True)
            self.path = directory / (datetime.now().strftime('morai_demo_%Y%m%d_%H%M%S_%f') + '.avi')
            height, width = self.frame.shape[:2]
            self.last_size = (width, height)
            self.writer = cv2.VideoWriter(str(self.path), cv2.VideoWriter_fourcc(*'MJPG'),
                                          8.0, self.last_size)
            if not self.writer.isOpened():
                raise RuntimeError(f'Video writer failed: {self.path}')
            self.started = now
            print(f'RECORDING: {self.path}', flush=True)
            print(f'{self.duration:g}초 녹화 시작. 지금 추종 시험을 실행하세요.', flush=True)
        if now - self.started >= self.duration:
            self.done = True
            return
        frame = self.frame.copy()
        if (frame.shape[1], frame.shape[0]) != self.last_size:
            frame = cv2.resize(frame, self.last_size)
        height, width = frame.shape[:2]
        cv2.rectangle(frame, (0, height - 68), (width, height), (20, 20, 20), -1)
        image_age = now - self.frame_received
        label = f'DEMO {now - self.started:.1f}s | ' + ('IMAGE STALE' if image_age > 0.5 else 'camera OK')
        cv2.putText(frame, label, (10, height - 43), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (255, 255, 255), 1)
        if self.telemetry is not None and now - self.telemetry[0] < 0.5:
            _, speed, brake, steer = self.telemetry
            status = f'Speed {speed:.2f} km/h | Brake {brake:.2f} | Steer {steer:+.2f} deg'
        else:
            status = 'Vehicle status unavailable / stale'
        cv2.putText(frame, status, (10, height - 18), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (255, 255, 255), 1)
        self.writer.write(frame)
        self.frames += 1

    def close(self):
        if self.writer is not None:
            self.writer.release()
            print(f'SAVED: {self.path} ({self.frames} frames, {self.frames / 8:.1f}s)', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=15)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error('--seconds must be positive and finite')
    rclpy.init()
    node = DemoRecorder(args.seconds)
    waiting_since = time.monotonic()
    print('차선 영상 대기 중 (최대 10초)...', flush=True)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.started is None and time.monotonic() - waiting_since > 10:
                print('수신 없음: 카메라와 차선 검출 노드를 확인하세요.', flush=True)
                break
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
