#!/usr/bin/env python3
"""Experimental short lane-centering trial; pedal mode throughout.

Default: print proposed commands without publishing /ctrl_cmd.
--drive: require fresh lane/status feedback, drive for the selected duration,
then continuously hold the brake until the operator exits.
"""
import argparse
import math
import signal
import time

import rclpy
from geometry_msgs.msg import Vector3Stamped
from morai_ros2_msgs.msg import CtrlCmd, EgoVehicleStatus
from rclpy.node import Node


def proposed_command(error_px, normalized_error, speed_kmh):
    """Positive normalized image error requests a right steering command."""
    steering = 0.0 if abs(error_px) <= 10 else max(-0.12, min(0.12, 0.6 * normalized_error))
    accel = max(0.0, min(0.10, 0.05 * (2.0 - speed_kmh)))
    brake = min(0.3, 0.15 * (speed_kmh - 2.0)) if speed_kmh > 2.0 else 0.0
    return accel, brake, steering


class LaneFollow(Node):
    def __init__(self, drive, duration=5.0):
        super().__init__('morai_lane_follow')
        self.drive = drive
        self.duration = duration
        self.publisher = self.create_publisher(CtrlCmd, '/ctrl_cmd', 1) if drive else None
        self.lane = None
        self.status = None
        self.phase = 'WAIT' if drive else 'PREVIEW'
        self.started = time.monotonic()
        self.good_since = None
        self.drive_started = None
        self.last_log = 0.0
        self.last_steer = 0.0
        self.last_lane_stamp = None
        self.last_status_stamp = None
        self.lane_subscription = self.create_subscription(
            Vector3Stamped, '/camera/lane/center_error', self.on_lane, 5)
        self.status_subscription = self.create_subscription(
            EgoVehicleStatus, '/ego_vehicle_status', self.on_status, 5)
        self.timer = self.create_timer(0.05, self.tick)

    def on_lane(self, msg):
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if stamp == self.last_lane_stamp:
            return
        self.last_lane_stamp = stamp
        self.lane = (time.monotonic(), msg.vector.x, msg.vector.y, msg.vector.z)

    def on_status(self, msg):
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if stamp == self.last_status_stamp:
            return
        self.last_status_stamp = stamp
        speed = math.hypot(msg.velocity.x, msg.velocity.y) * 3.6
        self.status = (time.monotonic(), speed, msg.brake)

    def invalid_reason(self, now):
        if self.lane is None or now - self.lane[0] > 0.5:
            return '차선 수신 없음/지연'
        if not all(math.isfinite(v) for v in self.lane[1:]):
            return '좌우 차선 검출 실패'
        if abs(self.lane[2]) > 0.35 or self.lane[3] < 50:
            return '차선 오차/폭이 시험 범위를 벗어남'
        if self.status is None or now - self.status[0] > 0.5:
            return '차량 상태 수신 없음/지연'
        if not all(math.isfinite(v) for v in self.status[1:]):
            return '차량 상태 값 오류'
        if self.status[1] >= 3.0:
            return '속도 3 km/h 제한 도달'
        if self.drive:
            if self.count_publishers('/ctrl_cmd') != 1:
                return '다른 차량 제어 Publisher 발견'
            if self.publisher.get_subscription_count() == 0:
                return 'MORAI 제어 Subscriber 없음'
            if self.count_publishers('/camera/lane/center_error') != 1:
                return '차선 오차 Publisher 개수 오류'
        return None

    def stop(self, reason):
        if self.phase != 'BRAKE':
            print(f'BRAKE HOLD: {reason}', flush=True)
        self.phase = 'BRAKE'
        self.last_steer = 0.0

    def tick(self):
        now = time.monotonic()
        reason = self.invalid_reason(now)
        accel, brake, steer = 0.0, 1.0, 0.0
        if self.phase == 'WAIT':
            if reason is None and self.status[1] < 0.2 and self.status[2] >= 0.9:
                if self.good_since is None:
                    self.good_since = now
                if now - self.good_since >= 1.0:
                    self.phase = 'DRIVE'
                    self.drive_started = now
                    print(f'DRIVE: 최대 {self.duration:g}초, 목표 2 km/h, 조향 제한 ±0.12', flush=True)
            else:
                self.good_since = None
            if now - self.started > 10 and self.phase == 'WAIT':
                self.stop('시작 조건 미충족; 전진하지 않음')
        if self.phase == 'DRIVE':
            if reason:
                self.stop(reason)
            elif now - self.drive_started >= self.duration:
                self.stop(f'{self.duration:g}초 시험 종료')
            else:
                accel, brake, steer = proposed_command(self.lane[1], self.lane[2], self.status[1])
                steer = max(self.last_steer - 0.01, min(self.last_steer + 0.01, steer))
                self.last_steer = steer
        elif self.phase == 'PREVIEW' and reason is None:
            accel, brake, steer = proposed_command(self.lane[1], self.lane[2], self.status[1])
        if self.publisher is not None:
            msg = CtrlCmd()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.longl_cmd_type = 1
            msg.accel, msg.brake, msg.front_steer = float(accel), float(brake), float(steer)
            self.publisher.publish(msg)
        if now - self.last_log >= 1:
            speed = f'{self.status[1]:.3f}' if self.status else '?'
            actual_brake = f'{self.status[2]:.2f}' if self.status else '?'
            print(f'{self.phase} | speed={speed} km/h | actual brake={actual_brake}'
                  f' | cmd accel={accel:.2f} brake={brake:.2f} steer={steer:+.3f}'
                  f' | {reason or "feedback OK"}', flush=True)
            self.last_log = now


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--drive', action='store_true', help='Publish vehicle commands for a short trial')
    parser.add_argument('--seconds', type=float, default=5.0,
                        help='Maximum driving duration in seconds (default: 5, max: 60)')
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or not 0 < args.seconds <= 60:
        parser.error('--seconds must be greater than 0 and at most 60')
    rclpy.init()
    node = LaneFollow(args.drive, args.seconds)
    exit_requested = False

    def interrupt(signum, frame):
        nonlocal exit_requested
        if args.drive and node.phase != 'BRAKE':
            node.stop('Ctrl+C: 브레이크로 전환. 정지 확인 후 Ctrl+C를 다시 누르세요.')
        else:
            exit_requested = True

    signal.signal(signal.SIGINT, interrupt)
    print(f'차량 제어 활성: 최대 {args.seconds:g}초 시험' if args.drive
          else 'PREVIEW: 차량 명령을 발행하지 않습니다.', flush=True)
    try:
        while rclpy.ok() and not exit_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        if args.drive and rclpy.ok():
            node.stop('종료')
            for _ in range(10):
                node.tick()
                rclpy.spin_once(node, timeout_sec=0.05)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
