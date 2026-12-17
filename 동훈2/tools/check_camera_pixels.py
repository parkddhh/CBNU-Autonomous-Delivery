#!/usr/bin/env python3
"""Inspect one raw camera frame without opening a window."""
import time

import rclpy
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def main():
    rclpy.init()
    node = rclpy.create_node('camera_pixel_check')
    received = False
    bridge = CvBridge()

    def callback(msg):
        nonlocal received
        received = True
        try:
            pixels = bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            print(f'크기: {msg.width}x{msg.height}, encoding: {msg.encoding}', flush=True)
            print(f'픽셀 최소: {pixels.min()}, 최대: {pixels.max()}, 평균: {pixels.mean():.2f}', flush=True)
            print(f'0이 아닌 채널 비율: {(pixels != 0).mean() * 100:.2f}%', flush=True)
        except Exception as error:
            print(f'이미지 검사 실패: {error}', flush=True)

    subscription = node.create_subscription(
        Image, '/camera/image/raw', callback, qos_profile_sensor_data)
    print('/camera/image/raw에서 최대 10초 동안 기다립니다.', flush=True)
    deadline = time.monotonic() + 10
    try:
        while not received and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.5)
        if not received:
            print('수신 없음: 변환기가 실행 중인지 확인해주세요.', flush=True)
    except KeyboardInterrupt:
        print('검사를 중단했습니다.', flush=True)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
