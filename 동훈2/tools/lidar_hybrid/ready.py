"""Passive readiness checks for this profile. Never publishes ROS messages."""
from collections import deque
import argparse
import json
import math
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from morai_ros2_msgs.msg import EgoVehicleStatus, ObjectStatusList
from std_msgs.msg import String
from yield_only import PROFILE

DETECTIONS = "/porter2/lidar/detections"
OBJECTS = "/porter2/lidar/objects"
BUNDLE = "/delivery/lattice_bundle"


def names(node, topic):
    return [endpoint.node_name for endpoint in node.get_publishers_info_by_topic(topic)]


def window_problem(objects, bundles, ego, now, lattice_stop, yield_only=False, max_kmh=5):
    if len(objects) != 25 or now - objects[-1][0] >= .2:
        return f"최신 점유 메시지가 부족합니다 ({len(objects)}/25)."
    if any(not 0 <= v[2] < .18 or v[3] != "map" for v in objects) or any(
        not 0 < b[1]-a[1] < 200_000_000 or not 0 < b[0]-a[0] < .2
        for a, b in zip(objects, list(objects)[1:])
    ):
        return "점유 입력이 정지 상태이거나 불연속입니다. objects.jsonl을 확인하세요."
    if len(bundles) != 10 or now - bundles[-1][0] >= .2:
        return "최신 Lattice 경로가 부족합니다."
    if any(not 0 < b[0]-a[0] < .2 for a, b in zip(bundles, list(bundles)[1:])):
        return "Lattice 경로 갱신이 불연속입니다."
    for _, plan in bundles:
        if yield_only and (not isinstance(plan, dict) or plan.get("encounter") != PROFILE):
            return "보행자·차량 정지 모드(yield-preview)의 최신 Lattice 경로를 확인하세요."
        if yield_only and plan.get("cruise_kmh", 5) != max_kmh:
            mode = "view-start" if max_kmh == 5 else f"view-start{max_kmh}"
            return f"Lattice 속도 모드가 다릅니다. {max_kmh} km/h 미리보기({mode})를 확인하세요."
        if (not isinstance(plan, dict) or plan.get("stop") is not False or not plan.get("points")
                or not isinstance(plan.get("speed"), (float, int)) or not 0 < plan["speed"] <= max_kmh/3.6+.001):
            return "Lattice 연속 준비 조건 미충족. " + (lattice_stop or "현재 경로 또는 속도 상태를 확인하세요.")
    if len(ego) != 25 or now - ego[-1][0] >= .2 or any(
        not (math.hypot(v.velocity.x, v.velocity.y) < .15 and v.brake >= .8) for _, v in ego
    ):
        return "차량 정차 및 브레이크 유지 상태를 확인하세요."
    return None


def graph_problem(node):
    if names(node, "/ctrl_cmd"):
        return "기존 /ctrl_cmd 발행자를 먼저 종료하세요."
    problems = []
    for topic, expected in ((DETECTIONS, "porter_hybrid_lidar"),
                            (OBJECTS, "porter_lidar_adapter"),
                            (BUNDLE, "morai_left_lattice")):
        publishers = names(node, topic)
        if publishers != [expected]:
            actual = ", ".join(sorted(publishers)) or "없음"
            problems.append(f"{topic} 발행자 {actual} (필요: {expected} 1개)")
    for topic, expected in ((DETECTIONS, "porter_lidar_adapter"), (OBJECTS, "morai_left_lattice")):
        count = sum(e.node_name == expected for e in node.get_subscriptions_info_by_topic(topic))
        if count != 1:
            problems.append(f"{topic}의 {expected} 구독 {count}개 (필요: 1개)")
    if problems:
        return ("혼합 LiDAR 연결 오류\n" + "\n".join(problems)
                + "\nLiDAR 실행기를 하나만 열고 yield-preview --view 상태를 확인하세요.")
    return None


def inspect(node, preview=False, timeout=4., yield_only=False, max_kmh=5):
    if preview:
        until = time.monotonic() + 1.5
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.05)
        if names(node, "/ctrl_cmd"):
            raise RuntimeError("기존 /ctrl_cmd 발행자를 먼저 종료하세요.")
        if any(names(node, topic) for topic in (DETECTIONS, OBJECTS, BUNDLE)):
            raise RuntimeError("기존 LiDAR 또는 Lattice 모드를 먼저 종료하세요.")
        return

    objects, bundles, ego = (deque(maxlen=n) for n in (25, 10, 25))
    last_stop = None

    def object_sample(message):
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        age = (node.get_clock().now().nanoseconds - stamp) * 1e-9
        objects.append((time.monotonic(), stamp, age, message.header.frame_id))

    def bundle_sample(message):
        try:
            bundle = json.loads(message.data)
        except (ValueError, TypeError):
            bundle = None
        bundles.append((time.monotonic(), bundle))

    def state_sample(message):
        nonlocal last_stop
        if message.data.startswith("STOP:"):
            last_stop = message.data

    node.create_subscription(ObjectStatusList, OBJECTS, object_sample, qos_profile_sensor_data)
    node.create_subscription(String, BUNDLE, bundle_sample, qos_profile_sensor_data)
    node.create_subscription(String, "/lattice/status", state_sample, qos_profile_sensor_data)
    node.create_subscription(EgoVehicleStatus, "/ego_vehicle_status",
                             lambda msg: ego.append((time.monotonic(), msg)), qos_profile_sensor_data)
    until = time.monotonic() + timeout
    while time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=.05)
        if window_problem(objects, bundles, ego, time.monotonic(), last_stop, yield_only, max_kmh) is None:
            problem = graph_problem(node)
            if problem is None:
                return
    raise RuntimeError(graph_problem(node)
                       or window_problem(objects, bundles, ego, time.monotonic(), last_stop, yield_only, max_kmh)
                       or "준비 신호가 검사 종료 시점에 바뀌었습니다.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--preview", action="store_true")
    mode.add_argument("--start", action="store_true")
    parser.add_argument("--yield", action="store_true", dest="yield_only")
    parser.add_argument("--max-kmh", type=int, choices=(5, 10, 20), default=5)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("porter_hybrid_check")
    try:
        inspect(node, preview=args.preview, timeout=15. if args.start else 4., yield_only=args.yield_only,
                max_kmh=args.max_kmh)
        if not args.preview:
            print("LiDAR 점유, Lattice 경로, 차량 정차 및 제동 확인 완료")
    except RuntimeError as exc:
        raise SystemExit(str(exc)) from exc
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
