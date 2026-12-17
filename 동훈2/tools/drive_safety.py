"""MORAI steering units and command/vehicle feedback checks; no ROS dependency."""
from collections import deque
import math
import hashlib
from pathlib import Path


def planner_fingerprint():
    root=Path(__file__).resolve().parent
    return hashlib.sha256(b''.join((root/name).read_bytes() for name in
                                   ('maneuver_control.py','maneuver_request.py','maneuver_geometry.py','left_lattice.py','encounter.py','morai_left_lattice.py','map_speed_zones.py','front_axle_turn_gate.py','cone_road_measurement.py','sensor_road_geometry.py',
                                    'sensor_road_ros.py','camera_road_model.py','camera_lane_corridor.py','camera_lane_trial_config.json','sensor_pair_buffer.py','road_observation_history.py','lattice_debug_view.py','background_perception.py','morai_sensor_frames.py','sensor_entry_gate.py','sensor_road_trial_config.json','sensor_road_config.json','curve_lane_detector.py'))).hexdigest()


def normalized_steering(angle_rad,sign,max_angle_deg):
    if not all(math.isfinite(v) for v in (angle_rad,sign,max_angle_deg)) or max_angle_deg<=0:
        raise ValueError('Invalid steering conversion parameters')
    return max(-1.,min(1.,sign*angle_rad/math.radians(max_angle_deg)))


class FeedbackGuard:
    """Require a sustained brake acknowledgement; latch conflicting actual inputs.

    Pedal feedback does not prove the control mode on its own. If an EventCmd
    service is available, its response must also be checked by the ROS wrapper.
    """
    def __init__(self, *, overspeed_stop_mps=None, overspeed_stop_exclusive=False):
        self.overspeed_stop_mps=overspeed_stop_mps
        self.overspeed_stop_exclusive=overspeed_stop_exclusive
        self.reset()

    def reset(self):
        self.commands=deque()
        self.verified=False
        self.good_since=None
        self.bad_since=None
        self.fault=None
        self.startup_fault=False
        self.last_observation=None
        self.stalled_since=None

    def sent(self,now,accel,brake):
        self.commands.append((now,accel,brake))
        while self.commands and self.commands[0][0]<now-2.:
            self.commands.popleft()

    def observe(self,now,accel,brake,speed):
        if self.fault is not None and not self.startup_fault:
            return
        if not all(math.isfinite(v) for v in (now,accel,brake,speed)):
            self.fault='Invalid vehicle pedal/speed feedback'
            return
        threshold=self.overspeed_stop_mps
        if threshold is not None and (speed>threshold or (speed==threshold and not self.overspeed_stop_exclusive)):
            self.startup_fault=False
            relation='exceeded' if self.overspeed_stop_exclusive else 'reached'
            self.fault=(f'OVERSPEED: actual {speed*3.6:.1f} km/h {relation} the '
                        f'{threshold*3.6:g} km/h brake threshold; check MORAI brake feedback and restart')
            return
        if self.last_observation is not None and now-self.last_observation>.5:
            self.stalled_since=None
        self.last_observation=now
        # MORAI pedal feedback can trail a throttle/brake transition. Compare
        # paired commands over a bounded response window, not independent ranges
        # from only the most recent commands. Persistent loss still latches.
        history=[c for c in self.commands if now-1.<=c[0]<=now-.15]
        if len(history)<2:
            return
        ax=[c[1] for c in history];bx=[c[2] for c in history]
        brake_test=min(bx)>=.9 and max(ax)<=.01
        matched_brake=brake_test and brake>=.8 and accel<=.05 and speed<.15
        if not self.verified:
            if matched_brake:
                if self.good_since is None:self.good_since=now
                if now-self.good_since>=.4:
                    self.verified=True
                    if self.startup_fault:
                        self.fault=None;self.startup_fault=False;self.bad_since=None
            else:
                self.good_since=None
        mismatch=not any(abs(accel-a)<=.15 and abs(brake-b)<=.2
                         for _,a,b in history)
        if mismatch:
            if self.bad_since is None:self.bad_since=now
            if now-self.bad_since>=1.:
                self.startup_fault=not self.verified and brake_test and accel<=.05
                self.fault=(f'Command not applied: sent accel={min(ax):.2f}..{max(ax):.2f}, '
                            f'brake={min(bx):.2f}..{max(bx):.2f}; actual accel={accel:.3f}, '
                            f'brake={brake:.3f}. Check ExternalCtrl/ROS2 connection and other inputs; restart after fixing')
        else:
            self.bad_since=None
        # Pedals can match perfectly while the car is stuck on a kerb. Do not
        # keep pushing indefinitely, or clear this fault on destination changes.
        if self.verified and min(ax)>=.15 and max(bx)<=.05 and speed<.1:
            if self.stalled_since is None:self.stalled_since=now
            if now-self.stalled_since>=3.:
                self.fault=('STALLED: throttle applied but vehicle stationary for 3 seconds; '
                            'brake hold. Inspect kerb/collision/gear/pause; reset vehicle before restarting control')
        else:
            self.stalled_since=None


class RollbackGuard:
    """지도 위치의 취득시각별 이동량으로 후방 이동을 판단한다. 속도 벡터 frame을 가정하지 않는다."""
    def __init__(self):
        self.poses=deque()
        self.fault=False
        self.forward_mps=None
        self.brake_pose=None

    def observe(self,stamp,x,y,yaw,allow_rollback=False,*,stationary_brake=False):
        if self.fault:return
        if not all(math.isfinite(v) for v in (stamp,x,y,yaw)):
            self.poses.clear();self.forward_mps=None;self.brake_pose=None;return
        if self.poses:
            last=self.poses[-1]
            dt=stamp-last[0]
            if dt==0:return  # 같은 취득시각 메시지를 새 이동으로 중복 계산하지 않는다.
            if dt<0 or dt>.5 or math.hypot(x-last[1],y-last[2])>max(2.,15.*dt):
                # 시간 재설정/i 초기화/큰 취득 공백은 실제 후진 증거가 아니다.
                self.poses.clear();self.forward_mps=None;self.brake_pose=None
        if stationary_brake:
            if self.brake_pose is None:
                self.brake_pose=(x,y,yaw)
            bx,by,heading=self.brake_pose
            displacement=(x-bx)*math.cos(heading)+(y-by)*math.sin(heading)
            if displacement>0.:
                self.brake_pose=(x,y,yaw)
            elif not allow_rollback and displacement<=-.12:
                self.fault=True
        elif self.brake_pose is not None:
            self.brake_pose=None
            self.poses.clear();self.forward_mps=None
        self.poses.append((stamp,x,y,yaw))
        while self.poses and stamp-self.poses[0][0]>.6:self.poses.popleft()
        prior=next((p for p in reversed(self.poses) if .25<=stamp-p[0]<=.5),None)
        if prior is None:return
        dt=stamp-prior[0]
        # ±180도 경계를 포함해 두 자세 사이의 중간 방향으로 투영한다.
        delta=math.atan2(math.sin(yaw-prior[3]),math.cos(yaw-prior[3]))
        middle=prior[3]+delta/2.
        forward=(x-prior[1])*math.cos(middle)+(y-prior[2])*math.sin(middle)
        self.forward_mps=forward/dt
        if not stationary_brake and not allow_rollback and self.forward_mps<-.1 and forward<-.03:
            self.fault=True  # 실제 후진이 확인되면 기존처럼 재시작 전까지 브레이크 유지.
