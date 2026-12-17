"""Short MORAI brake-only feedback check. Never engage gear or throttle."""
import math
import sys
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from morai_ros2_msgs.msg import CtrlCmd,EgoVehicleStatus

def main():
    rclpy.init()
    n=rclpy.create_node('porter_sim_brake_check')
    status=[]
    n.create_subscription(EgoVehicleStatus,'/ego_vehicle_status',lambda e:status.append((time.monotonic(),e)),qos_profile_sensor_data)
    def check(expected):
        subs=[p.node_name for p in n.get_subscriptions_info_by_topic('/ctrl_cmd')]
        ego=[p.node_name for p in n.get_publishers_info_by_topic('/ego_vehicle_status')]
        pubs=[p.node_name for p in n.get_publishers_info_by_topic('/ctrl_cmd')]
        age=time.monotonic()-status[-1][0] if status else float('inf')
        errors=[]
        if subs.count('MoraiSimNode')!=1:
            errors.append(f'/ctrl_cmd MORAI 구독자 수 오류 {subs}')
        extra=set(subs)-{'MoraiSimNode','lidar_trial_observer'}
        if extra:
            errors.append(f'/ctrl_cmd 추가 구독자 {sorted(extra)} (topic echo 종료 필요)')
        if ego!=['MoraiSimNode']:
            errors.append(f'/ego_vehicle_status 발행자 오류 {ego}')
        if pubs!=expected:
            errors.append(f'/ctrl_cmd 발행자 {pubs}, 예상 {expected}')
        if age>=.15:
            errors.append(f'차량 상태 수신 지연 {age:.3f}s' if status else '차량 상태 미수신')
        if errors:
            raise SystemExit('\n'.join(errors))
    end=time.monotonic()+2
    while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
    check([])
    pub=n.create_publisher(CtrlCmd,'/ctrl_cmd',1)
    msg=CtrlCmd(longl_cmd_type=1,brake=1.,accel=0.)
    start=time.monotonic()
    for i in range(300):
        while time.monotonic()<start+i/60:rclpy.spin_once(n,timeout_sec=.003)
        check([n.get_name()])
        msg.header.stamp=n.get_clock().now().to_msg()
        pub.publish(msg)
        if i%30==0:
            e=status[-1][1]
            print(f"{i} cmd accel={msg.accel} brake={msg.brake} | latest ego vx={e.velocity.x:.3f} accel={e.accel:.3f} brake={e.brake:.3f}",flush=True)
    if '--verify-stop' in sys.argv:
        # Confirm that braking persists after the last command, before Drive starts.
        n.destroy_publisher(pub)
        status.clear()
        end=time.monotonic()+.6
        while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
        check([])
        stopped=(len(status)>=3 and status[-1][0]-status[0][0]>=.4
                 and all(e.brake>=.8 and e.accel<=.05 and math.hypot(e.velocity.x,e.velocity.y)<.1
                         for _,e in status))
        if not stopped:
            raise SystemExit('정차 유지 미확인. ExternalCtrl 및 브레이크 피드백을 확인하세요. 주행을 시작하지 마세요.')
    n.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':main()
