import csv, sys, time
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from morai_ros2_msgs.msg import EgoVehicleStatus, CtrlCmd
from std_msgs.msg import Bool

rclpy.init()
node = rclpy.create_node('dds_readonly_monitor')
with open(sys.argv[1], 'x', buffering=1) as f:
    w = csv.writer(f)
    def position(msg):
        p = msg.position
        w.writerow([time.monotonic_ns(), 'ego', p.x,p.y,p.z])
    node.create_subscription(EgoVehicleStatus,'/ego_vehicle_status',position,qos_profile_sensor_data)
    for name, typ in [('/ctrl_cmd',CtrlCmd),('/lattice/stop',Bool),('/goal_drive/control_preview',CtrlCmd)]:
        node.create_subscription(typ,name,lambda msg,n=name: w.writerow([time.monotonic_ns(),n]),qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
