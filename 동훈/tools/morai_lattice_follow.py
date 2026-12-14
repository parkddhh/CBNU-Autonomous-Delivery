#!/usr/bin/env python3
"""Low-speed Pure Pursuit tracker for left lattice. Preview unless --drive."""
import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import Path
from std_msgs.msg import Bool, Float32
from morai_ros2_msgs.msg import EgoVehicleStatus, CtrlCmd


def pursuit(points,x,y,yaw,speed,wheelbase=2.7):
    nearest=min(range(len(points)),key=lambda i:(points[i][0]-x)**2+(points[i][1]-y)**2)
    distance=0.
    lookahead=max(3.,min(6.,3.+speed*.6))
    target=None
    for i in range(nearest,len(points)):
        if i>nearest:distance+=math.dist(points[i-1][:2],points[i][:2])
        dx,dy=points[i][0]-x,points[i][1]-y
        forward=dx*math.cos(yaw)+dy*math.sin(yaw)
        if forward>0 and (distance>=lookahead or i==len(points)-1):
            target=points[i];break
    if target is None:return None
    dx,dy=target[0]-x,target[1]-y
    lateral=-dx*math.sin(yaw)+dy*math.cos(yaw)
    return max(-.45,min(.45,math.atan2(2*wheelbase*lateral,max(dx*dx+dy*dy,.1))))


class Follow(Node):
    def __init__(self,args):
        super().__init__('morai_lattice_follow');self.args=args
        self.path=None;self.ego=None;self.stop=True;self.speed=0.
        self.received={};self.steer=0.;self.stopping=False
        self.path_sub=self.create_subscription(Path,'/local_path',self.on_path,1)
        self.ego_sub=self.create_subscription(EgoVehicleStatus,args.ego_topic,self.on_ego,qos_profile_sensor_data)
        self.stop_sub=self.create_subscription(Bool,'/lattice/stop',self.on_stop,1)
        self.speed_sub=self.create_subscription(Float32,'/lattice/target_speed_mps',self.on_speed,1)
        self.preview=self.create_publisher(CtrlCmd,'/lattice/control_preview',1)
        self.command=self.create_publisher(CtrlCmd,'/ctrl_cmd',1) if args.drive else None
        self.timer=self.create_timer(.05,self.tick)
        self.get_logger().info('DRIVE enabled' if args.drive else 'PREVIEW: /lattice/control_preview only')

    def on_path(self,msg):
        self.path=msg if msg.header.frame_id=='map' else None;self.received['path']=time.monotonic()
    def on_ego(self,msg):self.ego=msg;self.received['ego']=time.monotonic()
    def on_stop(self,msg):self.stop=msg.data;self.received['stop']=time.monotonic()
    def on_speed(self,msg):self.speed=msg.data;self.received['speed']=time.monotonic()

    def tick(self):
        now=time.monotonic();cmd=CtrlCmd();cmd.longl_cmd_type=1;cmd.brake=1.
        valid=not self.stopping and not self.stop and self.path is not None and len(self.path.poses)>=2 and self.ego is not None
        valid=valid and all(now-self.received.get(key,-math.inf)<.5 for key in ['path','ego','stop','speed'])
        if self.command and self.count_publishers('/ctrl_cmd')!=1:valid=False
        if valid:
            ego=self.ego;args=self.args
            x,y=ego.position.x+args.sim_offset_x,ego.position.y+args.sim_offset_y
            yaw=math.radians(ego.heading+args.heading_offset_deg);speed=math.hypot(ego.velocity.x,ego.velocity.y)
            points=[(p.pose.position.x,p.pose.position.y,p.pose.position.z) for p in self.path.poses]
            valid=all(math.isfinite(v) for p in points for v in p) and all(math.isfinite(v) for v in [x,y,yaw,speed,self.speed])
            if valid and min(math.hypot(p[0]-x,p[1]-y) for p in points)>2.:valid=False
            steer=pursuit(points,x,y,yaw,speed,args.wheelbase) if valid else None
            if steer is not None:
                requested=args.steer_sign*steer
                self.steer+=max(-.025,min(.025,requested-self.steer))
                cmd.front_steer=self.steer
                remaining=math.hypot(points[-1][0]-x,points[-1][1]-y)
                target=min(max(0.,self.speed),args.max_kmh/3.6,math.sqrt(max(0.,2*.8*(remaining-1.))))
                error=target-speed
                cmd.accel=min(.2,max(0.,error*.18))
                cmd.brake=min(1.,max(0.,-error*.4))
                if target<.1:cmd.accel=0.;cmd.brake=1.
        cmd.header.stamp=self.get_clock().now().to_msg()
        self.preview.publish(cmd)
        if self.command:self.command.publish(cmd)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--drive',action='store_true')
    parser.add_argument('--ego-topic',default='/ego_vehicle_status')
    parser.add_argument('--max-kmh',type=float,default=8.)
    parser.add_argument('--wheelbase',type=float,default=2.7)
    parser.add_argument('--steer-sign',type=float,choices=[-1.,1.],default=1.)
    parser.add_argument('--sim-offset-x',type=float,default=0.)
    parser.add_argument('--sim-offset-y',type=float,default=0.)
    parser.add_argument('--heading-offset-deg',type=float,default=0.)
    args,ros_args=parser.parse_known_args()
    if not all(math.isfinite(v) for v in vars(args).values() if isinstance(v,float)) or min(args.max_kmh,args.wheelbase)<=0:
        parser.error('Numeric options must be finite; speed and wheelbase must be positive')
    rclpy.init(args=ros_args,signal_handler_options=SignalHandlerOptions.NO);node=Follow(args)
    try:rclpy.spin(node)
    except KeyboardInterrupt:
        # Keep brake messages flowing during shutdown instead of leaving the last throttle command.
        node.stopping=True
        until=time.monotonic()+1.
        while rclpy.ok() and time.monotonic()<until:
            node.tick();rclpy.spin_once(node,timeout_sec=.05)
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
