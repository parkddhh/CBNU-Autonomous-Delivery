"""Passive single-cone trial logger. Ground truth is used only for scoring."""
import math,json,time,sys
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data as qos
from morai_ros2_msgs.msg import EgoVehicleStatus,ObjectStatusList,CollisionData,CtrlCmd
from std_msgs.msg import String

class Metrics(Node):
    def __init__(self,f):
        super().__init__('lidar_trial_observer')
        self.f=f
        self.cones=[]
        self.ego=None
        self.create_subscription(EgoVehicleStatus,'/ego_vehicle_status',self.status,qos)
        self.create_subscription(ObjectStatusList,'/object_status',self.truth,qos)
        self.create_subscription(ObjectStatusList,'/porter2/lidar/objects',self.track,qos)
        self.create_subscription(CollisionData,'/collision_data',lambda m:self.log('collision',count=len(m.collision_object)),qos)
        self.create_subscription(CtrlCmd,'/ctrl_cmd',lambda m:self.log('drive',stamp=m.header.stamp.sec*10**9+m.header.stamp.nanosec,brake=m.brake,steer=m.front_steer,accel=m.accel),qos)
        self.create_subscription(String,'/delivery/lattice_bundle',self.plan,qos)
        self.create_subscription(String,'/porter2/lidar/detections',self.raw,qos)
    def raw(self,m):
        msg=json.loads(m.data)
        candidates=[b['xyz'] for b in msg['boxes'] if b['kind']=='cone?']
        self.log('raw',stamp=msg['stamp'],cones=candidates,lost=msg['lost'],ms=msg['process_ms'])
    def log(self,topic,**kw):
        self.f.write(json.dumps(dict(t=time.monotonic(),wall_ns=time.time_ns(),topic=topic,**kw))+'\n')
    def truth(self,m):
        self.cones=[o for o in m.obstacle_list if 'cone' in o.name.lower()]
        self.log('truth',cones=[[o.position.x,o.position.y] for o in self.cones])
    def status(self,e):
        self.ego=e
        yaw=math.radians(e.heading)
        c,s=math.cos(yaw),math.sin(yaw)
        gaps=[]
        for o in self.cones:
            dx=o.position.x-e.position.x;dy=o.position.y-e.position.y
            x=dx*c+dy*s;y=dy*c-dx*s
            gaps.append(math.hypot(max(abs(x)-2.615,0),max(abs(y)-.95,0))-.5*math.hypot(o.size.x,o.size.y))
        self.log('ego',x=e.position.x,y=e.position.y,v=math.hypot(e.velocity.x,e.velocity.y),
                 vx=e.velocity.x,z=e.position.z,ax=e.acceleration.x,stamp=e.header.stamp.sec*10**9+e.header.stamp.nanosec,
                 yaw=yaw,brake=e.brake,clearance=min(gaps,default=None))
    def plan(self,m):
        b=json.loads(m.data)
        self.log('lattice',state=b['planner_state'],speed=b['speed'],offset=b['offset'],stop=b['stop'])
    def track(self,m):
        a=self.get_clock().now().nanoseconds/1e9-m.header.stamp.sec-m.header.stamp.nanosec*1e-9
        ds=[]
        if self.ego:
            e=self.ego.position
            for o in m.obstacle_list:
                if 'cone' in o.name:
                    ds.append([o.unique_id,math.hypot(o.position.x-e.x,o.position.y-e.y)])
        self.log('tracks',age=a,cones=ds,frame=m.header.frame_id)

if __name__=='__main__':
    rclpy.init()
    with Path(sys.argv[1]).open('x',buffering=1) as f:
        node=Metrics(f)
        try:rclpy.spin(node)
        except (KeyboardInterrupt,ExternalShutdownException):pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
