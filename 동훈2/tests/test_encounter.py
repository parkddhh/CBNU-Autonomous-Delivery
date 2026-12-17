"""Offline regression using production planning and control. No RPC or actuators."""
import json
import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace
from unittest.mock import Mock
import unittest
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from left_lattice import Config, LeftLattice, Obstacle, angle, boxes_overlap
from goal_control import DriveConfig, GoalControl
from encounter import VelocityCheck, arrivals, conflict, footprint, split

POINTS = [[i,0,0] for i in range(190)]
CONE = Obstacle(35,0,1,.8,id=42)


def planner():
    return LeftLattice(POINTS,Config(speed_trial=True,speed_adaptive_candidates=True,
        follow_lead_vehicle=True,ego_length=5.23,cruise_mps=20/3.6,avoid_mps=14/3.6,
        transition=10,min_transition=10,max_transition=24,planning_distance_limit_m=90,
        reference_preview_uses_ego_speed=True,reference_lateral_acceleration=.8,
        max_curvature=math.tan(math.radians(36.25))/2.7))


def npc(x,v=3,y=3.4):
    return Obstacle(x,y,4.6,1.8,math.pi,-v,0,1,True)


class Encounters(unittest.TestCase):
    def test_clear_pass(self):
        p=planner()
        for x in (55,14,2,-5,-20):
            r=p.plan(0,0,0,3,[npc(x)])
            self.assertEqual((r.state,r.offset,r.stop),('FOLLOW',0,False))
            self.assertTrue(all(pt[1]==0 for pt in r.points))

    def test_head_on(self):
        r=planner().plan(0,0,0,3,[npc(15,y=0)])
        self.assertTrue(r.stop)
        self.assertEqual(r.diagnostics['choice'],'emergency')

    def test_release_when_corridor_clears(self):
        p=planner()
        p.plan(0,0,0,3,[CONE])
        old=p.active.depart
        r=p.plan(1,0,0,3,[CONE,npc(60)])
        self.assertEqual(r.state,'APPROACH')
        self.assertGreater(p.active.depart,old)
        for x,speed,car in [(17,2,57),(19,0,52),(19,0,44),(19,0,33)]:
            r=p.plan(x,0,0,speed,[CONE,npc(car)])
            self.assertTrue(r.stop)
            self.assertEqual(r.state,'YIELD')
        r=p.plan(19,0,0,0,[CONE,npc(24)])
        self.assertEqual(r.diagnostics['choice'],'resume')
        self.assertFalse(r.stop)

    def test_last_metres_no_creep(self):
        p=planner()
        p.plan(0,0,0,3,[CONE])
        p.plan(1,0,0,3,[CONE,npc(60)])
        at=p.active.depart-1.33
        r=p.plan(at,0,0,.18,[CONE,npc(at+18.34,2.85)])
        self.assertEqual(r.state,'YIELD')
        self.assertTrue(r.stop)
        r=p.plan(at,0,0,0,[CONE,npc(at+4.,2.85)])
        self.assertFalse(r.stop)
        self.assertEqual(r.diagnostics['choice'],'resume')

    def test_uphill_launch(self):
        try:
            import rclpy
        except ImportError:
            self.skipTest('source ROS workspace')
        from morai_goal_drive import GoalDrive
        from drive_safety import RollbackGuard
        self.assertTrue(rclpy)
        for grade in (.0326,0.,-.02):
            pts=[[float(i),0.,grade*i] for i in range(80)]
            b=dict(points=pts,stop=True,speed=0.,planner_state='YIELD',digest='01',
                   session='session',trip=3)
            d=SimpleNamespace(received={},bundle=b,use_lattice=True,bundle_time=time.monotonic(),
                              rollback_guard=RollbackGuard(),digest=b'\x01',
                              control=GoalControl(pts,DriveConfig(max_speed=5.,acceleration_limit=.55)))
            def tick(speed=0.):
                return GoalDrive.calculate_control(d,0,0,0,speed,.016)
            self.assertEqual(tick()['brake'],1.)
            b.update(stop=False,speed=2.,planner_state='FOLLOW')
            self.assertEqual(tick()['accel']==.8,grade>0)
            self.assertLess(tick(.46)['accel'],.8)
            b.update(stop=True,planner_state='YIELD')
            self.assertEqual(tick()['brake'],1.)
            b.update(stop=False,planner_state='FOLLOW',trip=4)
            self.assertLess(tick()['accel'],.8)
            b.update(stop=False,planner_state='APPROACH',encounter='yield approach',speed=.52)
            self.assertEqual(tick(.18)['brake'],1.)
            b.update(speed=1.4)
            self.assertEqual(tick(0.)['brake'],1.)
            b.update(speed=2.,planner_state='FOLLOW',encounter='resume')
            self.assertEqual(tick()['accel']==.8,grade>0)
            d.rollback_guard.fault=True
            self.assertEqual(tick()['brake'],1.)

    def test_sat_beyond_six_seconds(self):
        p=planner()
        path=footprint(p.cfg,POINTS)
        _,traffic=split(p.ref,[npc(68,y=0)],0,0,0,3,dict(oncoming=[]))
        self.assertGreater(conflict(p.cfg,p.ref,path,arrivals(path[0],3,3),traffic,0),6)

    def test_lead_still_followed(self):
        r=planner().plan(0,0,0,3,[Obstacle(20,0,4.5,1.9,0,2,0,4,True),npc(55)])
        self.assertIn('Following lead',r.reason)

    def test_retime(self):
        p=planner()
        p.plan(0,0,0,3,[CONE])
        r=p.plan(7,p.active.lateral(7),0,2,[CONE,npc(23)])
        self.assertEqual(r.diagnostics['choice'],'retime')
        self.assertTrue(0<r.speed_mps<p.cfg.avoid_mps and not r.stop)

    def test_missing_road(self):
        p=planner()
        p.cfg.adaptive_road=True
        self.assertTrue(p.plan(0,0,0,3,[CONE,npc(40)]).stop)

    def test_closed_loop(self):
        for start,nx,v,choice in [(0,60,3,'wait before entry'),(34,69,3,'early'),
                                  (28,78,3,'forward'),(0,95,1,'keep'),
                                  (10,55,3,'wait before entry'),(999,0,0,'base')]:
            with self.subTest(choice=choice,start=start):
                self.drive(start,nx,v,choice)

    def drive(self,start,nx,v,choice):
        p=planner()
        ctrl=GoalControl(POINTS,DriveConfig(max_speed=20/3.6,max_cross_track=5.5,
            max_steer=math.radians(36.25),lateral_acceleration=.8,acceleration_limit=.55,
            throttle_limit=.45))
        x=y=yaw=speed=wheel=pedal=brake=0.
        dt=1/60
        started=None
        decisions=[]
        times=[]
        stopped=returned=False
        for tick in range(60*60):
            t=tick*dt
            gx,gy=x+.942*math.cos(yaw),y+.942*math.sin(yaw)
            obs=[CONE]
            if gx>=start and started is None:
                started=t
            if started is not None:
                obs.append(npc(nx-(t-started)*v,v))
            if tick%6==0:
                plan=p.plan(gx,gy,yaw,speed,obs)
                times.append(plan.diagnostics['planning_ms'])
                self.assertNotEqual(plan.state,'STOP',(gx,plan.reason))
                decisions.append(plan.diagnostics['choice'])
                stopped |= plan.state=='YIELD' and speed<.1
                returned |= plan.diagnostics['returned']
            for obj in obs:
                self.assertFalse(boxes_overlap(gx,gy,yaw,5.23,1.9,obj,0,0),(t,obj))
            if plan.stop:
                r=ctrl.stop_for_planner(gx,gy,yaw,speed,plan.reason)
            else:
                r=ctrl.update(gx,gy,yaw,speed,dt,plan.points,plan.speed_mps)
            response=1-math.exp(-dt/.15)
            wheel+=max(-.5*dt,min(.5*dt,response*(r['steer']-wheel)))
            pedal+=response*(r['accel']-pedal)
            brake+=response*(r['brake']-brake)
            speed=max(0.,speed+dt*(3*pedal-6*brake-.12*speed))
            yaw=angle(yaw+dt*speed/2.7*math.tan(wheel))
            x+=dt*speed*math.cos(yaw)
            y+=dt*speed*math.sin(yaw)
            if gx>75:
                break
        print(choice,start,'planner p95/max ms',np.round(np.percentile(times,[95,100]),2))
        self.assertIn(choice,decisions)
        if choice=='wait before entry':
            self.assertTrue(stopped)
            self.assertEqual(sum(d=='wait before entry' and prev!=d
                                 for prev,d in zip(['']+decisions,decisions)),1)
        self.assertTrue(returned and gx>75 and speed>1 and abs(gy)<.35 and p.active is None)

    def test_campus_bends(self):
        path=Path(__file__).resolve().parents[1]/'map_data/chungbuk_uni/link_set.json'
        from left_lattice import Reference
        links={l['idx']:Reference(l['points']) for l in json.loads(path.read_text())
               if l['idx'] in ('LINK94','LINK87')}
        a,b=links['LINK94'],links['LINK87']
        for station in range(155,206,10):
            pos,h=a.at(station)
            p=LeftLattice(a.points,planner().cfg)
            c,theta=a.at(station+35)
            u,v=b.at(b.project(*a.at(station+60)[0][:2],None)[0])
            car=Obstacle(*u[:2],4.6,1.8,v,3*math.cos(v),3*math.sin(v),1,True)
            self.assertEqual(p.plan(*pos[:2],h,3,[car]).state,'FOLLOW')
            r=p.plan(*pos[:2],h,3,[Obstacle(*c[:2],1,.8,theta),car])
            self.assertEqual(r.state,'APPROACH')
            self.assertGreater(r.diagnostics['ttc_s'],6)
            self.assertGreater(r.diagnostics['entry_space_m'],10.)

    def test_ros_tick(self):
        try:
            from morai_ros2_msgs.msg import ObjectStatusList,ObjectStatus,EgoVehicleStatus
        except ImportError:
            self.skipTest('source ROS workspace')
        from morai_left_lattice import LatticeNode
        from builtin_interfaces.msg import Time
        args=SimpleNamespace(sim_offset_x=0.,sim_offset_y=0.,heading_offset_deg=0.,
                             object_size_order='width-length',follow_lead_vehicle=True,timeout=.5)
        p=planner()
        node=SimpleNamespace(velocity_check=VelocityCheck(),args=args,ego=EgoVehicleStatus(),
            planner=p,path_valid=True,gps=None,test_npc_stopped=set(),test_npc_braking=set(),
            held_test_npc_ids=set(),digest=b'\x01',hold_placed_test_npc=Mock(),get_logger=Mock())
        node.get_clock=Mock()
        node.get_clock().now().to_msg.return_value=Time()
        node.convert_objects=lambda: LatticeNode.convert_objects(node)
        node.publish_plan_markers = LatticeNode.publish_plan_markers.__get__(node)
        for name in ('state','delivery_bundle','local','stop','selected','speed','metrics',
                     'object','candidate','debug','road'):
            setattr(node,name+'_pub',Mock())
        node.view_tf=Mock()
        msg=ObjectStatusList()
        for o,items in [(npc(60),msg.npc_list),(CONE,msg.obstacle_list)]:
            obj=ObjectStatus(type=1 if o.is_vehicle else 2,unique_id=o.id)
            obj.position.x,obj.position.y=float(o.x),float(o.y)
            obj.size.x,obj.size.y=float(o.width),float(o.length)
            obj.heading=math.degrees(o.heading)
            obj.velocity.x=-o.vx*3.6
            items.append(obj)
        node.ego.velocity.x=3.
        node.ego_time=node.path_time=time.monotonic()
        LatticeNode.on_objects(node,msg)
        LatticeNode.tick(node)
        packet=json.loads(node.delivery_bundle_pub.publish.call_args.args[0].data)
        self.assertEqual(packet['planner_state'],'APPROACH')
        node.ego.position.x=17.
        node.ego.velocity.x=2.
        LatticeNode.tick(node)
        packet=json.loads(node.delivery_bundle_pub.publish.call_args.args[0].data)
        self.assertTrue(packet['stop'] and packet['planner_state']=='YIELD')
        self.assertEqual(packet['prediction_time'],node.object_time)
        msg.npc_list[0].position.x=-8.
        LatticeNode.on_objects(node,msg)
        LatticeNode.tick(node)
        packet=json.loads(node.delivery_bundle_pub.publish.call_args.args[0].data)
        self.assertTrue(packet['points'] and packet['speed']>0 and not packet['stop'])

    def test_ros_adapter(self):
        try:
            from morai_ros2_msgs.msg import ObjectStatusList,ObjectStatus,EgoVehicleStatus
        except ImportError:
            self.skipTest('source ROS workspace')
        from morai_left_lattice import LatticeNode
        from morai_goal_drive import GoalDrive
        objects=ObjectStatusList()
        obj=ObjectStatus(type=1,unique_id=1,heading=180.)
        obj.size.x,obj.size.y=1.8,4.6
        obj.velocity.x=10.8
        obj.position.x,obj.position.y=50.,3.4
        objects.npc_list=[obj]
        args=SimpleNamespace(sim_offset_x=0.,sim_offset_y=0.,heading_offset_deg=0.,
                             object_size_order='width-length',follow_lead_vehicle=True)
        node=SimpleNamespace(velocity_check=VelocityCheck(),args=args,objects=objects,ego=EgoVehicleStatus(),planner=planner())
        converted=LatticeNode.convert_objects(node)[0]
        self.assertAlmostEqual(converted.vx,-3.)
        self.assertAlmostEqual(converted.vy,0.)
        self.assertEqual(converted.width,1.8)
        obj.velocity.x=-3.
        node.velocity_check.observe(objects)
        obj.position.x-=.9
        objects.header.stamp.nanosec=300000000
        node.velocity_check.observe(objects)
        self.assertAlmostEqual(LatticeNode.convert_objects(node)[0].vx,-3.)
        bundle=dict(points=POINTS,stop=True,speed=0.,planner_state='YIELD',digest='01',
                    prediction_time=time.monotonic())
        drive=SimpleNamespace(received={},bundle=bundle,use_lattice=True,bundle_time=time.monotonic(),
                              digest=b'\x01',control=GoalControl(POINTS))
        def tick():
            return GoalDrive.calculate_control(drive,0,0,0,0,.016)
        self.assertEqual(tick()['brake'],1.)
        bundle.update(stop=False,speed=3.,planner_state='FOLLOW')
        self.assertGreater(tick()['accel'],0.)
        bundle['prediction_time']-=1
        self.assertEqual(tick()['brake'],1.)


if __name__=='__main__':
    unittest.main()
