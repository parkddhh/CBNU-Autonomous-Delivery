#!/usr/bin/env python3
"""Run the existing saved-place map with a common departure route adapter."""
import math
from pathlib import Path
import sys
import time

HERE = Path(__file__).resolve().parent

sys.path.insert(0, str(HERE))
from common_entry_routing import EntryRouter
import morai_map_window as window
from morai_map_goal import MapGoal
from morai_ros2_msgs.msg import EgoVehicleStatus
from rclpy.qos import qos_profile_sensor_data
from mgeo_routing import nearest_road


class EntryMapGoal(MapGoal):
    entry_file = HERE.parent / "routes/common_entry_prepared.json"
    def __init__(self, args):
        super().__init__(args)
        self.entry_router = EntryRouter(self.router,self.entry_file,args.map_dir)
        self.entry_ego = None
        self.entry_ego_time = None
        self.entry_ego_sub = self.create_subscription(EgoVehicleStatus,'/ego_vehicle_status',self.on_entry_ego,qos_profile_sensor_data)
        self.get_logger().info('Common entry enabled: select a saved destination after i reset. No vehicle controls are published.')

    def on_entry_ego(self,msg):
        self.entry_ego = msg
        self.entry_ego_time = time.monotonic()

    def on_goal(self, msg):
        # Validate before MapGoal saves the new goal or clears the active path.
        # A canvas click while departing must not destroy the route being driven.
        self.goal_rejection = None
        fresh = self.entry_ego_time is not None and time.monotonic()-self.entry_ego_time <= .7
        speed = math.hypot(self.entry_ego.velocity.x, self.entry_ego.velocity.y) if fresh else math.nan
        if not math.isfinite(speed) or speed > .15:
            self.goal_rejection = 'Stop vehicle and wait for fresh ego status to change destination. Current route retained.'
            self.get_logger().warning(self.goal_rejection)
            return None
        xy=msg.pose.position
        match=nearest_road(self.links,xy.x,xy.y)
        if match['distance_m']>min(self.args.max_snap,3.):
            self.goal_rejection='Destination rejected: click within 3 m of a road or select a saved place. Current route retained.'
            self.get_logger().warning(self.goal_rejection)
            return None
        return super().on_goal(msg)

    def plan_route(self):
        # Preserve original GPS freshness/error handling, file saving and Path publication.
        original_router = self.router
        if self.latest_xy is not None and self.entry_router.near_start(self.latest_xy):
            if self.entry_ego_time is None or time.monotonic()-self.entry_ego_time > .7:
                self.route = None
                self.route_pending = True
                self.plan_status = 'Waiting for fresh /ego_vehicle_status for common entry'
                self.publish_route(None)
                return
        adapter = self.entry_router
        ego = self.entry_ego
        class BoundRouter:
            def plan(bound, xy, goal, max_snap):
                fresh = self.entry_ego_time is not None and time.monotonic()-self.entry_ego_time <= .7
                return adapter.plan(xy,goal,max_snap,
                                    heading_deg=ego.heading if fresh else None,
                                    speed_mps=math.hypot(ego.velocity.x,ego.velocity.y) if fresh else None)
        self.router = BoundRouter()
        try:
            super().plan_route()
            if self.route and self.route.get('entry_included'):
                self.plan_status += ' | Common entry included'
        finally:
            self.router = original_router


if __name__ == '__main__':
    window.MapGoal = EntryMapGoal
    window.main()
