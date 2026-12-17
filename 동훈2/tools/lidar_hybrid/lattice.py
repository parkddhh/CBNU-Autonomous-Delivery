"""Stock Lattice node with bounded RViz work in the optional MORAI profile."""
from dataclasses import replace
import math
import os
import time

import morai_left_lattice
from entry import EntryLattice
from collision_prefilter import MeasuredReturn
from measured_occupancy import MEASURED_RETURN
from yield_only import DEMO_OBJECTS, NamedObstacle, YieldOnlyLattice


class HybridLatticeNode(morai_left_lattice.LatticeNode):
    def __init__(self, args):
        super().__init__(args)
        self.next_view = 0.
        self.next_plan_markers = 0.
        self.rx_total = 0
        self.rx_rejected = 0
        self.rx_last_reason = None
        self.rx_peak = (0., 0)
        self.rx_summary_at = time.monotonic()
        self.rx_summary_total = 0

    def convert_objects(self):
        occupied = {obj.unique_id: obj for obj in self.objects.obstacle_list
                    if obj.name == MEASURED_RETURN}
        obstacles = super().convert_objects()
        if not occupied:
            return obstacles
        # Stock conversion clamps an object box to a minimum width and length.
        # Occupied LiDAR cells must keep their measured dimensions.
        for i, obstacle in enumerate(obstacles):
            obj = occupied.get(obstacle.id)
            if obj is not None:
                obstacles[i] = MeasuredReturn(obstacle.x, obstacle.y, obj.size.y, obj.size.x,
                                              obstacle.heading, id=obstacle.id)
        return obstacles

    def on_objects(self, message):
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        age = (self.get_clock().now().nanoseconds - stamp) * 1e-6
        self.rx_total += 1
        super().on_objects(message)
        if age > self.rx_peak[0]:
            self.rx_peak = (age, stamp)
        now = time.monotonic()
        if now - self.rx_summary_at >= 5.:
            peak_age, peak_stamp = self.rx_peak
            self.get_logger().info(
                f"LiDAR delivery max_age_ms={peak_age:.1f} stamp={peak_stamp} "
                f"samples={self.rx_total - self.rx_summary_total}",
            )
            self.rx_peak = (0., 0)
            self.rx_summary_at = now
            self.rx_summary_total = self.rx_total
        if self.object_time is None:
            self.rx_rejected += 1
            detail = (message.header.frame_id, round(age, 1), stamp, getattr(self, "last_lidar_stamp", 0))
            self.rx_last_reason = detail
            self.get_logger().warning(
                f"LiDAR object rejected frame={detail[0]!r} age_ms={detail[1]} "
                f"stamp={detail[2]} last_accepted={detail[3]}",
                throttle_duration_sec=1.,
            )

    def publish_plan_markers(self, stamp, result, objects):
        now = time.monotonic()
        if now < self.next_plan_markers:
            return
        candidates = self.candidate_pub.get_subscription_count()
        obstacles = self.object_pub.get_subscription_count()
        if not (candidates or obstacles or self.road_pub.get_subscription_count()):
            return
        self.next_plan_markers = now + .30
        samples = getattr(self.planner, 'checked_samples', None)
        if candidates and samples and not result.candidates:
            # Yield mode checks a single zero-offset path. Expose those samples
            # to RViz, without altering the result used by Drive or Lattice.
            result = replace(result, candidates=[dict(points=[p for _, _, p in samples],
                                                      valid=not result.stop)])
        super().publish_plan_markers(stamp, result, objects if obstacles else ())

    def tick(self):
        now = time.monotonic()
        if isinstance(self.planner, YieldOnlyLattice):
            self.planner.checked_samples = None
        if isinstance(self.planner, EntryLattice):
            ego_center = None
            if self.ego is not None and self.ego_time is not None and now-self.ego_time <= self.args.timeout:
                candidate = (self.ego.position.x + self.args.sim_offset_x,
                             self.ego.position.y + self.args.sim_offset_y)
                if all(math.isfinite(value) for value in candidate):
                    ego_center = candidate
            self.planner.ego_center = ego_center
        display = self.debug_pub
        if not display.get_subscription_count() or now < self.next_view:
            self.debug_pub = None
        else:
            self.next_view = now + .33
        try:
            super().tick()
        finally:
            self.debug_pub = display
        if getattr(self, "last_state", "").startswith("STOP: LiDAR missing"):
            age = None if self.object_time is None else round((time.monotonic() - self.object_time)*1000, 1)
            self.get_logger().warning(
                f"LiDAR stop diagnostic rx={self.rx_total} rejected={self.rx_rejected} "
                f"sample_age_ms={age} last_rejected={self.rx_last_reason} "
                f"publishers={self.count_publishers(self.args.object_topic)}",
                throttle_duration_sec=1.,
            )


class YieldLatticeNode(HybridLatticeNode):
    def on_objects(self, message):
        super().on_objects(message)
        if self.object_time is None and isinstance(self.planner, YieldOnlyLattice):
            self.planner.clear_since = None

    def convert_objects(self):
        obstacles = super().convert_objects()
        labels = {obj.unique_id: obj.name for obj in self.objects.obstacle_list if obj.name in DEMO_OBJECTS}
        return [NamedObstacle(**vars(obj), label=labels[obj.id]) if obj.id in labels else obj
                for obj in obstacles]


if __name__ == "__main__":
    yield_only = os.getenv("PORTER_LIDAR_YIELD_ONLY") == "1"
    morai_left_lattice.LeftLattice = YieldOnlyLattice if yield_only else EntryLattice
    morai_left_lattice.LatticeNode = YieldLatticeNode if yield_only else HybridLatticeNode
    morai_left_lattice.main(lidar_max_kmh=20. if yield_only else 5.)
