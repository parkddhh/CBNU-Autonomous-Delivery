"""Offline regression for the named-only simulator profile."""
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from adapter import SemanticAdapter
from check_entry import config
from collision_prefilter import MeasuredReturn
from entry import EntryLattice
from lattice import HybridLatticeNode
from left_lattice import Obstacle
from lidar_hybrid.background_map import pack_returns
from measured_occupancy import MEASURED_RETURN, MeasuredOccupancy
from semantic import PedestrianEvidence, to_map


def main():
    published = []
    node = SimpleNamespace(
        occupancy=MeasuredOccupancy(build_envelopes=False), last_cell_status=None,
        pub=SimpleNamespace(publish=published.append),
        get_logger=lambda: SimpleNamespace(info=lambda _: None),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=stamp)),
        pedestrians=None,
    )
    ground = [2**32 - 1] * 60
    stamp = 1_000_000_000
    pose = np.eye(4)
    objects = [
        dict(label=label, score=.9, xyz=[6.+i*2, 1., -.8],size=[.5,.4,.8],yaw=0.)
        for i,label in enumerate(("Cone","Pedestrian","Vehicle"))
    ]
    try:
        list(to_map([dict(objects[0], label="Other")], pose))
        raise AssertionError("Other reached the adapter")
    except ValueError:
        pass

    def send(named, ground_bits=ground, lost=0, measured=()):
        nonlocal stamp
        # Include a raw return in a legacy packet field. It must have no
        # effect even within the former raw braking reserve.
        SemanticAdapter.publish_cells(node,dict(stamp=stamp,named=named,lost=lost,process_ms=0.,
                                      coverage=ground_bits, measured=list(measured),
                                      evidence=dict(ground=ground_bits,columns=[[1.4,0.,-1.]])),pose,.09)
        stamp += 108_000_000
        return published[-1]

    for _ in range(3):
        ready = send(objects)
    assert ready.header.frame_id=="map"
    assert [obj.name for obj in ready.obstacle_list] == ["Cone","Pedestrian","Vehicle"]
    empty = send([])
    assert empty.header.frame_id=="map" and not empty.obstacle_list
    geometry = dict(objects[1], vertical_support=.0,
                    returns=[[6., 0., .25], [6., .8, .25]])
    message = send(objects[:1], measured=[geometry])
    assert [obj.name for obj in message.obstacle_list] == ['Cone', MEASURED_RETURN, MEASURED_RETURN]
    lattice = object.__new__(HybridLatticeNode)
    lattice.args = SimpleNamespace(sim_offset_x=0., sim_offset_y=0., heading_offset_deg=0.,
                                   object_size_order='width-length')
    lattice.ego = SimpleNamespace(unique_id=0, position=SimpleNamespace(x=0., y=0., z=0.))
    lattice.objects = message
    named_box, *cells = lattice.convert_objects()
    assert named_box.width >= .8
    assert all(isinstance(cell, MeasuredReturn) and np.isclose(cell.width, .08) for cell in cells)
    assert not node.occupancy.cells
    assert send([],ground_bits=[0]*60).header.frame_id=="lidar_stop"
    assert send([],lost=1).header.frame_id=="lidar_stop"

    node.pedestrians = PedestrianEvidence()
    person = objects[1]
    points = np.array([[8., .9, -.8], [8., 1., -.5], [8., 1.1, -.2]])
    for _ in range(5):
        seen = send([dict(person, background_returns=pack_returns(points))], lost=1)
        assert seen.obstacle_list and all(obj.name == MEASURED_RETURN for obj in seen.obstacle_list)
    for step in range(1, 4):
        dy = .11 * step
        moving = dict(person, xyz=[8., 1. + dy, -.8],
                      background_returns=pack_returns(points + [0., dy, 0.]))
        seen = send([moving], lost=1)
    assert [obj.name for obj in seen.obstacle_list] == ['Pedestrian']

    root = Path(__file__).resolve().parents[2]
    route = json.loads((root/"validation/hybrid_05/actual_route.json").read_text())["points"]
    planner = EntryLattice(route,config())
    point, yaw = planner.ref.at(17.)
    allowed = planner.plan(*point[:2],yaw,0.,[])
    assert allowed.state=="ENTRY" and not allowed.stop
    x,y=planner.body_center(*point[:2],yaw)
    named = Obstacle(x,y,.8,.8,id=3)
    stopped = planner.plan(*point[:2],yaw,0.,[named])
    assert stopped.stop and "occupied actual vehicle footprint" in stopped.reason
    print("Unnamed raw points do not stop; named collisions, coverage and continuity still stop")


if __name__=="__main__":
    main()
