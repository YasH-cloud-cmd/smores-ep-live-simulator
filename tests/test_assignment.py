import networkx as nx
import numpy as np
import pytest

from algorithms.astar import Grid
from algorithms.topology import Connection, layout
from config import load
from simulation.engine import Engine


def test_published_assignment_is_computed_from_geometry():
    cfg=load("original_7_modules")
    expected=cfg["scenario"]["expected_assignment"].copy()
    cfg["scenario"]["expected_assignment"][2],cfg["scenario"]["expected_assignment"][3] = 0,2
    engine=Engine(cfg)
    assert engine.mapping == expected
    assert engine.assignment_cost == pytest.approx(1.7575,abs=.001)
    assert nx.is_arborescence(engine.tree)


def test_topology_rejects_cycles_and_reused_faces():
    first=Connection(2,"B",0,"T")
    for bad in (Connection(0,"B",2,"T"),Connection(3,"B",0,"T")):
        with pytest.raises(ValueError):
            layout([[first],[bad]],.08)


def test_astar_detours_around_inflated_obstacle():
    obstacle=np.array([0.,0.])
    grid=Grid(.10,.5,[(obstacle,.14)])
    start, goal=np.array([-.31,0]),np.array([.31,0])
    assert not grid.clear(start,goal)
    points=grid.search(start,goal)
    assert len(points)>1
    np.testing.assert_allclose(points[-1],goal)
    assert all(grid.clear(a,b) for a,b in zip([start,*points],points))
