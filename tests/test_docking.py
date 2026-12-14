import mujoco
import numpy as np

from algorithms.topology import Connection
from config import load
from simulation.engine import Engine


def test_two_module_physical_docking_and_release():
    config=load("original_7_modules")
    config["scenario"].update(
        modules=[dict(id=1,x=0.,y=0.,theta=0.),dict(id=2,x=.26,y=.13,theta=-.82)],
        stages=[[[1,"B",0,"T"]]],expected_assignment={0:1,1:2})
    config["scenario"].pop("articulation")
    engine=Engine(config)
    edge=Connection(2,"B",1,"T")
    assert engine.docking.compatible(edge)
    assert not engine.docking.compatible(Connection(2,"T",2,"B"))
    assert not engine.docking.activate(edge)
    assert not np.any(engine.data.eq_active)
    while not(engine.finished or engine.stopped):
        engine.step()
    assert engine.finished
    assert engine.completed == {edge}
    assert not engine.docking.compatible(edge)
    assert engine.docking.confirmed(edge)
    assert np.count_nonzero(engine.data.eq_active) == 1
    for _ in range(120):
        engine.data.xfrc_applied[engine.robots[2].body,0] = 1.5
        mujoco.mj_step(engine.model,engine.data)
    assert engine.docking.confirmed(edge)
    assert engine.disconnect(edge)
    assert not np.any(engine.data.eq_active)
    assert not engine.completed
    assert engine.docking.compatible(edge)
