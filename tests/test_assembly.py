import numpy as np
import pytest

from algorithms.topology import Connection
from config import load
from simulation.engine import Engine
from simulation.experiment_runner import run
from simulation.state_manager import State

EXPECTED = {
    Connection(0,"B",1,"L"),Connection(5,"B",1,"R"),
    Connection(2,"B",1,"T"),Connection(6,"T",1,"B"),
    Connection(4,"T",6,"B"),Connection(3,"T",4,"B"),
}


def test_original_topology_parallel_and_arm_lift():
    engine=Engine(load("original_7_modules"))
    simultaneously=set()
    while not(engine.finished or engine.stopped):
        engine.step()
        moving=[i for i in engine.tasks if engine.state(i) == State.NAVIGATING
                and np.linalg.norm(engine.data.ctrl[engine.robots[i].actuators[:2]]) > 1.]
        if len(moving) > 1:
            simultaneously.add(engine.stage)
    assert engine.finished, engine.event_message
    assert simultaneously == {1,2}
    assert engine.completed == EXPECTED
    assert np.count_nonzero(engine.data.eq_active) == 6
    assert all(engine.docking.confirmed(edge) for edge in EXPECTED)
    assert engine.tip_rise > .06


@pytest.mark.parametrize("extra_faults,size", [((),6),((6,),5)])
def test_failure_reallocation_preserves_obstacle(extra_faults,size):
    engine=Engine(load("fault_recovery"),auto_failure=True)
    for index in extra_faults:
        engine.fail(index)
    while not (engine.finished or engine.stopped):
        engine.step()
    assert engine.finished, engine.event_message
    assert len(engine.mapping) == size
    assert len(engine.completed) == size-1
    for index in (4,*extra_faults):
        assert index in engine.failed
        assert engine.model.geom(f"r{index}_chassis").contype[0] != 0
        assert index not in engine.mapping.values()


def test_attached_failed_module_retains_weld():
    engine=Engine(load("fault_recovery"))
    while len(engine.completed)<1 and not engine.stopped:
        engine.step()
    attached=next(iter(engine.completed))
    eq=engine.docking.welds[attached]
    engine.fail(attached.mover)
    assert engine.data.eq_active[eq]
    assert engine.docking.confirmed(attached)


def test_holonomic_reaches_all_eight_ports():
    engine=run(load("holonomic_9_modules"))
    assert engine.finished, engine.event_message
    assert len(engine.completed)==8
    assert engine.mapping==engine.scenario["expected_assignment"]
