import pytest

from algorithms.assembly_scheduler import stages_for
from config import load, load_shape, shape_catalog
from simulation.engine import Engine
from simulation.experiment_runner import run
from visualization.viewer import Viewer


@pytest.mark.parametrize("shape", shape_catalog()["shapes"])
def test_each_shape_reaches_its_full_topology(shape):
    engine = run(load_shape(shape))
    assert engine.finished,engine.event_message
    expected = {edge for batch in stages_for(engine.roles,engine.mapping) for edge in batch}
    assert engine.completed == expected
    assert len(expected) == len(engine.tree)-1
    assert all(engine.docking.confirmed(edge) for edge in expected)


def finish(engine):
    while not (engine.finished or engine.stopped):
        engine.step()
    assert engine.finished,engine.event_message


def test_offline_spare_stays_a_collider_and_replacement_forms_full_shape():
    engine = Engine(load_shape("line"))
    disabled = engine.mapping[5]
    while engine.data.time < 3:
        engine.step()
    approaches = {i:task.edge for i,task in engine.tasks.items()}
    engine.set_enabled(disabled,False)
    assert {i:task.edge for i,task in engine.tasks.items()} == approaches
    assert disabled not in engine.mapping.values()
    assert engine.model.geom(f"r{disabled}_chassis").contype[0]
    assert not engine.model.actuator_gainprm[engine.robots[disabled].actuators].any()
    finish(engine)
    assert len(engine.completed) == 6
    welds = engine.data.eq_active.copy()
    engine.set_enabled(disabled,True)
    assert engine.model.actuator_gainprm[engine.robots[disabled].actuators,0].all()
    assert (engine.data.eq_active == welds).all()
    assert engine.finished


def test_reenabled_block_extends_completed_reduced_line():
    engine = Engine(load_shape("line"),disabled=(2,4,6))
    finish(engine)
    smaller = engine.completed.copy()
    assert len(smaller) == 5
    engine.set_enabled(2,True)
    finish(engine)
    assert len(engine.completed) == 6
    assert smaller < engine.completed


def test_blocked_shape_can_resume_when_its_minimum_is_met():
    engine = Engine(load_shape("cross"),disabled=(0,3,5,7,8))
    assert engine.stopped
    assert "Need 5 modules" in engine.event_message
    engine.set_enabled(8,True)
    assert not engine.stopped
    assert len(engine.mapping) == 5


def test_dashboard_click_targets_select_demos_and_toggle_module_power(tmp_path):
    viewer = Viewer(Engine(load("original_7_modules")),tmp_path)

    def click(x,y):
        engine=viewer.engine
        viewer.dashboard.render(engine,930,viewer.selected,viewer.paused,False,engine.config["id"])
        action=viewer.dashboard.hit(x,y)
        assert action is not None
        viewer.perform(*action)

    click(173,108)
    assert viewer.engine.config["id"] == "fault_recovery"
    assert viewer.engine.auto_failure
    click(50,162)
    assert viewer.engine.config["id"] == "shape_line"
    click(340,680)
    assert viewer.engine.failed == {4}
    click(170,162)
    assert viewer.engine.config["id"] == "shape_elbow"
    assert viewer.engine.failed == {4}
    click(340,680)
    assert not viewer.engine.failed
    assert not viewer.engine.data.eq_active.any()
    assert viewer.engine.model.opt.timestep > 0
