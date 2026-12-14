
import mujoco
import numpy as np
import pytest

from algorithms.multi_robot_planner import clear_barriers
from algorithms.topology import Connection
from config import load_shape
from simulation.engine import Engine
from simulation.state_manager import State
from visualization.picking import floor_point


def advance(engine, condition, seconds=55):
    deadline = engine.data.time+seconds
    while not condition() and not engine.stopped and engine.data.time<deadline:
        engine.step()
    assert condition(),engine.event_message


def test_cross_to_line_holds_common_welds_and_reroutes_with_a_module_offline():
    engine = Engine(load_shape("cross"))
    advance(engine,lambda:engine.finished)
    retained = {Connection(2,"B",1,"T"),Connection(4,"T",1,"B")}
    retained_ids = {engine.docking.welds[edge] for edge in retained}
    old_model,old_time = engine.model,engine.data.time
    old_qpos=engine.data.qpos.copy()
    assert engine.set_shape(load_shape("line"))
    assert engine.model is old_model
    assert engine.data.time == old_time
    np.testing.assert_array_equal(engine.data.qpos,old_qpos)
    advance(engine,lambda:engine.transition is None and all(task.path for task in engine.tasks.values()))
    assert engine.completed == retained

    disabled=6
    engine.set_enabled(disabled,False)
    barrier=np.array([-.145,.107])
    engine.place_obstacle(barrier)
    advance(engine,lambda:engine.state(0)==State.NAVIGATING and bool(engine.tasks[0].path))
    path = [engine.robots[0].xy.copy(),*engine.tasks[0].path]
    assert not clear_barriers(path[0],path[-1],(barrier,))
    assert all(clear_barriers(a,b,(barrier,)) for a,b in zip(path,path[1:]))
    assert engine.model.geom("obstacle_0").contype[0]
    np.testing.assert_allclose(engine.data.geom("obstacle_0").xpos[:2],barrier)
    assert all(engine.data.eq_active[index] for index in retained_ids)

    advance(engine,lambda:engine.finished)
    assert len(engine.completed)==6
    assert len(engine.mapping)==7
    assert disabled not in engine.mapping.values()
    assert engine.state(disabled)==State.FAILED
    assert retained <= engine.completed
    assert all(engine.data.eq_active[index] for index in retained_ids)

    engine.remove_obstacle(barrier)
    assert not engine.obstacles.active
    assert engine.data.geom("obstacle_0").xpos[2]<0


def test_obstacle_changes_clear_active_paths_and_reject_overlaps():
    engine=Engine(load_shape("cross"))
    advance(engine,lambda:all(task.path for task in engine.tasks.values()))
    with pytest.raises(ValueError,match="clear of the modules"):
        engine.place_obstacle(engine.robots[1].xy)
    point=np.array([.20,.2])
    engine.place_obstacle(point)
    assert all(task.state==State.PATH_PLANNING and not task.path for task in engine.tasks.values())
    assert len(engine.obstacles.active)==1
    with pytest.raises(ValueError,match="space between"):
        engine.place_obstacle(point)
    engine.clear_obstacles()
    assert not engine.obstacles.active
    assert all(task.state==State.PATH_PLANNING for task in engine.tasks.values())


@pytest.mark.parametrize("orthographic",[0,1])
def test_pointer_unprojects_the_rendered_arena(orthographic):
    engine=Engine(load_shape("cross"))
    camera=mujoco.MjvCamera()
    camera.lookat[:]=(.11,-.17,0.)
    camera.distance=1.
    camera.azimuth=90.
    camera.elevation=-89.99
    camera.orthographic=orthographic
    scene=mujoco.MjvScene(engine.model,maxgeom=4000)
    mujoco.mjv_updateScene(engine.model,engine.data,mujoco.MjvOption(),None,camera,mujoco.mjtCatBit.mjCAT_ALL,scene)
    eye=mujoco.mjv_averageCamera(*scene.camera)
    np.testing.assert_allclose(floor_point(eye,500,400,1000,800),(.11,-.17),atol=1e-4)
    assert floor_point(eye,600,400,1000,800)[0]>.11
