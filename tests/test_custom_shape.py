import numpy as np
import pytest

from algorithms.custom_shape import custom_config,custom_stages
from config import load,load_shape
from simulation.engine import Engine
from visualization.viewer import Viewer

DRAWING = {(0,0),(-1,0),(1,0),(0,1),(0,2),(1,2)}



def advance(engine, condition, seconds=55):
    deadline = engine.data.time+seconds
    while not condition() and not engine.stopped and engine.data.time<deadline:
        engine.step()
    assert condition(),engine.event_message


def test_grid_validation_and_exact_footprint():
    with pytest.raises(ValueError,match="along tile edges"):
        custom_stages({(0,0),(1,1)},9)
    with pytest.raises(ValueError,match="including the center"):
        custom_stages({(1,0),(2,0)},9)
    with pytest.raises(ValueError,match="Draw 2 to 5"):
        custom_stages(DRAWING,5)
    engine = Engine(custom_config(load_shape("cross"),DRAWING))
    positions = {tuple(np.rint(pose[:2]/(2*engine.offset)).astype(int))
                 for pose in engine.relative_targets.values()}
    assert positions == DRAWING
    assert engine.goal == len(DRAWING)-1


def test_drawn_shape_reconfigures_in_place_with_obstacle_and_power_change(tmp_path):
    engine = Engine(load_shape("cross"))
    advance(engine,lambda:engine.finished)
    viewer = Viewer(engine,tmp_path)
    viewer.dashboard.render(engine,930,viewer.selected,False,False,engine.config["id"])
    viewer.perform(*viewer.dashboard.hit(309,196))
    assert viewer.editor.open
    for x,y in DRAWING-{(0,0)}:
        viewer.editor.click(viewer.editor.grid_left+(x+3)*40+10,
                            viewer.editor.grid_top+(3-y)*40+10,9)
    engine.place_obstacle((.18,-.16))
    time,qpos = engine.data.time,engine.data.qpos.copy()
    viewer.build_custom()
    assert not viewer.editor.open
    assert viewer.engine is engine
    assert engine.data.time == time
    np.testing.assert_array_equal(engine.data.qpos,qpos)
    assert len(engine.obstacles.active)==1
    assert engine.transition
    viewer.perform("power",6)
    advance(engine,lambda:engine.finished)
    assert 6 in engine.failed
    assert len(engine.target_welds)==len(DRAWING)-1
    assert len(engine.obstacles.active)==1
    viewer.perform("obstacle","clear")
    assert not engine.obstacles.active
    viewer.perform("power",6)
    assert 6 not in engine.failed


def test_custom_target_uses_current_research_fleet_without_spawning_modules():
    engine=Engine(load("original_7_modules"))
    engine.step()
    original_model,elapsed=engine.model,engine.data.time
    assert engine.set_shape(custom_config(engine.config,{(0,0),(1,0),(1,1)}))
    assert engine.model is original_model
    assert engine.data.time==elapsed
    assert len(engine.robots)==7
    advance(engine,lambda:engine.finished)
    assert len(engine.target_welds)==2
