import mujoco
import numpy as np

from config import load
from simulation.engine import Engine
from algorithms.topology import wrap


def test_drive_and_steering_from_motor_actuation():
    config=load("original_7_modules")
    config["scenario"].update(modules=[dict(id=1,x=0.,y=0.,theta=0.)],stages=[],expected_assignment={0:1})
    config["scenario"].pop("articulation")
    engine=Engine(config)
    robot=engine.robots[1]
    robot.drive(.12,0.)
    for _ in range(400):
        mujoco.mj_step(engine.model,engine.data)
    assert robot.xy[0] > .095 and abs(robot.xy[1]) < .007
    assert abs(wrap(robot.yaw)) < .06
    assert engine.data.ncon > 0
    robot.drive(0.,1.3)
    for _ in range(720):
        mujoco.mj_step(engine.model,engine.data)
    assert wrap(robot.yaw) > .9
    robot.drive()
    robot.articulate(pan=.6,tilt=.3)
    for _ in range(400):
        mujoco.mj_step(engine.model,engine.data)
    np.testing.assert_allclose(engine.data.joint("r1_pan").qpos,.6,atol=.07)
    np.testing.assert_allclose(engine.data.joint("r1_tilt").qpos,.3,atol=.08)
