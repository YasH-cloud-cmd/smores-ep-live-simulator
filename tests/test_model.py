from math import pi
import mujoco
import numpy as np
import pytest

from config import load
from models.generator import generate


@pytest.mark.parametrize("scenario, count", [("original_7_modules",7),("fault_recovery",7),("holonomic_9_modules",9),("rc_car_7_modules",7)])
def test_generated_models(scenario,count):
    config = load(scenario)
    model = mujoco.MjModel.from_xml_string(generate(config))
    assert model.nu == count*4
    assert np.count_nonzero(model.eq_active0) == 0
    for row in config["scenario"]["modules"]:
        prefix = f"r{row['id']}"
        np.testing.assert_allclose(model.body(prefix).pos[:2],[row["x"],row["y"]])
        for suffix in ("wheel_L","wheel_R","pan"):
            assert not model.joint(f"{prefix}_{suffix}").limited[0]
        np.testing.assert_allclose(model.joint(f"{prefix}_tilt").range,[-pi/2,pi/2])
        for face in "LRTB":
            np.testing.assert_allclose(np.linalg.norm(model.site(f"{prefix}_{face}").quat),1)
