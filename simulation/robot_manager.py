from dataclasses import dataclass
from math import atan2
import mujoco
import numpy as np


@dataclass
class Robot:
    index: int
    model: mujoco.MjModel
    data: mujoco.MjData
    radius: float
    track: float

    def __post_init__(self):
        prefix = f"r{self.index}"
        self.body = self.model.body(prefix).id
        self.actuators = np.array([self.model.actuator(prefix+"_"+name).id for name in ("wheel_L","wheel_R","pan","tilt")])
        self.sites = {face: self.model.site(f"{prefix}_{face}").id for face in "LRTB"}
        self.articulation_dofs = np.array([self.model.joint(f"{prefix}_{name}").dofadr[0] for name in ("pan","tilt")])
        self.weld_sites = {face: self.model.site(f"{prefix}_{face}_weld").id for face in "LRTB"}

    @property
    def xy(self):
        return self.data.xpos[self.body,:2]

    @property
    def yaw(self):
        mat = self.data.xmat[self.body]
        return atan2(mat[3],mat[0])

    def site(self, face):
        site = self.sites[face]
        return self.data.site_xpos[site], self.data.site_xmat[site].reshape(3,3)

    def velocity(self, face):
        result = np.zeros(6)
        mujoco.mj_objectVelocity(self.model,self.data,mujoco.mjtObj.mjOBJ_SITE,self.sites[face],result,0)
        return result[3:]

    def drive(self, linear=0., angular=0.):
        turning = angular*self.track/2
        self.data.ctrl[self.actuators[:2]] = np.array([linear-turning,linear+turning])/self.radius

    def articulate(self, pan=0., tilt=0.):
        self.data.ctrl[self.actuators[2:]] = (pan,tilt)

    def disable(self):
        self.drive()
        self.articulate()
        # Zero gain and bias disable actuation while leaving the physical joints intact.
        self.model.actuator_gainprm[self.actuators] = 0
        self.model.actuator_biasprm[self.actuators] = 0
