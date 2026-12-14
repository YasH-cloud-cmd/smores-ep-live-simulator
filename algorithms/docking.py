from math import atan2, cos, pi
import mujoco
import numpy as np
from algorithms.topology import wrap
from models.generator import weld_name
from models.module import FACE_YAW


def geometry(edge, mover, target, offset):
    point, matrix = target.site(edge.target_face)
    normal = matrix[:2,0].copy()
    normal /= np.linalg.norm(normal)
    outward = atan2(normal[1], normal[0])
    yaw = wrap(outward+pi-FACE_YAW[edge.face])
    return point[:2] + normal * offset, normal, yaw


class Docking:
    def __init__(self, model, data, robots, tuning):
        self.model, self.data, self.robots, self.tuning = model,data,robots,tuning
        self.occupied = set()
        self.original_frames = model.site_quat.copy()
        # MuJoCo's weld record stores the angular residual scale in entry 10.
        self.torque_scale = model.eq_data[:,10]
        self.softness = (model.eq_solref.copy(), model.eq_solimp.copy(), self.torque_scale.copy())
        self.welds = {}

    def reset(self):
        self.occupied.clear()
        self.welds.clear()
        self.model.site_quat[:] = self.original_frames
        self.model.eq_solref[:], self.model.eq_solimp[:], self.torque_scale[:] = self.softness

    def prepare_load(self, parameters):
        active = list(self.welds.values())
        self.model.eq_solref[active] = parameters["loaded_solref"]
        self.model.eq_solimp[active] = parameters["loaded_solimp"]
        self.torque_scale[active] = parameters["loaded_torquescale"]

    def measure(self, edge):
        mover, target = self.robots[edge.mover], self.robots[edge.target]
        point, frame = mover.site(edge.face)
        other, other_frame = target.site(edge.target_face)
        gap = np.linalg.norm(point-other)
        cosine = float(np.clip(-frame[:,0] @ other_frame[:,0],-1,1))
        speed = np.linalg.norm(mover.velocity(edge.face)-target.velocity(edge.target_face))
        return float(gap),cosine,float(speed)

    def compatible(self, edge):
        return edge.mover != edge.target and not any(port in self.occupied for port in edge.ports)

    def activate(self, edge):
        if not self.compatible(edge):
            return False
        tuning = self.tuning
        gap, cosine, speed = self.measure(edge)
        if gap > tuning["capture_distance"] or cosine < cos(tuning["capture_angle"]) or speed > tuning["capture_speed"]:
            return False
        eq = self.model.equality(weld_name(edge.mover,edge.face,edge.target,edge.target_face)).id
        mover, target = self.robots[edge.mover], self.robots[edge.target]
        _, moving_frame = mover.site(edge.face)
        _, target_frame = target.site(edge.target_face)
        # The rings have no rotational key. Clock the target weld frame about its own
        # normal based on where the two rings engaged. Site positions stay fixed.
        axis = target_frame[:,0]
        tangent = moving_frame[:,1] - axis*(axis@moving_frame[:,1])
        tangent /= np.linalg.norm(tangent)
        target_world = np.column_stack((axis,tangent,np.cross(axis,tangent)))
        # Set both weld frames to the same handed convention, with opposite face normals.
        target_site = target.weld_sites[edge.target_face]
        mover_site = mover.weld_sites[edge.face]
        self._frame(target_site,target_world)
        self._frame(mover_site,np.column_stack((-moving_frame[:,0],moving_frame[:,1],-moving_frame[:,2])))
        self.data.eq_active[eq] = True
        self.occupied.update(edge.ports)
        self.welds[edge] = eq
        return True

    def _frame(self, site, world_frame):
        parent = self.model.site_bodyid[site]
        local = self.data.xmat[parent].reshape(3,3).T @ world_frame
        mujoco.mju_mat2Quat(self.model.site_quat[site],local.reshape(9).copy())

    def confirmed(self, edge):
        gap, cosine, _ = self.measure(edge)
        return (bool(self.data.eq_active[self.welds[edge]]) and gap < self.tuning["capture_distance"]*.7
                and cosine > cos(self.tuning["capture_angle"]*1.5))

    def disconnect(self, edge):
        eq = self.welds.pop(edge)
        self.data.eq_active[eq] = False
        self.model.eq_solref[eq],self.model.eq_solimp[eq],self.torque_scale[eq] = (array[eq] for array in self.softness)
        self.occupied.difference_update(edge.ports)
        for robot, face in edge.ports:
            site = self.robots[robot].weld_sites[face]
            self.model.site_quat[site] = self.original_frames[site]
