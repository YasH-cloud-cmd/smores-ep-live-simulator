from math import atan2, cos
import numpy as np
from algorithms.topology import wrap


def turn(angle, gain=6.0, limit=4.8):
    return float(np.clip(gain*wrap(angle),-limit,limit))


def drive_to(position, yaw, point, speed):
    delta = point-position
    heading = wrap(atan2(delta[1],delta[0])-yaw)
    velocity = min(speed, 2.7*float(np.linalg.norm(delta))) * max(0.,cos(heading))**3 if abs(heading) < .38 else 0.
    return velocity,turn(heading)
