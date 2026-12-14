import numpy as np
from algorithms.astar import Grid
from models.obstacles import RADIUS

OBSTACLE_CLEARANCE = RADIUS+.062


def route(start, goal, positions, config, extent, barriers=()):
    clearance = config["inflated_radius"]
    obstacles = []
    for center in positions:
        # Allow escape from a close starting neighbor without allowing the route to close the gap.
        radius = min(clearance, max(.023, np.linalg.norm(center-start)-.003))
        obstacles.append((center,radius))
    for center in barriers:
        obstacles.append((center,min(OBSTACLE_CLEARANCE,max(.025,np.linalg.norm(center-start)-.002))))
    for resolution in (config["grid"],config["refined_grid"]):
        path = Grid(resolution, extent-.05, obstacles).search(start,goal)
        if path:
            return path
    return []


def route_conflict(start, velocity, neighbor, other_velocity, clearance, horizon=.62):
    separation = neighbor-start
    relative = other_velocity-velocity
    when = np.clip(-np.dot(separation,relative)/max(float(relative @ relative),1e-9),0,horizon)
    return when > .005 and np.linalg.norm(separation+relative*when) < clearance


def clear_barriers(start, goal, barriers, clearance=OBSTACLE_CLEARANCE):
    if not barriers:
        return True
    segment = goal-start
    length2 = max(float(segment@segment),1e-10)
    return all(np.linalg.norm(center-start-np.clip((center-start)@segment/length2,0,1)*segment) >= clearance
               for center in barriers)
