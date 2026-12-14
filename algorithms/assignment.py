import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial.distance import cdist


def assign(positions, targets, pinned, excluded=()):
    roles = sorted(targets.keys() - pinned.keys())
    robots = sorted(positions.keys() - set(pinned.values()) - set(excluded))
    if len(roles) > len(robots):
        raise ValueError("Too few available modules for the target")
    mapping = dict(pinned)
    if not roles:
        return mapping, 0.
    costs = cdist([targets[role][:2] for role in roles], [positions[robot][:2] for robot in robots])
    rows, cols = linear_sum_assignment(costs)
    mapping.update((roles[row],robots[col]) for row,col in zip(rows,cols))
    return mapping, float(costs[rows,cols].sum())
