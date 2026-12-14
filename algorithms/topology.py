from dataclasses import dataclass
from math import cos, sin, pi, atan2
import networkx as nx
import numpy as np
from models.module import FACE_YAW


@dataclass(frozen=True)
class Connection:
    mover: int
    face: str
    target: int
    target_face: str

    @property
    def ports(self):
        return (self.mover, self.face), (self.target, self.target_face)


def layout(stages, spacing):
    tree = nx.DiGraph()
    tree.add_node(0)
    used = set()
    for stage in stages:
        existing = set(tree)
        for edge in stage:
            if edge.target not in existing or edge.mover in tree or any(port in used for port in edge.ports):
                raise ValueError(f"Invalid parent, scheduling order or occupied connector: {edge}")
            tree.add_edge(edge.target, edge.mover, connection=edge)
            used.update(edge.ports)
    if not nx.is_arborescence(tree):
        raise ValueError("Target topology must be a rooted tree")
    poses = {0: np.zeros(3)}
    for parent, child in nx.bfs_edges(tree, 0):
        edge = tree.edges[parent,child]["connection"]
        x,y,yaw = poses[parent]
        direction = yaw + FACE_YAW[edge.target_face]
        rotation = direction + pi - FACE_YAW[edge.face]
        poses[child] = np.array([x+spacing*cos(direction), y+spacing*sin(direction), wrap(rotation)])
    return tree, poses


def wrap(angle):
    return atan2(sin(angle),cos(angle))
