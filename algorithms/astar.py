from heapq import heappop, heappush
from itertools import product
from math import hypot
import numpy as np

STEPS = tuple((i,j) for i,j in product((-1,0,1), repeat=2) if (i,j) != (0,0))


class Grid:
    def __init__(self, resolution, extent, obstacles):
        self.resolution = resolution
        self.extent = extent
        self.obstacles = tuple(obstacles)
        self.centers = np.array([center for center, _ in obstacles], dtype=float).reshape((-1, 2))
        self.radii2 = np.square([radius for _, radius in obstacles])

    def clear(self, start, end):
        if np.max(np.abs(end)) > self.extent:
            return False
        displacement = end-start
        offsets = self.centers-start
        projection = np.clip((offsets @ displacement) / max(1e-16, float(displacement @ displacement)),0,1)
        distances2 = np.square(offsets-projection[:,None]*displacement).sum(axis=1)
        return bool(np.all(distances2 >= self.radii2))

    def search(self, start, goal):
        if not self.clear(goal,goal):
            return []
        if self.clear(start, goal):
            return [goal]
        step = self.resolution
        limit = int(self.extent / step)
        initial = tuple(np.round(start / step).astype(int))
        def point(node):
            return np.asarray(node, dtype=float)*step
        # The actual start is a graph vertex even when it sits between grid cells.
        def position(node):
            return start if node == initial else point(node)
        cost = {initial: 0.}
        came_from = {}
        front = [(float(np.linalg.norm(start-goal)),0.,initial)]
        while front:
            _, current_cost, node = heappop(front)
            if current_cost > cost[node]:
                continue
            current = position(node)
            if self.clear(current,goal):
                chain = [goal]
                while node != initial:
                    chain.append(position(node))
                    node = came_from[node]
                return list(reversed(chain))
            for dx,dy in STEPS:
                key = node[0]+dx,node[1]+dy
                if max(abs(key[0]),abs(key[1])) > limit:
                    continue
                neighbor = position(key)
                length = current_cost + float(np.linalg.norm(neighbor-current))
                if length >= cost.get(key,float("inf")) or not self.clear(current,neighbor):
                    continue
                cost[key] = length
                came_from[key] = node
                heappush(front,(length+hypot(*(neighbor-goal)),length,key))
        return []
