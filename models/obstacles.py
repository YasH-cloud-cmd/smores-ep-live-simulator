import numpy as np

COUNT = 8
RADIUS = .042
HEIGHT = .045
PARKED = (0.,0.,-2.)


class ArenaObstacles:
    def __init__(self, model, data):
        self.data = data
        self.ids = [int(model.body(f"barrier_{i}").mocapid[0]) for i in range(COUNT)]
        self.active = {}

    def place(self, point, extent, robot_positions):
        point = np.asarray(point,dtype=float)
        if point.shape != (2,) or not np.all(np.isfinite(point)) or np.max(np.abs(point)) > extent-RADIUS-.015:
            raise ValueError("Click inside the arena to place an obstacle")
        if any(np.linalg.norm(point-other) < RADIUS+.063 for other in robot_positions):
            raise ValueError("Place the obstacle clear of the modules")
        if any(np.linalg.norm(point-other) < 2*RADIUS+.009 for other in self.active.values()):
            raise ValueError("Leave space between obstacles")
        slot = next((slot for slot in self.ids if slot not in self.active),None)
        if slot is None:
            raise ValueError(f"The arena supports {COUNT} obstacles. Remove one first.")
        self.active[slot] = point.copy()
        self.data.mocap_pos[slot] = (*point, HEIGHT/2)

    def remove(self, point):
        if self.active:
            slot = min(self.active,key=lambda item:np.linalg.norm(self.active[item]-point))
            if np.linalg.norm(self.active[slot]-point) <= RADIUS+.02:
                self.data.mocap_pos[slot] = PARKED
                del self.active[slot]
                return True
        return False

    def clear(self):
        self.data.mocap_pos[self.ids] = PARKED
        self.active.clear()
