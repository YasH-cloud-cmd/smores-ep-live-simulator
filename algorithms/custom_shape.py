from collections import deque
from functools import lru_cache

GRID_RADIUS = 3
ANCHOR = (0, 0)
# Absolute directions in the root module's plane.
DIRECTIONS = ((1, 0, 0), (0, 1, 1), (-1, 0, 2), (0, -1, 3))
FACES = "TLBR"


def custom_stages(cells, capacity):
    """Plan a connector tree for the painted footprint."""
    tiles = frozenset(cells)
    if ANCHOR not in tiles or not 2 <= len(tiles) <= capacity:
        raise ValueError(f"Draw 2 to {capacity} tiles including the center anchor.")
    if any(max(abs(x), abs(y)) > GRID_RADIUS for x, y in tiles):
        raise ValueError("Draw within the grid.")

    connected, frontier = {ANCHOR}, deque([ANCHOR])
    while frontier:
        x, y = frontier.popleft()
        for dx, dy, _ in DIRECTIONS:
            neighbor = (x+dx, y+dy)
            if neighbor in tiles and neighbor not in connected:
                connected.add(neighbor)
                frontier.append(neighbor)
    if connected != tiles:
        raise ValueError("Connect every tile to the center along tile edges.")

    @lru_cache(maxsize=None)
    def order(assembled):
        if assembled == tiles:
            return ()
        candidates = []
        for x,y in assembled:
            for dx,dy,direction in DIRECTIONS:
                child = (x+dx,y+dy)
                if child in tiles and child not in assembled and (x+2*dx,y+2*dy) not in assembled:
                    candidates.append(((x,y),child,direction))
        # Build along a row when possible, so the chassis can approach compact
        # patterns along the same axis before the next row crowds the lane.
        candidates.sort(key=lambda edge:(edge[2]%2,sum(map(abs,edge[0])),edge[0],edge[2]))
        for parent,child,direction in candidates:
            remainder = order(assembled | {child})
            if remainder is not None:
                return ((parent,child,direction),*remainder)
        return None

    sequence = order(frozenset({ANCHOR}))
    if sequence is None:
        raise ValueError("This footprint leaves no straight-in docking order. Open a docking lane.")

    roles, headings, stages = {ANCHOR:0}, {ANCHOR:0}, []
    for parent,child,direction in sequence:
        target_face = FACES[(direction-headings[parent])%4]
        # Point the joining chassis along the docking lane and use its front or rear port.
        moving_face = "T" if direction==2 else "B"
        headings[child] = (direction + (2 if moving_face=="T" else 0))%4
        roles[child] = len(roles)
        stages.append([[roles[child],moving_face,roles[parent],target_face]])
    return stages


def custom_config(config, cells):
    scenario = config["scenario"]
    tiles = sorted(cells)
    stages = custom_stages(tiles,len(scenario["modules"]))
    # A drawn footprint is exact. An unavailable tile stays visible as a blocked target.
    new_scenario = {
        "name": "Custom shape",
        "modules": scenario["modules"],
        "root_module": scenario["root_module"],
        "stages": stages,
        "custom_cells": tiles,
        "fallback_targets": {len(tiles):list(range(len(tiles)))},
    }
    if "weld_faces" in scenario:
        new_scenario["weld_faces"] = scenario["weld_faces"]
    return {**config,"id":"shape_custom","scenario":new_scenario}
