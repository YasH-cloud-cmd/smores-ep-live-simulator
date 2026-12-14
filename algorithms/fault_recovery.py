import networkx as nx
from algorithms.assignment import assign


def reallocate(tree, targets, previous, positions, disabled, connections, fallback_targets, *, active=None):
    attached = {index for edge in connections for index in (edge.mover,edge.target)}
    pinned = {role:index for role,index in previous.items() if role == 0 or index in attached}
    # Welded modules can remain passive members of the shape. A powered mover
    # handles the approach and capture even when its target is powered off.
    capacity = min(len(tree),len(positions) - len(disabled - attached))
    if capacity < min(fallback_targets):
        raise ValueError(f"Need {min(fallback_targets)} modules for this shape. {capacity} available to build it.")
    remaining = tree.copy()
    preferred = set(fallback_targets[max(size for size in fallback_targets if size <= capacity)])
    while len(remaining) > capacity:
        leaves = sorted((node for node in remaining if remaining.out_degree(node) == 0 and node not in pinned),
                        key=lambda node: (node in preferred, -node))
        if not leaves:
            raise ValueError("A feasible fallback would require detaching a welded module")
        remaining.remove_node(leaves[0])
    if not nx.is_arborescence(remaining) or not pinned.keys() <= remaining.nodes:
        raise ValueError("Fallback does not form a connected tree with all existing welds")
    stable = {role:index for role,index in (active or {}).items() if role in remaining and role not in pinned
              and index not in disabled and index not in pinned.values()}
    return assign(positions,{role:targets[role] for role in remaining},{**pinned,**stable},disabled)
