

def preserve_and_release(stages, root, welded):
    """Keep the common connector-level subtree and release other welds from the leaves inward."""
    existing = {(edge.target, edge.target_face, edge.face):edge for edge in welded}
    pinned, retained = {0:root}, set()
    for stage in stages:
        for edge in stage:
            key = (pinned.get(edge.target), edge.target_face, edge.face)
            match = existing.get(key)
            if match is not None:
                pinned[edge.mover] = match.mover
                retained.add(match)

    waiting = set(welded) - retained
    release = []
    while waiting:
        parents = {edge.target for edge in waiting}
        leaves = sorted((edge for edge in waiting if edge.mover not in parents),key=lambda edge:edge.mover)
        if not leaves:
            raise ValueError("Welded assembly contains a cycle")
        release.extend(leaves)
        waiting.difference_update(leaves)
    return pinned, release
