from algorithms.topology import Connection


def stages_for(role_stages, mapping, completed=(), sequential=False):
    batches = []
    for stage in role_stages:
        batch = []
        for edge in stage:
            if edge.mover in mapping and edge.target in mapping:
                physical = Connection(mapping[edge.mover],edge.face,mapping[edge.target],edge.target_face)
                if physical not in completed:
                    batch.append(physical)
        if batch:
            batches.extend([[edge] for edge in batch] if sequential else [batch])
    return batches
