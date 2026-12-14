import csv
import json

from simulation.engine import Engine


def run(config, sequential=False, auto_failure=False, disabled=()):
    engine = Engine(config,sequential,auto_failure,disabled)
    while not engine.finished and not engine.stopped:
        engine.step()
    return engine


def write_metrics(engine, directory, label):
    directory.mkdir(exist_ok=True,parents=True)
    metric = {
        "mode": label,
        "success": engine.finished,
        "sim_seconds": round(engine.elapsed,3),
        "distance_m": round(sum(engine.distance.values()),4),
        "verified_welds": len(engine.completed),
        "goal_welds": engine.goal,
        "retries": engine.retries,
        "parallel_operations": engine.parallel_operations,
        "offline": " ".join(map(str,sorted(engine.failed))),
        "assignment_m": round(engine.assignment_cost,4),
        "tip_rise_m": "" if engine.tip_rise is None else round(engine.tip_rise,4),
    }
    with (directory / f"{label}.csv").open("w",newline="") as stream:
        writer = csv.DictWriter(stream,fieldnames=metric.keys())
        writer.writeheader()
        writer.writerow(metric)
    with (directory / f"{label}_events.json").open("w") as stream:
        json.dump(engine.events,stream,indent=2)
    return metric
