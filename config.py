from pathlib import Path
import math
import yaml
import networkx as nx

from algorithms.topology import Connection, layout
from models.module import FACE_YAW

BASE = Path(__file__).resolve().parent
CONFIGS = BASE / "configs"


def read(name, keys):
    path = CONFIGS / f"{name}.yaml"
    data = yaml.safe_load(path.read_text())
    if not isinstance(data, dict) or set(keys) - data.keys():
        raise ValueError(f"{path.name} requires {', '.join(keys)}")
    return data


def positive(section, keys):
    for key in keys:
        value = section.get(key)
        if type(value) not in (int,float) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"{key} must be finite and positive")


def shape_catalog():
    return read("shapes",("fleet","shapes"))


def load_shape(name):
    catalog = shape_catalog()
    shape = catalog["shapes"][name]
    stages = shape["stages"]
    count = sum(map(len,stages))+1
    scenario = {
        "name": shape["name"],
        "modules": catalog["fleet"],
        "root_module": 1,
        "stages": stages,
        "weld_faces": {tuple((face,target_face)) for entry in catalog["shapes"].values()
                       for stage in entry["stages"] for _,face,_,target_face in stage},
        "fallback_targets": {size:list(range(size)) for size in range(shape["minimum"],count+1)},
    }
    return load(f"shape_{name}",scenario)


def load(name, scenario=None):
    config = {
        "simulation": read("simulation", ("timestep", "control_hz", "max_time", "seed")),
        "environment": read("environment", ("half_extent", "gravity", "floor_friction", "grid")),
        "visualization": read("visualization", ("width", "height", "fps")),
        "planning": read("planning", ("grid", "refined_grid", "inflated_radius", "staging_distance", "cruise_speed", "dock_speed", "retry_seconds")),
        "communication": read("communication", ("enabled", "publish_hz", "namespace")),
        "robot": read("robots/smores_ep", ("name", "size", "size_source", "components")),
        "id": name,
        "scenario": scenario if scenario is not None else read(f"scenarios/{name}", ("name", "modules", "root_module", "expected_assignment", "stages")),
    }
    for section in ("environment", "visualization", "planning"):
        positive(config[section], config[section])
    positive(config["simulation"], ("timestep", "control_hz", "max_time"))
    positive(config["communication"], ("publish_hz",))
    positive(config["robot"], ("size",))
    parts = config["components"] = {}
    for part in config["robot"]["components"]:
        item = read(f"components/{part}", ("name", "type", "dimensions", "mass", "operating", "mujoco", "constraints", "interfaces", "values_source"))
        positive(item, ("mass",))
        if len(item["dimensions"]) != 3 or any(not math.isfinite(d) or d <= 0 for d in item["dimensions"]):
            raise ValueError(f"Invalid dimensions for {part}")
        parts[part] = item
    modules = config["scenario"]["modules"]
    ids = [row["id"] for row in modules]
    if len(set(ids)) != len(ids) or config["scenario"]["root_module"] not in ids:
        raise ValueError("Module IDs must be unique and include the physical root")
    extent = config["environment"]["half_extent"]
    for row in modules:
        if not all(math.isfinite(row[key]) for key in ("x", "y", "theta")) or max(abs(row["x"]), abs(row["y"])) >= extent:
            raise ValueError(f"Invalid initial pose for module {row['id']}")
    scenario = config["scenario"]
    for stage in scenario["stages"]:
        for _,face,_,target_face in stage:
            if face not in FACE_YAW or target_face not in FACE_YAW:
                raise ValueError("Connection uses an unknown docking face")
    connectors = parts["connectors"]["operating"]
    positive(connectors, ("offset","capture_distance","capture_angle","capture_speed","confirmation_time"))
    stages = [[Connection(*edge) for edge in stage] for stage in scenario["stages"]]
    tree, _ = layout(stages,2*connectors["offset"])
    reference = scenario.get("expected_assignment")
    if reference is not None and (set(tree) != reference.keys() or set(ids) != set(reference.values())):
        raise ValueError("Reference assignment must cover exactly the roles and physical module IDs")
    for count,roles in scenario.get("fallback_targets",{}).items():
        if count != len(set(roles)) or 0 not in roles or not set(roles) <= tree.nodes:
            raise ValueError(f"Invalid fallback target for {count} modules")
        if not nx.is_arborescence(tree.subgraph(roles)):
            raise ValueError(f"Fallback target of size {count} must be a rooted tree")
    articulation = scenario.get("articulation")
    if articulation:
        positive(articulation,("duration","minimum_rise"))
        limit = math.radians(parts["joints"]["operating"]["tilt_limit_deg"])
        for command in articulation["commands"]:
            positive(command,("ramp",))
            if command["role"] not in tree or abs(command["tilt"]) > limit or command["start"]<0:
                raise ValueError(f"Invalid articulation command for role {command['role']}")
        if articulation["terminal_role"] not in tree:
            raise ValueError("Unknown terminal role in articulation check")
    return config
