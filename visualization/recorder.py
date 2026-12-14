from pathlib import Path
import math

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import networkx as nx
import numpy as np

from models.module import COLORS


def figures(engine, directory: Path, label: str):
    directory.mkdir(exist_ok=True,parents=True)
    fig,(routes,graph) = plt.subplots(1,2,figsize=(12,5),layout="constrained")
    for index, trail in engine.trails.items():
        color = tuple(map(float,COLORS[index%len(COLORS)].split()))
        path = np.asarray(trail)
        routes.plot(*path.T,lw=1.8,color=color)
        routes.scatter(*path[0],s=55,c=[color])
        routes.annotate(f"R{index}",path[0], xytext=(6,3),textcoords="offset points")
    start = {r["id"]:(r["x"],r["y"]) for r in engine.scenario["modules"]}
    for role,index in engine.initial_mapping.items():
        xy = engine.targets[role][:2]
        routes.plot([start[index][0],xy[0]],[start[index][1],xy[1]],ls=":",color=".5",lw=.75)
        routes.scatter(*xy,marker="x",c=".24")
    routes.set(title="Wheel-driven trajectories and assignment", xlabel="X (m)", ylabel="Y (m)",aspect="equal")
    routes.grid(alpha=.25)
    connection_graph = nx.DiGraph()
    connection_graph.add_nodes_from(engine.mapping.values())
    connection_graph.add_edges_from((e.target,e.mover,{"ports":f"{e.target_face} / {e.face}"}) for e in engine.completed)
    xy = {index:engine.relative_targets[role][:2] for role,index in engine.mapping.items()}
    xy.update({i:engine.robots[i].xy for i in connection_graph if i not in xy})
    nx.draw_networkx(connection_graph,xy,ax=graph,node_color="#b4dfdb",edge_color="#32766e",
                     labels={i:f"R{i}" for i in xy},node_size=650,arrows=True)
    nx.draw_networkx_edge_labels(connection_graph,xy,nx.get_edge_attributes(connection_graph,"ports"),ax=graph,font_size=8)
    graph.set_title(f"Verified topology   |   {len(engine.completed)} welds")
    graph.axis("off")
    fig.savefig(directory/f"{label}_trajectories_topology.png",dpi=160)
    plt.close(fig)


def comparison(metrics, directory):
    fig,axes = plt.subplots(1,2,figsize=(9,4),layout="constrained")
    labels = [row["mode"].title() for row in metrics]
    for ax,key,title,units in zip(axes,("sim_seconds","distance_m"),("Assembly time","Wheel-driven travel"),("s","m")):
        bars = ax.bar(labels,[row[key] for row in metrics],color=["#127d77","#71839b"],width=.52)
        ax.bar_label(bars,fmt="%.2f")
        ax.set(title=title,ylabel=units)
        ax.margins(y=.22)
        ax.grid(axis="y",alpha=.22)
        ax.set_axisbelow(True)
    fig.savefig(directory/"assembly_comparison.png",dpi=160)
    plt.close(fig)
