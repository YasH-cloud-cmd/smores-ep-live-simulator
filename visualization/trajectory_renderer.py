from math import cos, pi, sin
import mujoco as mj
import numpy as np

from models.module import COLORS


def rgb(index):
    return tuple(map(float,COLORS[index%len(COLORS)].split()))


def next_geom(scene, kind, pos, size, rgba):
    if scene.ngeom >= scene.maxgeom:
        return None
    geom = scene.geoms[scene.ngeom]
    scene.ngeom += 1
    mj.mjv_initGeom(geom,kind,np.array(size,dtype=float),np.array(pos,dtype=float),np.eye(3).flatten(),
                    np.array(rgba,dtype=np.float32))
    geom.category = mj.mjtCatBit.mjCAT_DECOR
    geom.castshadow = 0
    return geom


def line(scene, start, end, radius, color):
    geom = next_geom(scene,mj.mjtGeom.mjGEOM_CAPSULE,start,(radius,radius,radius),color)
    if geom is not None:
        mj.mjv_connector(geom,mj.mjtGeom.mjGEOM_CAPSULE,radius,np.asarray(start,dtype=float),np.asarray(end,dtype=float))
        geom.castshadow = 0


def floor_line(scene, points, radius, color, height=.003):
    for first,second in zip(points,points[1:]):
        if np.linalg.norm(np.asarray(first)-second) > .0005:
            line(scene,(*first,height),(*second,height),radius,color)


def ring(scene, xy, radius, color, width=.001,w=24):
    points = [xy+radius*np.array([cos(2*pi*i/w),sin(2*pi*i/w)]) for i in range(w+1)]
    floor_line(scene,points,width,color,.002)


def overlay(scene, engine, selected, show_paths):
    if show_paths:
        if engine.retreat is not None:
            task = engine.retreat
            floor_line(scene,[engine.robots[task.mover].xy,task.point],.00145,(1.,.65,.25,1.),.004)
        for index, robot in engine.robots.items():
            color = rgb(index)
            trail = engine.trails[index]
            floor_line(scene,trail[::max(1,len(trail)//48)]+[trail[-1]],.00085,(*color,.48))
            task = engine.tasks.get(index)
            if task and task.path:
                floor_line(scene,[robot.xy,*task.path],.00145,(*color,.92),.004)
        if not engine.finished:
            for role in engine.mapping:
                pose = engine.targets[role]
                ring(scene,pose[:2],.033,(.51,.85,.76,.32),.0008,12)
    for index,robot in engine.robots.items():
        body = engine.data.xpos[robot.body]
        state = engine.state(index)
        if state == "FAILED":
            ring(scene,robot.xy,.047,(.97,.25,.28,.95),.0022)
        if index == selected:
            ring(scene,robot.xy,.051,(.98,.83,.42,.9),.0014)
        if state in ("FAILED","DOCKED") or index in engine.tasks:
            tint = (.97,.25,.28) if state == "FAILED" else (.28,.93,.67) if state == "DOCKED" else (.99,.82,.39)
            next_geom(scene,mj.mjtGeom.mjGEOM_SPHERE,body+[.017,0,.036],(.004,.004,.004),(*tint,1))
        marker = next_geom(scene,mj.mjtGeom.mjGEOM_SPHERE,body+[0,0,.064],(.0008,.0008,.0008),(*rgb(index),1))
        if marker is not None:
            marker.label = f"R{index}"
    for edge in engine.completed:
        point = engine.robots[edge.mover].site(edge.face)[0]
        next_geom(scene,mj.mjtGeom.mjGEOM_SPHERE,point+[0,0,.025],(.005,.005,.005),(.31,.94,.67,1))
    anchor=np.array([.45,-.51,.004])
    for dx,dy,color,label in ((.091,0,(1,.42,.41,1),"X"),(0,.091,(.38,.87,.62,1),"Y")):
        tip = anchor+np.array([dx,dy,0])
        line(scene,anchor,tip,.0018,color)
        geom = next_geom(scene,mj.mjtGeom.mjGEOM_SPHERE,tip,(.0032,.0032,.0032),color)
        if geom is not None:
            geom.label = label
