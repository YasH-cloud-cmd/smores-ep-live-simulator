from math import cos, sin, pi
from xml.etree.ElementTree import SubElement

COLORS = ("0.26 0.64 0.95", "0.32 0.82 0.72", "1 0.53 0.23", "0.70 0.51 0.95",
          "0.96 0.38 0.54", "0.90 0.76 0.29", "0.34 0.73 0.57", "0.74 0.65 0.88", "0.48 0.78 0.85")
FACE_COLORS = {"L": ".25 .72 .99 1", "R": "1 .59 .22 1", "T": ".28 .86 .63 1", "B": ".79 .54 .98 1"}
FACE_YAW = {"T": 0, "L": pi / 2, "B": pi, "R": -pi / 2}


def vector(values):
    return " ".join(f"{v:.9g}" for v in values)


def add(parent, tag, **attrs):
    return SubElement(parent, tag, {k: str(v) for k, v in attrs.items()})


def geom(body, name, kind, pos, size, rgba, *, mass=0, solid=False, **attrs):
    return add(body, "geom", name=name, type=kind, pos=vector(pos), size=vector(size), rgba=rgba,
               mass=mass, contype=int(solid), conaffinity=int(solid), **attrs)


def connector(body, prefix, face, center):
    yaw = FACE_YAW[face]
    normal = (cos(yaw), sin(yaw), 0)
    side = (-sin(yaw), cos(yaw), 0)
    name = f"{prefix}_{face}"
    add(body, "site", name=name, pos=vector(center), xyaxes=vector((*normal, *side)),
        size=".0015", rgba=FACE_COLORS[face], group="3")
    # Compile a generic local rotation even on T, so MuJoCo does not assume
    # the weld site's rotation always equals its parent body's rotation.
    weld_yaw = yaw + .235
    axes = (cos(weld_yaw),sin(weld_yaw),0,-sin(weld_yaw),cos(weld_yaw),0)
    add(body, "site", name=name+"_weld", pos=vector(center), xyaxes=vector(axes),
        size=".0015", rgba="0 0 0 0", group="3")
    inset = [p - n * .0023 for p, n in zip(center, normal)]
    axisangle = vector((*side, pi / 2))
    geom(body, name+"_flange", "cylinder", inset, (.0185,.0018), ".58 .63 .68 1", axisangle=axisangle)
    geom(body, name+"_plate", "cylinder", [p-n*.001 for p,n in zip(center,normal)], (.014,.001),
         FACE_COLORS[face], axisangle=axisangle)
    for index, angle in enumerate((pi/4,3*pi/4,5*pi/4,7*pi/4)):
        point = [p + a*.009*cos(angle) for p,a in zip(center,side)]
        point[2] += .009*sin(angle)
        geom(body, f"{name}_pole{index}", "cylinder", point, (.003,.00045), ".13 .18 .23 1", axisangle=axisangle)


def build(world, actuators, contact, spec, parts):
    index = spec["id"]
    prefix = f"r{index}"
    wheels = parts["wheels"]["operating"]
    motor = parts["motors"]
    joints = parts["joints"]
    offset = parts["connectors"]["operating"]["offset"]
    radius, track = wheels["radius"], wheels["track"]
    body = add(world, "body", name=prefix, pos=vector((spec["x"],spec["y"],radius+.0003)), euler=vector((0,0,spec["theta"])))
    add(body, "freejoint", name=prefix+"_free")
    geom(body, prefix+"_chassis", "box", (0,0,0), [x/2 for x in parts["chassis"]["dimensions"]],
         ".22 .28 .34 1", mass=parts["chassis"]["mass"], solid=True, material="metal")
    geom(body, prefix+"_panel", "box", (-.002,0,.030), (.025,.023,.0022), COLORS[index%len(COLORS)]+" 1")
    geom(body, prefix+"_controller", "box", (0,0,.026), [.5*x for x in parts["controller"]["dimensions"]],
         vector(parts["controller"]["mujoco"]["color"]), mass=parts["controller"]["mass"])
    geom(body, prefix+"_battery", "box", (0,0,-.028), [.5*x for x in parts["battery"]["dimensions"]],
         vector(parts["battery"]["mujoco"]["color"]), mass=parts["battery"]["mass"])
    geom(body, prefix+"_beacon", "box", (.018,0,.033), (.004,.005,.001), ".48 1 .81 1", mass=parts["sensors"]["mass"])
    for direction in (-1,1):
        geom(body, f"{prefix}_skid{direction}", "sphere", (direction*.024,0,-radius+.004), (.004,),
             ".1 .12 .15 1", solid=True, priority=1, friction=".015 .001 .0001")
        geom(body, f"{prefix}_rail{direction}", "box", (0,direction*.024,.0305), (.023,.0018,.003), ".62 .67 .72 1")
    connector(body, prefix, "B", (-offset,0,0))
    geom(body, prefix+"_rear", "box", (-.0335,0,0), (.0055,.017,.016), ".30 .35 .41 1",
         mass=parts["connectors"]["mass"], solid=True)
    children = [prefix]
    for side, sign in (("L",1),("R",-1)):
        name = f"{prefix}_wheel_{side}"
        wheel = add(body, "body", name=name, pos=vector((0,sign*track/2,0)))
        children.append(name)
        joint = add(wheel, "joint", name=name, type="hinge", axis="0 1 0", damping=motor["mujoco"]["damping"], armature=".000012")
        orientation = {"euler": vector((pi/2,0,0))}
        geom(wheel, name+"_tire", "cylinder", (0,0,0), (radius,parts["wheels"]["mujoco"]["half_width"]),
             ".062 .079 .095 1", mass=parts["wheels"]["mass"]+motor["mass"], solid=True,
             friction=f'{parts["wheels"]["mujoco"]["friction"]} .002 .0001', **orientation)
        geom(wheel, name+"_hub", "cylinder", (0,sign*.005,0), (.032,.0006), ".42 .49 .55 1", **orientation)
        for spoke in range(10):
            angle = 2*pi*spoke/10
            for hand in (-1,1):
                geom(wheel, f"{name}_tread{spoke}_{hand}", "capsule",
                     (.034*cos(angle),sign*.0057,.034*sin(angle)), (.0014,.0025), ".13 .17 .21 1",
                     euler=vector((0,pi/2-angle+hand*.30,0)))
            geom(wheel, f"{name}_bolt{spoke}", "cylinder", (.025*cos(angle),sign*.0058,.025*sin(angle)), (.0023,.0007),
                 ".11 .18 .24 1", **orientation)
        connector(wheel, prefix, side, (0,sign*(offset-track/2),0))
        limit = motor["mujoco"]["torque_limit"]
        speed = motor["operating"]["velocity_limit"]
        add(actuators, "velocity", name=name, joint=joint.get("name"), kv=motor["operating"]["gain"],
            forcerange=vector((-limit,limit)), ctrlrange=vector((-speed,speed)))
    tilt_name = prefix+"_tilt"
    tilt = add(body, "body", name=tilt_name)
    children.append(tilt_name)
    tilt_limit = joints["operating"]["tilt_limit_deg"] * pi/180
    add(tilt, "joint", name=tilt_name, type="hinge", axis="0 1 0", range=vector((-tilt_limit,tilt_limit)),
        damping=joints["mujoco"]["damping"], armature=".00004")
    geom(tilt, tilt_name+"_arm", "box", (.019,0,0), (.013,.018,.011), ".37 .43 .49 1", mass=joints["mass"])
    pan_name = prefix+"_pan"
    pan = add(tilt, "body", name=pan_name, pos=".034 0 0")
    children.append(pan_name)
    add(pan, "joint", name=pan_name, type="hinge", axis="1 0 0", damping=joints["mujoco"]["damping"], armature=".00002")
    geom(pan, pan_name+"_barrel", "cylinder", (.001,0,0), (.016,.004), ".22 .29 .35 1",
         mass=parts["connectors"]["mass"], solid=True, euler=vector((0,pi/2,0)))
    connector(pan, prefix, "T", (offset-.034,0,0))
    for joint_name in (tilt_name,pan_name):
        limit = joints["mujoco"]["torque_limit"]
        add(actuators, "position", name=joint_name, joint=joint_name, kp=joints["operating"]["position_gain"],
            forcerange=vector((-limit,limit)))
    for i, first in enumerate(children):
        for second in children[i+1:]:
            add(contact, "exclude", body1=first, body2=second)
