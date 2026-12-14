from itertools import permutations, product
from xml.etree.ElementTree import Element, indent, tostring
from models.module import add, build, vector
from models.obstacles import COUNT, HEIGHT, PARKED, RADIUS


def weld_name(mover, face, target, target_face):
    return f"join_{mover}_{face}_{target}_{target_face}"


def generate(config):
    scenario = config["scenario"]
    arena = config["environment"]
    extent, spacing = arena["half_extent"], arena["grid"]
    xml = Element("mujoco", model="SMORES-EP")
    add(xml, "compiler", angle="radian", autolimits="true")
    add(xml, "option", timestep=config["simulation"]["timestep"], gravity=vector((0,0,-arena["gravity"])),
        integrator="implicitfast", iterations="70", tolerance="1e-9", cone="elliptic")
    add(xml,"size", memory="64M")
    visual = add(xml,"visual")
    add(visual,"quality", shadowsize="2048", offsamples="4")
    add(visual,"headlight", ambient=".33 .35 .38", diffuse=".58 .60 .63", specular=".3 .3 .3")
    add(visual,"rgba", haze=".08 .12 .17 1")
    add(visual,"global", offwidth="1800", offheight="1100")
    assets = add(xml,"asset")
    add(assets,"material", name="metal", specular=".45", shininess=".56", reflectance=".1")
    world = add(xml, "worldbody")
    add(world,"light", pos="-.4 -.55 1.3", dir=".15 .3 -1", directional="true", diffuse=".66 .70 .76")
    add(world,"light", pos=".48 .42 .82", dir="-.2 -.3 -1", directional="true", diffuse=".38 .43 .46", castshadow="false")
    add(world,"geom", name="ground", type="plane", size=vector((extent,extent,.04)), rgba=".12 .17 .227 1",
        friction=f'{arena["floor_friction"]} .002 .0001', solref=".011 1", solimp=".96 .99 .001")
    for tick in range(-int(extent/spacing),int(extent/spacing)+1):
        at = tick*spacing
        for axis in (0,1):
            position = (at,0,.0002) if axis == 0 else (0,at,.0003)
            size = (.00055,extent,.0001) if axis == 0 else (extent,.00055,.0001)
            add(world,"geom", name=f"grid_{axis}_{tick}", type="box", pos=vector(position), size=vector(size),
                rgba=".184 .237 .297 1", contype="0", conaffinity="0")
    for direction in (-1,1):
        for axis in (0,1):
            position = (direction*extent,0,.005) if axis == 0 else (0,direction*extent,.005)
            size = (.006,extent,.005) if axis == 0 else (extent,.006,.005)
            add(world,"geom", type="box", pos=vector(position), size=vector(size), rgba=".26 .35 .44 1")
    for index in range(COUNT):
        barrier = add(world,"body",name=f"barrier_{index}",mocap="true",pos=vector(PARKED))
        add(barrier,"geom",name=f"obstacle_{index}",type="cylinder",size=vector((RADIUS,HEIGHT/2)),
            rgba=".96 .52 .12 1",friction=".72 .002 .0001")
        add(barrier,"geom",type="cylinder",size=vector((RADIUS*.81,.0015)),pos=vector((0,0,HEIGHT/2)),
            rgba=".24 .14 .08 1",contype="0",conaffinity="0")
    contact, actuators, equality = (add(xml, tag) for tag in ("contact","actuator","equality"))
    for spec in scenario["modules"]:
        build(world,actuators,contact,spec,config["components"])
    faces = scenario.get("weld_faces") or {(face, other) for stage in scenario["stages"] for _,face,_,other in stage}
    faces = faces | set(product("BT","LRTB"))
    pairs = product(permutations([s["id"] for s in scenario["modules"]],2), sorted(faces))
    joins = [(m,f,t,g) for (m,t),(f,g) in pairs]
    params = config["components"]["connectors"]["mujoco"]
    for m,f,t,g in joins:
        add(equality, "weld", name=weld_name(m,f,t,g), site1=f"r{m}_{f}_weld", site2=f"r{t}_{g}_weld", active="false",
            solref=vector(params["solref"]), solimp=vector(params["solimp"]), torquescale=params["torquescale"])
    indent(xml)
    return tostring(xml, encoding="unicode")
