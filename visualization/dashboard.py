from functools import lru_cache
from math import degrees
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont
from visualization.trajectory_renderer import rgb

BG = "#111b26"
PANEL = "#172432"
RULE = "#2b3d50"
WHITE = "#e6eef4"
MUTED = "#a1b4c4"
MINT = "#68dfbf"
AMBER = "#f4cb75"
RED = "#ff787b"
DEMOS = (
    ("original_7_modules", "Manipulator"),
    ("fault_recovery", "Fault recovery"),
    ("holonomic_9_modules", "Holonomic"),
)


@lru_cache(maxsize=32)
def font(size, bold=False, mono=False):
    prefix = "DejaVuSansMono" if mono else "DejaVuSans"
    candidate = Path("/usr/share/fonts/truetype/dejavu") / (prefix+("-Bold" if bold else "")+".ttf")
    return ImageFont.truetype(str(candidate),size) if candidate.is_file() else ImageFont.load_default(size)


class Dashboard:
    width = 392
    row_height = 23
    fleet_y = 565

    def __init__(self, shapes):
        self.shapes = shapes
        self.actions = []

    def hit(self, x, y):
        for (left,top,right,bottom), action in self.actions:
            if left <= x <= right and top <= y <= bottom:
                return action
        return None

    def render(self, engine, height, selected, paused, waiting, current, obstacle_mode=None, editor_open=False):
        width=self.width
        panel = Image.new("RGB",(width,height),BG)
        draw = ImageDraw.Draw(panel)
        self.actions = []

        def label(x,y,text,size=13,color=WHITE,bold=False,mono=False):
            draw.text((x,y),text,font=font(size,bold,mono),fill=color)

        def rule(y):
            draw.line((20,y,width-20,y),fill=RULE)

        def button(bounds,text,action,*,active=False,theme=None):
            left,top,right,bottom = bounds
            accent = theme or MINT
            fill = "#214139" if active else PANEL
            border = accent if active or theme else RULE
            draw.rounded_rectangle(bounds,radius=5,fill=fill,outline=border)
            draw.text(((left+right)/2,(top+bottom)/2),text,font=font(11,True),
                      fill=accent if active or theme else WHITE,anchor="mm")
            self.actions.append((bounds,action))

        def menu(entries, y, action):
            for col,(key,text) in enumerate(entries):
                left = 20+col*119
                button((left,y,left+112,y+26),text,(action,key),active=current==key)

        draw.rectangle((0,0,1,height),fill=RULE)
        label(20,13,"SMORES-EP",25,WHITE,True)
        label(21,46,engine.scenario["name"],13,MUTED)
        mode,color = ("VERIFIED",MINT) if engine.finished else ("BLOCKED",RED) if engine.stopped else ("READY",MINT) if waiting else ("PAUSED",AMBER) if paused else ("LIVE",MINT)
        draw.rounded_rectangle((292,21,371,44),radius=5,fill=PANEL,outline=RULE)
        draw.text((331,33),mode,font=font(10,True),fill=color,anchor="mm")
        rule(69)

        label(20,80,"DEMONSTRATIONS",10,MUTED,True)
        menu(DEMOS,97,"demo")
        label(20,135,"TARGET SHAPES",10,MUTED,True)
        for offset in range(0,len(self.shapes),3):
            slice_ = [(f"shape_{key}",text) for key,text in self.shapes[offset:offset+3]]
            menu(slice_,152+offset//3*31,"shape")
        button((258,183,370,209),"Draw custom",("editor","toggle"),active=editor_open)
        menu_y = 151 + ((len(self.shapes)+2)//3)*31 + 12
        menu([("pause","Resume" if paused else "Pause"),("restart","Restart"),("next","Next stage")],menu_y,"control")
        rule(menu_y+37)

        for column,(value,text) in enumerate((("place","Place obstacle"),("remove","Remove one"),("clear","Clear obstacles"))):
            left=20+column*119
            button((left,273,left+112,299),text,("obstacle",value),active=obstacle_mode==value)
        hint = {"place":"Click open floor to place an obstacle", "remove":"Click an orange obstacle to remove it"}.get(
            obstacle_mode,f"Arena obstacles  {len(engine.obstacles.active)} / {len(engine.obstacles.ids)}")
        label(20,306,hint,10,MINT if obstacle_mode else MUTED)
        rule(324)
        label(20,331,"ASSEMBLY TIME",10,MUTED,True)
        label(191,331,"WELDS VERIFIED",10,MUTED,True)
        label(20,344,f"{engine.elapsed:05.2f} s",21,WHITE,True,True)
        label(190,344,f"{len(engine.target_welds)} / {engine.goal}",21,MINT,True,True)
        progress = min(1.,len(engine.target_welds)/max(engine.goal,1))
        draw.rounded_rectangle((20,375,371,380),radius=2,fill=RULE)
        if progress:
            draw.rounded_rectangle((20,375,20+351*progress,380),radius=2,fill=MINT)
        summary = "Complete" if engine.finished else "Assembly blocked" if engine.stopped else "Lowering manipulator" if engine.lowering else "Reconfiguring" if engine.transition else "Raising manipulator" if engine.articulating else f"Stage {engine.stage}  ·  {'Sequential' if engine.sequential else 'Parallel'}"
        label(20,390,summary,11,WHITE,True)
        label(165,390,f"A* / Hungarian  {engine.assignment_cost:.3f} m",10,MUTED,mono=True)
        rule(415)

        target_text = f"{len(engine.mapping)} of {len(engine.tree)} roles" if engine.mapping else "Waiting for modules"
        label(20,427,"DOCKING TOPOLOGY",10,MUTED,True)
        label(251,427,target_text,10,AMBER if len(engine.mapping)<len(engine.tree) else MUTED)
        graph_points = self.graph_points(engine)
        completed = {(edge.target,edge.mover) for edge in engine.completed}
        for a,b in engine.tree.edges:
            if a in graph_points and b in graph_points:
                edge = (engine.mapping[a],engine.mapping[b])
                draw.line((*graph_points[a],*graph_points[b]),fill=MINT if edge in completed else RULE,width=3)
        for role,(x,y) in graph_points.items():
            index = engine.mapping[role]
            state = engine.state(index)
            color = RED if state == "FAILED" else MINT if state in ("ROOT","DOCKED") else AMBER if index in engine.tasks else "#7199c3"
            draw.ellipse((x-9,y-9,x+9,y+9),fill=PANEL,outline=color,width=2)
            draw.text((x,y),str(index),font=font(9,True,True),fill=WHITE,anchor="mm")

        rule(534)
        label(20,544,f"FLEET   {len(engine.robots)-len(engine.failed)}/{len(engine.robots)} ENABLED",10,MUTED,True)
        for x,text in ((22,"UNIT"),(60,"STATE"),(159,"X / Y (m)"),(258,"YAW"),(318,"POWER")):
            label(x,self.fleet_y,text,9,MUTED,True)
        for row,(index,robot) in enumerate(engine.robots.items()):
            y=self.fleet_y+17+row*self.row_height
            if index == selected:
                draw.rounded_rectangle((17,y-1,372,y+19),radius=4,fill="#23374a")
            color=tuple(round(ch*255) for ch in rgb(index))
            label(22,y+2,f"R{index}",11,color,True,True)
            state = engine.state(index)
            display = {"FAILED":"OFFLINE","CONNECTION CHECK":"VERIFYING","PRE-DOCK ALIGNMENT":"ALIGNING","FINAL APPROACH":"APPROACH"}.get(state,state)
            tint = RED if state=="FAILED" else MINT if state in ("DOCKED","ROOT") else AMBER if index in engine.tasks else MUTED
            label(60,y+2,display,10,tint,True)
            x,yy=robot.xy
            label(158,y+2,f"{x:+.2f} {yy:+.2f}",10,WHITE,mono=True)
            label(253,y+2,f"{degrees(robot.yaw):+4.0f}°",10,MUTED,mono=True)
            self.actions.append(((18,y-1,306,y+19),("select",index)))
            offline = index in engine.failed
            button((313,y,369,y+19),"OFF" if offline else "ON",("power",index),theme=RED if offline else MINT)

        bottom = self.fleet_y+21+len(engine.robots)*self.row_height
        if bottom+53<=height:
            rule(bottom)
            label(20,bottom+8,"LAST EVENT",9,MUTED,True)
            lines = [""]
            for word in engine.event_message.split():
                candidate = (lines[-1]+" "+word).strip()
                if draw.textlength(candidate,font=font(11)) > 352:
                    lines.append(word)
                else:
                    lines[-1] = candidate
            for idx,text in enumerate(lines[:2]):
                label(20,bottom+22+idx*14,text,11)
        if height > bottom+78:
            label(20,height-26,"Tab  Select   ·   F  Toggle power   ·   P  Screenshot",10,MUTED)
        return panel

    @staticmethod
    def graph_points(engine):
        points = {role:pose[:2] for role,pose in engine.relative_targets.items() if role in engine.mapping}
        if not points:
            return {}
        xs,ys = zip(*points.values())
        span_x,span_y = max(xs)-min(xs),max(ys)-min(ys)
        scale = min(530,303/max(.01,span_x),66/max(.01,span_y))
        center_x,center_y = (min(xs)+max(xs))/2,(min(ys)+max(ys))/2
        return {role:(196+(x-center_x)*scale,488-(y-center_y)*scale) for role,(x,y) in points.items()}


def viewport_badge(camera, paused, waiting, paths):
    canvas=Image.new("RGB",(343,65),"#101922")
    draw=ImageDraw.Draw(canvas)
    draw.line((0,64,342,64),fill=RULE)
    draw.text((15,9),("1   Isometric overview","2   Overhead survey","3   Follow module")[camera-1],
              font=font(15,True),fill=WHITE)
    info="Starting live control…" if waiting else "Paused" if paused else "1 / 2 / 3   Cameras     H   Routes "+("on" if paths else "off")
    draw.text((15,36),info,font=font(11),fill=MUTED)
    return canvas
