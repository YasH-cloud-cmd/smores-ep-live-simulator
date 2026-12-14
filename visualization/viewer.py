import logging
from pathlib import Path
import time

import glfw
import mujoco as mj
import numpy as np
from OpenGL import GL
from PIL import Image

from algorithms.custom_shape import custom_config
from config import load, load_shape, shape_catalog
from simulation.engine import Engine
from visualization.dashboard import Dashboard, viewport_badge
from visualization.picking import floor_point
from visualization.shape_editor import ShapeEditor
from visualization.trajectory_renderer import overlay

LOG = logging.getLogger("smores")


def blit(image, x, y):
    GL.glDisable(GL.GL_DEPTH_TEST)
    GL.glDisable(GL.GL_SCISSOR_TEST)
    GL.glPixelStorei(GL.GL_UNPACK_ALIGNMENT,1)
    GL.glWindowPos2i(x,y)
    GL.glDrawPixels(image.width,image.height,GL.GL_RGB,GL.GL_UNSIGNED_BYTE,image.transpose(Image.Transpose.FLIP_TOP_BOTTOM).tobytes())


class Viewer:
    def __init__(self, engine, output, bridge=None, auto_capture=False, auto_close=False):
        self.engine, self.output, self.bridge = engine,Path(output),bridge
        self.auto_capture, self.auto_close = auto_capture,auto_close
        self.selected = 4 if 4 in engine.robots else next(iter(engine.robots))
        self.paused, self.routes, self.camera_mode = False,True,1
        shapes = shape_catalog()["shapes"]
        self.dashboard = Dashboard([(key,data["name"]) for key,data in shapes.items()])
        self.active_wall = 0.
        self.finish_wall = None
        self.start_at = 0.
        self.step_until = None
        self.screenshot_pending = False
        self.saved = False
        self.saved_in_progress = False
        self.draw_at = 0.
        self.obstacle_mode = None
        self.editor = ShapeEditor()
        self.pick_camera = None
        self.mouse = None
        self.zoom = 1.
        self.azimuth = 132.
        self.elevation = -57.
        self.follow = None

    def keyboard(self, window, key, scan, action, mods):
        if action != glfw.PRESS:
            return
        eng = self.engine
        if key == glfw.KEY_ESCAPE:
            if self.editor.open:
                self.editor.open = False
            elif self.obstacle_mode:
                self.obstacle_mode = None
            else:
                glfw.set_window_should_close(window,True)
        elif key == glfw.KEY_SPACE:
            self.perform("control","pause")
        elif key == glfw.KEY_R:
            self.perform("control","restart")
        elif key == glfw.KEY_N:
            self.perform("control","next")
        elif key == glfw.KEY_D and eng.finished:
            edge = next((edge for edge in eng.completed if edge.mover == self.selected),None)
            if edge is not None:
                eng.disconnect(edge)
        elif key == glfw.KEY_F:
            self.perform("power",self.selected)
        elif glfw.KEY_1 <= key <= glfw.KEY_3:
            self.camera_mode = key-glfw.KEY_1+1
            self.follow = None
            self.zoom = 1.
        elif key == glfw.KEY_H:
            self.routes = not self.routes
        elif key == glfw.KEY_TAB:
            ids = list(eng.robots)
            self.selected = ids[(ids.index(self.selected)+1)%len(ids)]
        elif key == glfw.KEY_P:
            self.screenshot_pending = True
        self.draw_at = 0.

    def perform(self, action, value):
        eng = self.engine
        if action == "select":
            self.selected = value
        elif action == "power":
            self.selected = value
            self.start_at = 0.
            self.saved = False
            self.finish_wall = None
            eng.set_enabled(value,value in eng.failed)
        elif action == "control":
            if value == "pause":
                self.paused = not self.paused
                self.step_until = None
                self.start_at = 0.
            elif value == "restart":
                eng.reset(eng.failed)
                self.restart_view()
            elif value == "next" and not eng.finished and not eng.stopped:
                self.step_until = eng.stage+1
                self.paused = False
                self.start_at = 0.
        elif action == "editor":
            self.editor.open = not self.editor.open
            self.editor.message = ""
            if self.editor.open:
                self.obstacle_mode = None
        elif action == "shape":
            self.editor.open = False
            config = load_shape(value.removeprefix("shape_"))
            if eng.scenario.get("weld_faces"):
                if eng.set_shape(config):
                    self.restart_view()
            else:
                self.engine = Engine(config,disabled=eng.failed)
                self.restart_view()
        elif action == "obstacle":
            if value == "clear":
                eng.clear_obstacles()
                self.obstacle_mode = None
            else:
                self.obstacle_mode = None if self.obstacle_mode == value else value
        elif action == "demo":
            self.editor.open = False
            self.engine = Engine(load(value),auto_failure=value=="fault_recovery")
            self.restart_view()
        self.draw_at = 0.

    def build_custom(self):
        try:
            config = custom_config(self.engine.config,self.editor.cells)
            if self.engine.set_shape(config):
                self.editor.open = False
                self.restart_view()
            elif self.engine.config["scenario"].get("custom_cells") == config["scenario"]["custom_cells"]:
                self.editor.message = "This shape is already selected."
            else:
                self.editor.message = self.engine.event_message
        except ValueError as error:
            self.editor.message = str(error)
        self.draw_at = 0.

    def restart_view(self):
        if self.selected not in self.engine.robots:
            self.selected = next(iter(self.engine.robots))
        self.paused = self.saved = self.saved_in_progress = False
        self.step_until = self.finish_wall = self.follow = None
        self.active_wall = 0.
        self.start_at = time.monotonic()+.65

    def click(self, window, button, action, mods):
        if button != glfw.MOUSE_BUTTON_LEFT:
            return
        if action == glfw.RELEASE:
            self.mouse = None
            return
        x,y = glfw.get_cursor_pos(window)
        win_width,win_height = glfw.get_window_size(window)
        width,height = glfw.get_framebuffer_size(window)
        px,py = int(x*width/max(1,win_width)),int(y*height/max(1,win_height))
        sidebar_x = width-self.dashboard.width
        if px >= sidebar_x:
            hit = self.dashboard.hit(px-sidebar_x,py)
            if hit is not None:
                self.perform(*hit)
            return
        if self.editor.open:
            left,top = self.editor.position(sidebar_x,height)
            action = self.editor.click(px-left,py-top,len(self.engine.robots))
            if action is not None:
                if action == "build":
                    self.build_custom()
                self.draw_at = 0.
                return
        if self.obstacle_mode and self.pick_camera is not None:
            point = floor_point(self.pick_camera,px,py,sidebar_x,height)
            if point is not None:
                try:
                    if self.obstacle_mode=="place":
                        self.engine.place_obstacle(point)
                    else:
                        self.engine.remove_obstacle(point)
                except ValueError as error:
                    self.engine.event(str(error))
            self.draw_at = 0.
        else:
            self.mouse=(x,y)

    def cursor(self, window, x, y):
        if self.mouse is None:
            return
        oldx,oldy=self.mouse
        self.azimuth += .26*(x-oldx)
        self.elevation = float(np.clip(self.elevation-.24*(y-oldy),-83,-15))
        self.mouse=(x,y)

    def scroll(self, window, x,y):
        self.zoom = float(np.clip(self.zoom*1.11**(-y),.36,2.9))

    def camera(self, camera):
        eng = self.engine
        camera.type = mj.mjtCamera.mjCAMERA_FREE
        camera.orthographic = int(self.camera_mode==2)
        if self.camera_mode == 2:
            camera.lookat[:] = (0,-.035,0)
            camera.distance=1.17*self.zoom
            camera.azimuth,camera.elevation=90.,-89.99
        elif self.camera_mode == 3:
            target=eng.data.xpos[eng.robots[self.selected].body].copy()
            self.follow = target if self.follow is None else self.follow+.10*(target-self.follow)
            camera.lookat[:] = self.follow
            camera.distance=.44*self.zoom
            camera.azimuth,camera.elevation = self.azimuth,self.elevation
        else:
            if eng.completion_time is not None:
                points = [eng.data.xpos[eng.robots[i].body] for i in eng.mapping.values()]
                target = np.mean(points,axis=0) if points else (0.,0.,.04)
            else:
                target = (0.,-.045,.015)
            current = camera.lookat.copy()
            camera.lookat[:] = current+.035*(np.array(target)-current)
            target_distance = (.69 if eng.completion_time is not None else 1.20)*self.zoom
            camera.distance += .06*(target_distance-camera.distance)
            camera.azimuth,camera.elevation = self.azimuth,self.elevation

    def screenshot(self, context, rect, filename):
        self.output.mkdir(parents=True,exist_ok=True)
        pixels=np.empty((rect.height,rect.width,3),dtype=np.uint8)
        mj.mjr_readPixels(pixels,None,rect,context)
        path=self.output/filename
        Image.fromarray(pixels[::-1]).save(path)
        LOG.info("Screenshot saved to %s",path)

    def run(self):
        if not glfw.init():
            raise RuntimeError("Unable to initialize GLFW on the local desktop")
        setting=self.engine.config["visualization"]
        glfw.window_hint(glfw.SAMPLES,4)
        window=glfw.create_window(setting["width"],setting["height"],"SMORES-EP | Live Parallel Self-Assembly",None,None)
        if not window:
            glfw.terminate()
            raise RuntimeError("Unable to create the MuJoCo window")
        glfw.make_context_current(window)
        glfw.swap_interval(0)
        glfw.set_key_callback(window,self.keyboard)
        glfw.set_mouse_button_callback(window,self.click)
        glfw.set_cursor_pos_callback(window,self.cursor)
        glfw.set_scroll_callback(window,self.scroll)
        glfw.set_window_size_limits(window,900,845,glfw.DONT_CARE,glfw.DONT_CARE)
        glfw.focus_window(window)
        eng=self.engine
        option = mj.MjvOption()
        option.sitegroup[3]=0
        camera=mj.MjvCamera()
        camera.distance=1.20
        scene,context=self.render_model(eng)
        last_clock=time.monotonic()
        self.start_at=last_clock+2.8
        accumulator=0.
        panel,badge,editor_image,old_height=None,None,None,None
        glfw.set_window_pos(window,65,55)
        try:
            while not glfw.window_should_close(window):
                frame_start=time.monotonic()
                glfw.poll_events()
                if eng is not self.engine:
                    context.free()
                    eng = self.engine
                    scene,context = self.render_model(eng)
                    accumulator=0.
                    last_clock=frame_start
                waiting=frame_start<self.start_at
                if not self.paused and not waiting and not eng.finished and not eng.stopped:
                    elapsed=frame_start-last_clock
                    self.active_wall+=elapsed
                    accumulator+=min(.15,elapsed)
                    while accumulator>=eng.model.opt.timestep and not eng.finished and not eng.stopped:
                        eng.step()
                        accumulator-=eng.model.opt.timestep
                        if self.step_until is not None and (eng.stage>=self.step_until or eng.finished):
                            self.paused,self.step_until=True,None
                            break
                else:
                    accumulator=0.
                last_clock=frame_start
                if eng.finished and not self.finish_wall:
                    self.finish_wall=frame_start
                    LOG.info("Desktop run reached %.2f simulated seconds in %.2f active wall seconds",eng.data.time-eng.operation_start,self.active_wall)
                if self.bridge:
                    self.bridge.publish(eng)
                width,height=glfw.get_framebuffer_size(window)
                if width<400 or height<2:
                    time.sleep(.04)
                    continue
                viewport=mj.MjrRect(0,0,width-self.dashboard.width,height)
                self.camera(camera)
                mj.mjv_updateScene(eng.model,eng.data,option,None,camera,mj.mjtCatBit.mjCAT_ALL,scene)
                self.pick_camera = mj.mjv_averageCamera(scene.camera[0],scene.camera[1])
                overlay(scene,eng,self.selected,self.routes)
                mj.mjr_render(viewport,scene,context)
                if frame_start>=self.draw_at or old_height!=height:
                    panel=self.dashboard.render(eng,height,self.selected,self.paused,waiting,eng.config["id"],self.obstacle_mode,self.editor.open)
                    if self.editor.open:
                        editor_image = self.editor.render(len(eng.robots),len(eng.robots)-len(eng.failed))
                    badge=viewport_badge(self.camera_mode,self.paused,waiting,self.routes)
                    self.draw_at,old_height=frame_start+.09,height
                blit(panel,viewport.width,0)
                blit(badge,14,height-badge.height-14)
                if self.editor.open and editor_image is not None:
                    left,top = self.editor.position(viewport.width,height)
                    blit(editor_image,left,height-top-editor_image.height)
                full=mj.MjrRect(0,0,width,height)
                if self.screenshot_pending:
                    self.screenshot(context,full,f"live_{time.strftime('%H%M%S')}.png")
                    self.screenshot_pending=False
                current = eng.config["id"]
                prefix = "" if current == "original_7_modules" else f"{current}_"
                if self.auto_capture and not self.saved_in_progress and eng.data.time-eng.operation_start >= 2.1:
                    self.screenshot(context,full,f"{prefix}live_navigation.png")
                    self.saved_in_progress=True
                if self.auto_capture and not self.saved and (eng.finished or eng.stopped):
                    if self.finish_wall is None:
                        self.finish_wall=frame_start
                    if frame_start-self.finish_wall>1.25:
                        self.screenshot(context,full,f"{prefix}final_assembly.png")
                        self.saved=True
                        if self.auto_close:
                            glfw.set_window_should_close(window,True)
                glfw.swap_buffers(window)
                remaining=1/setting["fps"]-(time.monotonic()-frame_start)
                if remaining>0:
                    time.sleep(remaining)
        finally:
            context.free()
            glfw.destroy_window(window)
            glfw.terminate()
        return self.engine

    @staticmethod
    def render_model(engine):
        scene = mj.MjvScene(engine.model,maxgeom=6000)
        context = mj.MjrContext(engine.model,mj.mjtFontScale.mjFONTSCALE_150)
        mj.mjr_setBuffer(mj.mjtFramebuffer.mjFB_WINDOW,context)
        return scene,context
