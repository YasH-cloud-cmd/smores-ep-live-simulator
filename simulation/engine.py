from dataclasses import dataclass, field
import logging
from math import atan2, cos
import mujoco
import numpy as np

from algorithms.assignment import assign
from algorithms.assembly_scheduler import stages_for
from algorithms.docking import Docking, geometry
from algorithms.fault_recovery import reallocate
from algorithms.multi_robot_planner import clear_barriers, route, route_conflict
from algorithms.reconfiguration import preserve_and_release
from algorithms.path_follower import drive_to, turn
from algorithms.topology import Connection, layout, wrap
from models.generator import generate
from models.obstacles import ArenaObstacles
from simulation.robot_manager import Robot
from simulation.state_manager import State

LOG = logging.getLogger("smores")


@dataclass
class Task:
    edge: Connection
    state: State = State.ASSIGNED
    path: list = field(default_factory=list)
    started: float = 0.
    next_plan: float = 0.
    verify_since: float | None = None
    retries: int = 0


@dataclass
class Retreat:
    mover: int
    point: np.ndarray
    normal: np.ndarray
    yaw: float
    sign: int
    started: float


class Engine:
    def __init__(self, config, sequential=False, auto_failure=False, disabled=()):
        self.config = config
        self.scenario = config["scenario"]
        if self.scenario.get("incomplete"):
            raise ValueError(self.scenario["incomplete"])
        self.sequential = sequential
        self.auto_failure = auto_failure
        self.xml = generate(config)
        self.model = mujoco.MjModel.from_xml_string(self.xml)
        self.data = mujoco.MjData(self.model)
        self.obstacles = ArenaObstacles(self.model,self.data)
        wheels = config["components"]["wheels"]["operating"]
        self.robots = {row["id"]:Robot(row["id"],self.model,self.data,wheels["radius"],wheels["track"])
                       for row in self.scenario["modules"]}
        self.roles = [[Connection(*edge) for edge in stage] for stage in self.scenario["stages"]]
        self.offset = config["components"]["connectors"]["operating"]["offset"]
        self.tree,self.relative_targets = layout(self.roles,2*self.offset)
        self.docking = Docking(self.model,self.data,self.robots,config["components"]["connectors"]["operating"])
        self.control_ticks = max(1,round(1/config["simulation"]["control_hz"]/self.model.opt.timestep))
        self._gain = self.model.actuator_gainprm.copy()
        self._bias = self.model.actuator_biasprm.copy()
        self._force = self.model.actuator_forcerange.copy()
        self._friction = self.model.dof_frictionloss.copy()
        self.reset(disabled)

    def reset(self, disabled=()):
        self.docking.reset()
        self.model.actuator_gainprm[:] = self._gain
        self.model.actuator_biasprm[:] = self._bias
        self.model.actuator_forcerange[:] = self._force
        self.model.dof_frictionloss[:] = self._friction
        mujoco.mj_resetData(self.model,self.data)
        self.obstacles.clear()
        mujoco.mj_forward(self.model,self.data)
        self.root = self.scenario["root_module"]
        self.failed, self.completed = set(), set()
        self.tasks, self.events = {}, []
        self.tick = self.stage = self.retries = self.parallel_operations = 0
        self.distance = {index:0. for index in self.robots}
        self.trails = {index:[robot.xy.copy()] for index,robot in self.robots.items()}
        self.stopped = self.finished = False
        self.completion_time = None
        self.operation_start = 0.
        self.release_queue = []
        self.retreat = None
        self.retain_since = None
        self.lowering = None
        self.transition = None
        self.deadline = self.config["simulation"]["max_time"]
        self.lift_attempted = False
        self.articulating = False
        self.tip_rise = None
        self.auto_triggered = False
        self.event_message = ""
        self.targets = {}
        self.update_targets()
        self.mapping, self.assignment_cost = assign(self.positions,self.targets,{0:self.root})
        self.initial_mapping = self.mapping.copy()
        expected = self.scenario.get("expected_assignment")
        if expected is not None and self.mapping != expected:
            LOG.warning("Calculated mapping differs from the reference: %s (reference %s)", self.mapping, expected)
        self.batches = stages_for(self.roles,self.mapping,sequential=self.sequential)
        self.goal = sum(map(len,self.batches))
        self.event(f"Hungarian assignment  {self.assignment_cost:.3f} m total")
        if disabled:
            for index in self.robots.keys() & set(disabled):
                self.apply_power(index,False)
            self.replan_power("Starting with disabled modules")
        else:
            self.start_stage()

    @property
    def positions(self):
        return {index:robot.xy.copy() for index,robot in self.robots.items()}

    def update_targets(self):
        self.targets = self.targets_at(self.root)

    def targets_at(self, anchor, relative=None):
        root = self.robots[anchor]
        c,s = cos(root.yaw), np.sin(root.yaw)
        rot = np.array([[c,-s],[s,c]])
        return {role:np.array([*(root.xy+rot@pose[:2]),wrap(root.yaw+pose[2])])
                        for role,pose in (self.relative_targets if relative is None else relative).items()}

    def event(self, text):
        LOG.info("%6.2fs  %s",self.data.time,text)
        self.events.append((float(self.data.time),text))
        self.event_message = text

    @property
    def elapsed(self):
        endpoint = self.data.time if self.completion_time is None else self.completion_time
        return endpoint-self.operation_start

    @property
    def target_welds(self):
        required = {edge for batch in stages_for(self.roles,self.mapping) for edge in batch}
        return self.completed & required

    def set_shape(self, config):
        scenario = config["scenario"]
        if [m["id"] for m in scenario["modules"]] != list(self.robots):
            raise ValueError("A live target must use the current fleet.")
        if (config["id"] == self.config["id"] and scenario["stages"] == self.scenario["stages"]):
            return False
        roles = [[Connection(*edge) for edge in stage] for stage in scenario["stages"]]
        tree, relative = layout(roles,2*self.offset)
        pinned, release = preserve_and_release(roles,self.root,self.docking.welds)
        targets = self.targets_at(self.root,relative)
        try:
            mapping,cost = reallocate(tree,targets,pinned,self.positions,self.failed,
                                      self.docking.welds.keys()-set(release),scenario["fallback_targets"])
        except ValueError as error:
            self.event(f"{scenario['name']} unavailable. {error}")
            return False
        origin = self.scenario["name"]
        if self.scenario.get("articulation") and self.lift_attempted:
            angles = {index:float(self.data.joint(f"r{index}_tilt").qpos[0]) for index in self.robots}
            if any(abs(angle)>.12 for angle in angles.values()):
                self.lowering = (float(self.data.time),angles)
        self.config,self.scenario = config,scenario
        self.roles,self.tree,self.relative_targets,self.targets = roles,tree,relative,targets
        self.mapping,self.assignment_cost = mapping,cost
        self.initial_mapping = mapping.copy()
        self.goal = len(mapping)-1
        self.tasks,self.batches = {},[]
        self.finished = self.stopped = self.articulating = False
        self.completion_time = None
        self.operation_start = self.data.time
        self.deadline = self.data.time+self.config["simulation"]["max_time"]
        self.release_queue = release
        self.retain_since = None
        self.transition = f"{origin} to {scenario['name']}"
        for robot in self.robots.values():
            robot.drive()
        self.event(f"{self.transition}  |  Keeping {len(pinned)-1} welds, releasing {len(release)}")
        return True

    def release_step(self):
        if self.lowering is not None:
            started,angles = self.lowering
            progress = min(1.,(self.data.time-started)/4.)
            for index,angle in angles.items():
                if index not in self.failed:
                    self.robots[index].articulate(tilt=angle*(1-progress))
            if self.data.time-started<5.:
                return
            self.lowering = None
        if self.retreat is not None:
            task = self.retreat
            robot = self.robots[task.mover]
            remaining = float((task.point-robot.xy)@task.normal)
            can_move = task.mover not in self.failed and remaining>.006 and self.data.time-task.started<4.
            clear = clear_barriers(robot.xy,task.point,tuple(self.obstacles.active.values()),clearance=.096)
            if can_move and clear:
                robot.drive(task.sign*min(.073,max(.022,remaining*2.)),turn(task.yaw-robot.yaw))
                return
            robot.drive()
            self.retreat = None
        if self.release_queue:
            edge = self.release_queue.pop(0)
            robot,target = self.robots[edge.mover],self.robots[edge.target]
            _,normal,yaw = geometry(edge,robot,target,self.offset)
            self.docking.disconnect(edge)
            self.completed.discard(edge)
            self.event(f"Released R{edge.mover}:{edge.face} from R{edge.target}:{edge.target_face}")
            if edge.mover not in self.failed:
                others = [unit.xy.copy() for index,unit in self.robots.items() if index not in (edge.mover,edge.target)]
                barriers = tuple(self.obstacles.active.values())
                extent = self.config["environment"]["half_extent"]-.06
                for separation in (.13,.097,.069,.042):
                    point = robot.xy+separation*normal
                    if (max(abs(point)) <= extent and clear_barriers(robot.xy,point,barriers,clearance=.096)
                            and clear_barriers(robot.xy,point,others,clearance=.088)):
                        self.retreat = Retreat(edge.mover,point,normal,yaw,1 if edge.face=="B" else -1,self.data.time)
                        break
            mujoco.mj_forward(self.model,self.data)
            return
        pending = self.docking.welds.keys()-self.completed
        if pending:
            if self.retain_since is None:
                self.retain_since = self.data.time
            if not all(self.docking.confirmed(edge) for edge in pending):
                if self.data.time-self.retain_since>4.:
                    self.abort("A retained connector did not settle")
                return
            if self.data.time-self.retain_since<self.docking.tuning["confirmation_time"]:
                return
            self.completed.update(pending)
        self.replan_power(f"{self.transition}  |  Planning from current poses")
        self.initial_mapping = self.mapping.copy()
        self.transition = None

    def place_obstacle(self, point):
        self.obstacles.place(point,self.config["environment"]["half_extent"],self.positions.values())
        self.arena_changed("Obstacle placed")

    def remove_obstacle(self, point):
        if self.obstacles.remove(np.asarray(point,dtype=float)):
            self.arena_changed("Obstacle removed")
        else:
            self.event("Click an orange obstacle to remove it")

    def clear_obstacles(self):
        if self.obstacles.active:
            self.obstacles.clear()
            self.arena_changed("Obstacles cleared")

    def arena_changed(self, notice):
        mujoco.mj_forward(self.model,self.data)
        if not self.finished and not self.articulating:
            self.stopped = False
            self.deadline = self.data.time+self.config["simulation"]["max_time"]
            for index,task in self.tasks.items():
                if task.state not in (State.DOCKED,State.CONNECTION_CHECK):
                    self.robots[index].drive()
                    task.state = State.PATH_PLANNING
                    task.path = []
                    task.next_plan = task.started = self.data.time
                    task.retries = 0
            self.event(f"{notice}  |  Routes will be replanned")
        else:
            self.event(notice)

    def start_stage(self, reuse=None):
        if not self.batches:
            required = {edge for batch in stages_for(self.roles,self.mapping) for edge in batch}
            if self.completed != required or not all(self.docking.confirmed(edge) for edge in required):
                self.abort("Required welds are missing")
                return
            self.completion_time = float(self.data.time)
            self.event(f"Assembly verified  |  {len(self.completed)} welds")
            lift = self.scenario.get("articulation")
            self.articulating = bool(lift and not self.lift_attempted and all(
                command["role"] in self.mapping and self.mapping[command["role"]] not in self.failed
                for command in lift["commands"]))
            self.finished = not self.articulating
            if self.articulating:
                self.prepare_lift()
            return
        batch = self.batches.pop(0)
        self.stage += 1
        if len(batch)>1:
            self.parallel_operations += len(batch)
        self.tasks = {}
        for edge in batch:
            task = (reuse or {}).get(edge.mover)
            if task is None or task.edge != edge or task.state == State.DOCKED:
                task = Task(edge)
            task.started = self.data.time
            self.tasks[edge.mover] = task
        self.event(f"Stage {self.stage}  |  "+ "  +  ".join(f"R{e.mover}:{e.face} to R{e.target}:{e.target_face}" for e in batch))

    def prepare_lift(self):
        self.lift_attempted = True
        self.docking.prepare_load(self.config["components"]["connectors"]["mujoco"])
        tuning = self.config["components"]["joints"]
        gain = tuning["operating"]["loaded_position_gain"]
        torque = tuning["mujoco"]["loaded_torque_limit"]
        params = self.scenario["articulation"]
        self.tip_robot = self.robots[self.mapping[params["terminal_role"]]]
        self.tip_initial = float(self.data.xpos[self.tip_robot.body,2])
        for robot in self.robots.values():
            actuators = robot.actuators[2:]
            self.model.actuator_gainprm[actuators,0] = gain
            self.model.actuator_biasprm[actuators,1] = -gain
            self.model.actuator_biasprm[actuators,2] = -tuning["mujoco"]["loaded_damping"]
            self.model.actuator_forcerange[actuators] = (-torque,torque)
        self.event("Raising the manipulator using its tilt joints")

    def lift(self):
        params = self.scenario["articulation"]
        elapsed = self.data.time-self.completion_time
        for command in params["commands"]:
            robot = self.robots[self.mapping[command["role"]]]
            fraction = np.clip((elapsed-command["start"])/command["ramp"],0,1)
            robot.articulate(tilt=command["tilt"]*fraction)
        if elapsed >= params["duration"]:
            self.articulating = False
            self.tip_rise = float(self.data.xpos[self.tip_robot.body,2])-self.tip_initial
            if self.tip_rise < params["minimum_rise"] or not all(self.docking.confirmed(edge) for edge in self.completed):
                self.abort(f"Manipulator lift missed verification  |  rise {self.tip_rise:.3f} m")
                return
            self.finished = True
            self.event(f"Manipulator lifted {self.tip_rise*100:.1f} cm  |  all welds held")

    def disconnect(self, edge):
        if edge not in self.docking.welds:
            return False
        self.docking.disconnect(edge)
        self.completed.discard(edge)
        self.finished = self.articulating = False
        self.abort(f"Connector released  |  R{edge.mover}:{edge.face} / R{edge.target}:{edge.target_face}")
        mujoco.mj_forward(self.model,self.data)
        return True

    def apply_power(self, index, enabled):
        robot = self.robots[index]
        if enabled:
            self.failed.remove(index)
            actuators = robot.actuators
            self.model.actuator_gainprm[actuators] = self._gain[actuators]
            self.model.actuator_biasprm[actuators] = self._bias[actuators]
            self.model.dof_frictionloss[robot.articulation_dofs] = self._friction[robot.articulation_dofs]
        else:
            self.failed.add(index)
            robot.disable()
            # A small passive gearbox holding torque keeps the connector near
            # its last joint angle while the module has no powered actuators.
            holding = self.config["components"]["joints"]["mujoco"]["unpowered_hold_torque"]
            self.model.dof_frictionloss[robot.articulation_dofs] = holding

    def set_enabled(self, index, enabled):
        if enabled == (index not in self.failed):
            return
        self.apply_power(index,enabled)
        notice = f"R{index} {'enabled' if enabled else 'disabled'}"
        if self.transition is not None:
            self.event(f"{notice}  |  Reassigning after releases")
        else:
            self.replan_power(notice)

    def fail(self, index):
        if not (self.finished or self.stopped or index in self.failed):
            self.set_enabled(index,False)

    def choose_root(self):
        online = self.robots.keys() - self.failed
        if self.docking.welds:
            return self.root
        if not online:
            raise ValueError("Enable a module to plan the target shape")
        extent = self.config["environment"]["half_extent"]
        obstacles = [self.robots[index].xy for index in self.failed]+list(self.obstacles.active.values())

        def clearance_risk(index):
            targets = self.targets_at(index).values()
            boundary = sum(max(0.,np.max(np.abs(pose[:2]))-(extent-.15)) for pose in targets)
            collision = sum(max(0.,.13-np.linalg.norm(pose[:2]-point)) for pose in targets for point in obstacles)
            return 20*collision+12*boundary

        if self.root in online and clearance_risk(self.root) == 0:
            return self.root
        return min(online,key=lambda i:(clearance_risk(i)+np.linalg.norm(self.robots[i].xy),i))

    def replan_power(self, notice):
        self.finished = self.stopped = self.articulating = False
        self.completion_time = None
        self.deadline = self.data.time + self.config["simulation"]["max_time"]
        welded = set(self.docking.welds)
        previous_tasks = self.tasks
        pending = {mover:task for mover,task in previous_tasks.items()
                   if task.edge in welded and task.edge not in self.completed}
        for robot in self.robots.values():
            robot.drive()
        self.tasks = pending
        self.batches = []
        fallback = self.scenario.get("fallback_targets")
        if fallback is None:
            minimum = min(3,len(self.tree))
            fallback = {size:list(range(size)) for size in range(minimum,len(self.tree)+1)}
        try:
            earlier_root,self.root = self.root,self.choose_root()
            active = {role:index for role,index in self.mapping.items()
                      if role != 0 and index in previous_tasks and earlier_root == self.root}
            self.update_targets()
            previous = {**self.mapping,0:self.root}
            revised,cost = reallocate(self.tree,self.targets,previous,self.positions,self.failed,welded,
                                     fallback,active=active)
        except ValueError as error:
            self.abort(f"{notice}. {error}")
            return
        self.mapping,self.assignment_cost = revised,cost
        self.goal = len(revised)-1
        self.batches = stages_for(self.roles,self.mapping,welded,self.sequential)
        suffix = "full target" if len(revised) == len(self.tree) else "reduced target"
        if not pending:
            self.start_stage(previous_tasks)
        if not self.stopped:
            self.event(f"{notice}  |  Replanned {len(revised)}-module {suffix}")

    def abort(self, reason):
        self.stopped = True
        self.articulating = False
        for index in self.robots.keys()-self.failed:
            self.robots[index].drive()
        self.event(f"Assembly blocked  |  {reason}")

    def state(self,index):
        if index in self.failed:
            return State.FAILED
        if index == self.root:
            return State.ROOT
        if self.retreat is not None and self.retreat.mover == index:
            return State.RETREATING
        if index in self.tasks:
            return self.tasks[index].state
        if any(e.mover == index for e in self.completed):
            return State.DOCKED
        return State.IDLE

    def step(self):
        if self.stopped or self.finished:
            return
        if self.tick % self.control_ticks == 0:
            self.control()
        if not self.stopped and not self.finished:
            mujoco.mj_step(self.model,self.data)
        self.tick += 1

    def control(self):
        time = self.data.time
        if self.articulating:
            self.lift()
            return
        for index,robot in self.robots.items():
            point = robot.xy.copy()
            length = np.linalg.norm(point-self.trails[index][-1])
            if length > .0015:
                self.distance[index] += float(length)
                self.trails[index].append(point)
        if time >= self.deadline:
            self.abort("Simulation time limit reached")
            return
        if self.transition is not None:
            self.release_step()
            return
        failure = self.scenario.get("auto_failure")
        if self.auto_failure and failure and not self.auto_triggered and time >= failure["time"]:
            self.auto_triggered = True
            if failure["id"] not in self.failed:
                self.fail(failure["id"])
        if self.stopped or self.finished:
            return
        if not self.tasks or all(task.state == State.DOCKED for task in self.tasks.values()):
            self.start_stage()
            return
        commands = {}
        for index,task in self.tasks.items():
            if task.state != State.DOCKED:
                commands[index] = self.control_task(task,time)
            if self.stopped:
                return
        # Reserve a short sweep for each accepted navigation command. Command order is
        # the stage's priority order. The physical modules remain obstacles in A*.
        reserved = {}
        for index, command in commands.items():
            robot = self.robots[index]
            task = self.tasks[index]
            v,w = command
            intent = v*np.array([cos(robot.yaw),np.sin(robot.yaw)])
            if task.state == State.NAVIGATING and any(route_conflict(robot.xy,intent,self.robots[i].xy,vel,.101) for i,vel in reserved.items()):
                robot.drive()
                continue
            if index not in self.failed:
                robot.drive(v,w)
                reserved[index] = intent

    def control_task(self, task, time):
        edge = task.edge
        robot,target = self.robots[edge.mover],self.robots[edge.target]
        cfg = self.config["planning"]
        goal,normal,yaw = geometry(edge,robot,target,self.offset)
        staging = goal + cfg["staging_distance"]*normal
        barriers = tuple(self.obstacles.active.values())
        if task.state == State.CONNECTION_CHECK:
            if self.docking.confirmed(edge):
                if task.verify_since is None:
                    task.verify_since = time
                elif time-task.verify_since >= self.docking.tuning["confirmation_time"]:
                    task.state = State.DOCKED
                    self.completed.add(edge)
                    self.event(f"Verified R{edge.mover}:{edge.face} to R{edge.target}:{edge.target_face}")
            else:
                task.verify_since = None
            if time-task.started > 4.:
                self.abort(f"R{edge.mover} weld did not settle")
            return 0.,0.
        if time-task.started > cfg["retry_seconds"]:
            if task.retries >= 3:
                self.abort(f"R{edge.mover} timed out in {task.state}")
                return 0.,0.
            task.retries += 1
            self.retries += 1
            task.started = time
            task.state = State.PATH_PLANNING
            self.event(f"R{edge.mover} retry {task.retries}")
        if task.state in (State.ASSIGNED,State.WAITING,State.PATH_PLANNING):
            if time < task.next_plan:
                return 0.,0.
            obstacles = [other.xy.copy() for i,other in self.robots.items() if i != edge.mover]
            task.path = []
            for adjustment in (0.,-.022,.026,-.04,-.063,.052):
                candidate = staging+adjustment*normal
                if clear_barriers(candidate,goal,barriers):
                    task.path = route(robot.xy.copy(),candidate,obstacles,cfg,
                                      self.config["environment"]["half_extent"],barriers)
                    if task.path:
                        break
            task.next_plan = time+.45
            task.state = State.NAVIGATING if task.path else State.WAITING
            return 0.,0.
        if task.state == State.NAVIGATING:
            while task.path and np.linalg.norm(task.path[0]-robot.xy) < (.009 if len(task.path)>1 else .006):
                task.path.pop(0)
            if task.path:
                waypoint = task.path[0]
                direction = waypoint-robot.xy
                for index,other in self.robots.items():
                    separation = other.xy-robot.xy
                    if index != edge.mover and np.linalg.norm(separation) < .091 and direction@separation > .35*np.linalg.norm(direction)*np.linalg.norm(separation):
                        task.state = State.WAITING
                        return 0.,0.
                return drive_to(robot.xy,robot.yaw,waypoint,cfg["cruise_speed"])
            task.state = State.PRE_DOCK_ALIGNMENT
        if task.state == State.PRE_DOCK_ALIGNMENT:
            angle = wrap(yaw-robot.yaw)
            if abs(angle) > .065:
                return 0.,turn(angle)
            task.state = State.FINAL_APPROACH
        if not clear_barriers(robot.xy,goal,barriers):
            task.state = State.PATH_PLANNING
            return 0.,0.
        if self.docking.activate(edge):
            task.state = State.CONNECTION_CHECK
            task.started = time
            return 0.,0.
        # A T face approaches nose first, a B face tail first. Steer the signed
        # drive axis to an adaptive lookahead on the connector centerline.
        error = robot.xy-goal
        axial = float(error@normal)
        tangent = np.array([-normal[1],normal[0]])
        lateral = float(error@tangent)
        reference = yaw + atan2(lateral,max(.025,axial+.014))
        heading = wrap(reference-robot.yaw)
        sign = 1 if edge.face == "T" else -1
        speed = float(np.clip(axial*2.7,.012,cfg["dock_speed"]))
        if abs(heading) > .36:
            speed *= .2
        return sign*speed,turn(heading,gain=7.4,limit=2.6)
