# SMORES-EP live simulation

A standalone MuJoCo reconstruction of the connector-level self-assembly experiments from [Liu, Lin, Kim, and Yim](https://arxiv.org/abs/2104.00800). It runs an interactive physics simulation and a fleet dashboard on one local desktop. Simulation outputs are CSV, JSON, PNG screenshots, and PNG plots.

## Ubuntu setup

See [instruction.md](instruction.md) for installation, launch, and a walkthrough of the custom shape editor.

From this project directory, create a virtual environment and install the Python dependencies. Python 3.11 or newer is supported. The system needs an OpenGL-capable desktop to display the viewer.

```bash
sudo apt install python3 python3-venv libgl1 libegl1 libxrandr2 libxi6 libxcursor1 libxinerama1 fonts-dejavu-core
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python main.py
```

The local virtual environment already contains the dependencies on the machine where this was built. Ubuntu Wayland sessions with an X11 display use the XWayland GLFW library for predictable swap timing. To explicitly select the native Wayland library, set `PYGLFW_LIBRARY_VARIANT=wayland`.

## Live controls

Use the right-hand panel to run the **Manipulator**, **Fault recovery**, or **Holonomic** demonstration. The Fault recovery button automatically disables R4 after four simulated seconds.

Choose **Line**, **Elbow**, **Tee**, **Cross**, or **Zigzag** to start a shape with a nine-module fleet. The **Power** switch on each fleet row disables or enables that module. The planner uses an available spare to keep the full target when possible. If there are too few modules, it builds a smaller version where the shape supports one. The panel reports when it needs more modules or a path is blocked.

Disabled modules stay in the arena as collision obstacles. Power changes replan in place, and re-enabling a module can extend a completed reduced shape.

### Reconfigure in place

1. Choose **Cross** and let it assemble.
2. Choose **Line**. The simulator keeps the welds shared by the two targets, releases the side branches, and plans from the modules' current positions.
3. Turn a module **OFF** during release or navigation. The planner uses the remaining modules and keeps collision checking the powered-off body.

The first shape selection from a research demonstration opens the nine-module shape arena. After that, the shape buttons retain the live arena, obstacles, and power settings. **Restart** explicitly returns modules to their configured starting poses and clears the obstacles. Choosing a demonstration restores its standard initial fleet.

### Draw a custom shape

Click **Draw custom**, toggle squares on the grid, and choose **Build live**. The center is the root and every tile must connect to it through a shared edge. The planner validates the footprint and chooses a connector tree and docking order. Applying the drawing uses the current fleet and preserves the arena, module poses, power settings, and obstacles. Custom drawings require the exact number of usable modules for the footprint.

### Place obstacles

Select **Place obstacle**, then click empty floor in the viewport to add a physical barrier. **Remove one** lets you click an orange barrier to take it out. **Clear obstacles** removes all barriers. Click the active tool again or press **Esc** to leave placement mode. Overhead view (**2**) makes it easier to place barriers accurately.

Obstacle edits invalidate active routes. The planner attempts a detour if an alternate route is available. A barrier can also block the docking lane itself. Remove it or select a different target when the simulator reports a blocked assembly.


| Control | Action |
|---|---|
| Space | Pause or resume |
| R | Restart from the configured poses with the current Power settings |
| N | Run until the next stage begins, then pause |
| 1 · 2 · 3 | Isometric · overhead · selected module |
| Left drag · wheel | Orbit · zoom |
| Tab or click a fleet row | Select a module |
| H | Toggle planned paths and trails |
| F | Toggle power for the selected module |
| D | Release the selected docked module's parent weld after completion and mark the topology incomplete |
| P | Save a PNG of the current viewport and dashboard |
| Esc | Close the desktop simulator |

The viewport shows robot IDs, current paths, past trajectories, and target slots. The dashboard shows the active topology, connector confirmation, fleet pose, and assignment cost. Docked links are green. Failed modules retain their physical bodies and collision geometry.

## Experiments and results

```bash
# Live modes
.venv/bin/python main.py --scenario original_7_modules --record
.venv/bin/python main.py --scenario fault_recovery
.venv/bin/python main.py --scenario holonomic_9_modules
.venv/bin/python main.py --shape line --disable 4

# Repeatable physics and comparison
.venv/bin/python main.py --scenario original_7_modules --headless
.venv/bin/python main.py --scenario fault_recovery --headless --auto-fault --record
.venv/bin/python main.py --scenario original_7_modules --compare
.venv/bin/pytest -q
```

When launching the fault-recovery scenario from the command line, press **F** while R4 is still undocked. `--auto-fault` applies the same failure at 4 simulated seconds. The configured fallback targets have six and five roles. Reallocation holds established welds and preserves the root. A fallback uses compatible leaf removals if a preferred leaf is already welded. If no five-module or larger target remains feasible, the dashboard reports the reason.

`--record` produces still images. Use `--output DIR` to keep captures from different runs. A GUI run saves metrics when the window closes. Headless runs save immediately. Time measures the operation from the first assembly stage through the last verified dock. The original arm-lift phase runs after that measurement. Travel distance uses sampled chassis XY trajectories. Parallel operations counts the dock tasks scheduled in batches with more than one operation.

## Physics and scope

- The mobile manipulator uses the seven published poses, published face-level operations and root batching, and the reference assignment as a validation case. Euclidean Hungarian assignment is computed from the planar topology and current starting positions.
- The nine-module scenario uses the published holonomic vehicle starting poses and connector sequence. It builds the structure using differential-drive modules. The separate coordinated vehicle driving demonstration is outside this simulation.
- The RC car configuration captures the published poses and topology. Its command reports an incomplete scenario because the counterweighted helper has no implemented lift and delivery controller.
- The published nominal width is 80 mm, and the tilt range is ±90°. Component geometry, inertia, torque, controller gains, support skids, and docking tolerances are simulation assumptions. The raised arm uses a tuned tilt sequence and simplified connector geometry, and is an approximation of the hardware's final pose.
- Wheels, pan, and tilt are actuated MuJoCo joints. Robots translate via wheel-ground contact. Feedback uses MuJoCo state as a substitute for motion capture. A* uses a 100 mm baseline grid, a 25 mm refinement and an inflated footprint. Compatibility checks include predicted short-horizon motion, pose, opposing face normals, and relative site velocity.
- The magnetic connection model uses staged capture and stronger load-bearing site weld tuning. Activation requires nearby compatible connectors with free ports, and success requires stable physical attachment over multiple controller updates. There is no electromagnetic field or break-force model. Disabled pan and tilt joints have a small passive gearbox holding torque to retain the connector pose.
- `models/generated/scene.xml` is the generated model for the seven-module desktop run. Docking welds start inactive. The simulation loads the declarative configuration at launch and constructs the model in memory.

## Optional ROS 2

Run with `--ros2` from a Python environment with the sourced ROS 2 distribution, `rclpy`, `geometry_msgs`, and `std_msgs`. The bridge exposes read-only telemetry. It publishes `geometry_msgs/Pose2D` to `/smores/robot_<id>/pose` and JSON `std_msgs/String` messages to `/smores/robot_<id>/status` and `/smores/fleet/{status,topology,assembly_state,paths}`.

The status payload contains robot state or fleet time and offline IDs. Topology contains pairs of `[robot ID, face]` ports. Assembly state contains stage and verified/required weld counts. Paths map robot IDs to XY waypoints. Run `python -m ros2.monitor` to print fleet assembly updates. The simulation retains control of the actuator commands locally. The bridge's transport with a ROS 2 installation has not been exercised on this machine.
