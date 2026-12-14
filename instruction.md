# Run the SMORES-EP simulator

## Installation and platform commands

- [Windows setup and launch](instructions-windows.md)
- [Ubuntu 26.04 LTS setup and launch](instructions-ubuntu-26.04.md)

The command examples below use Ubuntu paths. The Windows guide shows the PowerShell equivalents.

## Launch and draw a shape

```bash
.venv/bin/python main.py --shape cross
```

1. Let the Cross assemble. Click **Draw custom** in the right panel.
2. Click grid squares to add or remove tiles. The center tile anchors the drawing. Draw at least two tiles and connect every tile to the center through shared edges. Each tile uses one module, with a maximum of nine in the shape arena.
3. Click **Build live**. The simulator plans from the current poses, keeps compatible welds, and releases the others. The drawing defines the exact footprint. If there are too few usable modules or a docking lane is blocked, the simulator reports the problem.
4. Use the **ON/OFF** button next to a module to toggle power. Disabled modules remain physical objects. Use **Place obstacle**, then click an empty spot on the arena floor. Use **Remove one** and click an obstacle to remove it, or use **Clear obstacles**.

For a quick custom target, keep the center tile, add the squares immediately above and to the right, then add a square above the upper tile. The diagram uses the anchor module's orientation. On a closed outline the simulator builds a connected tree of welds that occupies the drawn footprint.

| Control | Action |
| --- | --- |
| **Space** | Pause or resume |
| **1**, **2**, **3** | Isometric, overhead, or module camera |
| **Tab**, then **F** | Select a module and toggle power |
| **H** | Show or hide paths |
| **P** | Save a still screenshot |
| **R** | Restart the current shape from its configured starts and clear obstacles |
| **Esc** | Close the editor or obstacle tool, or exit the viewer |

## Other ways to run

```bash
# The full mobile manipulator demonstration
.venv/bin/python main.py --scenario original_7_modules

# Cross with module R4 powered off at startup
.venv/bin/python main.py --shape cross --disable 4

# Run without a desktop and save metrics
.venv/bin/python main.py --shape cross --headless

# Run the test suite
.venv/bin/pytest -q
```

Use `--record` to save PNG snapshots, plots, and metrics. Outputs go to `results/` by default. Use `--output DIR` to select another directory.

ROS 2 is optional.
