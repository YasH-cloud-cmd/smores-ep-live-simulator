# Run the SMORES-EP simulator

## Install on Ubuntu

Use a graphical Ubuntu desktop with OpenGL and Python 3.11 or newer. Open a terminal in the project's root directory, where `main.py` is located.

```bash
sudo apt update
sudo apt install python3 python3-venv libgl1 libegl1 libxrandr2 libxi6 libxcursor1 libxinerama1 fonts-dejavu-core
python3 -m venv .venv
.venv/bin/python -m pip install --upgrade pip
.venv/bin/python -m pip install -r requirements.txt
```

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

If the window fails to open, run the interactive command from a desktop session and verify that `DISPLAY` or `WAYLAND_DISPLAY` is set. Use `--headless` on a machine without a graphical session. ROS 2 is optional.
