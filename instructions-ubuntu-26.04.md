# Run SMORES-EP on Ubuntu 26.04 LTS

These steps use **Ubuntu 26.04 LTS (Resolute Raccoon)** and its system Python 3.14. Use a graphical desktop session for the interactive simulator. [Ubuntu 26.04 LTS release notes](https://documentation.ubuntu.com/release-notes/26.04/summary-for-lts-users/)

## 1. Install packages and get the project

```bash
sudo apt update
sudo apt install git python3 python3-venv libgl1 libegl1 libxrandr2 libxi6 libxcursor1 libxinerama1 fonts-dejavu-core
git clone https://github.com/YasH-cloud-cmd/smores-ep-live-simulator.git
cd smores-ep-live-simulator
```

If you already downloaded the project, open a terminal in the folder containing `main.py`.

## 2. Create the environment and install dependencies

```bash
python3 -m venv .venv
.venv/bin/python -m pip install --upgrade pip
.venv/bin/python -m pip install -r requirements.txt
```

The pip package includes the MuJoCo library. [MuJoCo installation documentation](https://mujoco.readthedocs.io/en/stable/python.html#installation)

## 3. Start the simulator

```bash
.venv/bin/python main.py --shape cross
```

Once the Cross assembles, click **Draw custom**, select connected squares, and click **Build live**. See the [controls and drawing guide](instruction.md#launch-and-draw-a-shape).

## Checks and troubleshooting

```bash
# Run the physics simulation without opening a window
.venv/bin/python main.py --shape cross --headless

# Run the test suite
.venv/bin/python -m pytest -q
```

If the headless run works but the window fails to open, run the graphical command from the desktop and check whether `DISPLAY` or `WAYLAND_DISPLAY` is set. If the XWayland viewer fails on a Wayland desktop, try `PYGLFW_LIBRARY_VARIANT=wayland .venv/bin/python main.py --shape cross`.
