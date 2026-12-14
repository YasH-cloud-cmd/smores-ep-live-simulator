# Run SMORES-EP on Windows

These steps use **PowerShell** on 64-bit Windows with Python 3.13. Run the graphical simulator from your Windows desktop with an OpenGL-capable graphics driver.

## 1. Install Python and get the project

Install **Python 3.13 (64-bit)** from [python.org](https://www.python.org/downloads/windows/). Open a new PowerShell window and run `py -3.13 --version` to check that the launcher finds it.

If you have [Git for Windows](https://git-scm.com/install/windows), clone the repository:

```powershell
git clone https://github.com/YasH-cloud-cmd/smores-ep-live-simulator.git
Set-Location smores-ep-live-simulator
```

You can also extract the [project ZIP](https://github.com/YasH-cloud-cmd/smores-ep-live-simulator/archive/refs/heads/main.zip) and open PowerShell in the extracted folder. Run the remaining commands from the folder containing `main.py`.

## 2. Create the environment and install dependencies

```powershell
py -3.13 -m venv .venv
.\.venv\Scripts\python.exe -m pip install --upgrade pip
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```

These commands use the virtual environment's Python directly. If `py` is unavailable and `python --version` shows 3.13, use `python -m venv .venv` instead. [Python on Windows](https://docs.python.org/3.13/using/windows.html)

## 3. Start the simulator

```powershell
.\.venv\Scripts\python.exe main.py --shape cross
```

Once the Cross assembles, click **Draw custom**, select connected squares, and click **Build live**. See the [controls and drawing guide](instruction.md#launch-and-draw-a-shape).

## Checks and troubleshooting

```powershell
# Run the physics simulation without opening a window
.\.venv\Scripts\python.exe main.py --shape cross --headless

# Run the test suite
.\.venv\Scripts\python.exe -m pytest -q
```

If the headless run works but the window fails to open, try launching from the local desktop and check your graphics driver. The viewer uses OpenGL. [MuJoCo rendering documentation](https://mujoco.readthedocs.io/en/4.1.0/programming/rendering.html)
