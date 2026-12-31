# ApprenticeF1 — Phase 2 Setup Guide
  
Welcome to Phase 2! For this phase we will be using a host of new tools, such as the Linux FreeRTOS simulator, the CMake build system, Github, and the MuJoCo physics simulator.
  
> **Windows Users:** Do **not** build this directly in PowerShell/CMD. Use **WSL2 (Ubuntu 22.04 or 24.04)** and clone the repo inside your Linux home directory (`~/ApprenticeF1`), **not** under `/mnt/c/...`
  
---

## About Editors (VS Code vs. STM32CubeIDE)
  
I strongly recommend you download VSCode for Phase 2. It is pre-configured in `.vscode/` so you can press **F5** to build and debug with GDB, gives you a proper terminal (with seamless WSL2 support).
  
You do not have to uninstall STM32CubeIDE — you are welcome to keep using it whenever flashing your Blue Pill. Just note that CubeIDE's built-in terminal is kind of trash, so open a real terminal alongside it for Git and the simulator.
  
*(Optional later: if you want faster CLI/VS Code builds for the Blue Pill too, install ST's **STM32CubeCLT** bundle — the `docs/STM32F103.svd` is included for peripheral debugging.)*
  
---

## 1. Required Tools

Install the following packages with your Linux shell:
```bash
sudo apt update
sudo apt install -y \
git build-essential cmake gdb \
python3 python3-venv python3-pip \
libgl1 libglfw3
```
  
### Desktop / GUI Tools (install natively on your OS)
- **VS Code** — when you open this repo, click **Install** when prompted for recommended extensions (`C/C++`, `CMake Tools`, and `WSL` on Windows).
- **PlotJuggler** (replaces Serial Studio) — download the latest installer/AppImage from the [PlotJuggler GitHub Releases](https://github.com/facontidavide/PlotJuggler/releases) page.
- **GitHub CLI (`gh`)** *(optional)* — handy for opening and reviewing Pull Requests from the terminal.
  
*(You do **not** need `arm-none-eabi-gcc`, `gdb-multiarch`, or `STM32CubeCLT` to start Phase 2 — simulator builds use your laptop's native compiler.)*
  
---
  
## 2. First-Time Repo Setup
  
```bash
git clone https://github.com/Amin-Mustafa/ApprenticeF1 ~/ApprenticeF1
cd ~/ApprenticeF1
  
# Create Python virtual environment
python3 -m venv .venv
source .venv/bin/activate
pip install --upgrade pip
pip install -r Tools/sim/requirements.txt
  
# Verify core tools
git --version
gcc --version | head -n1
cmake --version | head -n1
gdb --version | head -n1
python3 -c "import mujoco, viser; print('Python sim stack OK:', mujoco.__version__)"
```
  
---
  
## 3. Test build
  
```bash
# Configure and build (unit tests + sim firmware)
cmake -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build -j
  
# Run unit tests (with AddressSanitizer + UndefinedBehaviorSanitizer)
ctest --test-dir build --output-on-failure
```
  
In **VS Code**, opening the folder automatically gives you:
- **Build & Test tasks** (`Terminal → Run Build Task...`)
- **F5 Debugging** (`Debug sim_app (GDB)`) — builds and launches `sim_app` under GDB; then start the MuJoCo runner in a terminal tab.
  
---
  
## 4. Network Ports Used
  
| Tool | Protocol & Port | Notes |
|---|---|---|
| `sim_app` ↔ `mujoco_runner.py` | **TCP `9872`** | Lockstep physics bridge |
| `cli.py` → `mujoco_runner.py` | **TCP `9871`** | Interactive buttons, CLI commands, and disturbances |
| Telemetry bridge → **PlotJuggler** | **UDP `9872`** | Change PlotJuggler's UDP Server port from `9872` to `9872` to avoid confusion |
| Browser 3D Viewer (`--viewer viser`) | **HTTP `8080`** | Open `http://localhost:8080` in your browser |
  
---
  
## 5. Common Setup Pitfalls
  
| Symptom | Fix |
|---|---|
| `permission denied` on `.sh` scripts or `\r` line-ending errors | Clone inside WSL (`~/...`), **not** `/mnt/c/...`. Run `git config --global core.autocrlf input`. |
| MuJoCo window fails to open / `GLFW error` in WSL2 | Run with `--viewer viser` instead of `--viewer native` and open `http://localhost:8080` in your browser. |
| `pip install` fails with `externally-managed-environment` | Activate the venv first: `source .venv/bin/activate`. |
| VS Code on Windows can't find `gcc`/`cmake`/`gdb` | Make sure you opened the folder via **Remote-WSL** (bottom-left blue `><` icon → *Connect to WSL*). |
| `cmake` cannot find a compiler | Re-run `sudo apt install build-essential cmake`. |