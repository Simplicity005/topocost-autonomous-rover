# TopoCost: Elevation-Aware & Energy-Optimized Rover Path Planning

An autonomous off-road rover simulation built in **CoppeliaSim** and **Python** via the ZeroMQ Remote API. Instead of relying on flat 2D shortest-distance routing, **TopoCost** uses an onboard RGB-D depth camera to incrementally construct a 2.5D terrain elevation map in memory, compute local surface slope gradients, and dynamically replan paths that minimize battery expenditure and prevent rollover hazards.

---

## Project Status: Complete & Verified

| Module | Owner | Files | Status |
| :--- | :--- | :--- | :--- |
| **1. 3D Terrain & Onboard Perception** | Member 1 | `scenes/topocost_arena.ttt`, `build_arena.py`, `src/terrains.py`, `src/perception.py` | **Complete & Verified** |
| **2. Physics Costmap & Path Planner** | Member 2 | `src/config.py`, `src/costmap.py`, `src/planner.py` | **Complete & Verified** |
| **3. Rover Control, Master Loop & Telemetry** | Member 3 | `src/controller.py`, `main_loop.py`, `results/` | **Complete & Verified** |
| **End-to-End Integration** | Full Team | All Modules (`(-4.0, -4.0)` → `(3.5, 3.5)`) across 7 Synthetic + 2 Mars DEM Maps | **Complete & Benchmarked** |

### Key Completed Features
- [x] **Multi-Terrain & Mars HiRISE Arena Builder (`build_arena.py`, `src/terrains.py`)**: Generates $10\,\text{m} \times 10\,\text{m}$ heightfields in CoppeliaSim across **7 procedural presets** (`default`, `twin_peaks`, `ridge_saddle`, `craters`, `ridges`, `valley`, `plateaus`) as well as **real-world grayscale Mars HiRISE heightmaps** (`mars_1.png`, `mars_2.png`), with automatic start-pad leveling at `START_SURFACE_Z = -0.55 m`.
- [x] **Real-Time 2.5D Elevation Mapping (`src/perception.py`)**: Vectorized pixel-to-world 3D projection (`TerrainMapper`) updating a persistent $100 \times 100$ elevation grid ($0.1\,\text{m}$ per cell) from `/PioneerP3DX/DepthCamera` ($64 \times 64$ resolution) with exponential moving-average noise filtering.
- [x] **Physics-Informed Energy Costmap & Repeated A\* (`src/costmap.py`, `src/planner.py`)**: Evaluates cell-to-cell traversal cost in Joules (`E = m*g*max(0, dh) + mu*m*g*cos(theta)*dd`), enforces a `25°` rollover safety cutoff (`cost = inf`), and supports both `topocost` (energy-optimal) and `baseline` (2D shortest-distance) planning modes.
- [x] **Closed-Loop Pure Pursuit Control & Telemetry (`src/controller.py`, `main_loop.py`)**: Synchronous `50 ms` stepping via ZeroMQ, `15.0 N·m` wheel joint torque tuning (`setJointMaxForce`) for steep slope climbing, live 3D trajectory rendering inside CoppeliaSim, and per-terrain `.csv` + 3-panel `.png` benchmark logging.

---

## Validation Test Cases (1 Ideal + 2 Non-Ideal)

To verify reliability across nominal and extreme off-road conditions, both **Baseline** and **TopoCost** planners were validated across three test categories:

| Test Case | Category | Terrains Evaluated | Engineering Objective |
| :--- | :--- | :--- | :--- |
| **Case 1** | **Ideal Case** | `default`, `twin_peaks` | Smooth continuous elevation geometry with moderate slopes and unobstructed valley passes; verifies nominal waypoint tracking and energy savings over straight-line routing. |
| **Case 2** | **Non-Ideal Case 1 (Harsh Synthetic Relief)** | `craters`, `ridge_saddle`, `ridges`, `valley`, `plateaus` | High-relief obstacles with steep crater rims, sharp grade reversals, and narrow saddle passes; stress-tests `15.0 N·m` wheel motor torque, chassis clearance, and slope-avoidance detours. |
| **Case 3** | **Non-Ideal Case 2 (Real Planetary DEMs)** | `mars_1.png`, `mars_2.png` (Mars HiRISE) | Unstructured orbital planetary elevation data featuring dense aeolian ripple fields (`mars_1`) and a steep isolated massif (`mars_2`). |

=== Benchmark Summary Table ===

| Terrain | Base Dist (m) | Topo Dist (m) | Base Energy (J) | Topo Energy (J) | Energy Saved | Base Max Pitch | Topo Max Pitch |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| craters | 10.88 | 11.07 | 210.3 | 204.2 | +2.9% (+6.1 J) | 20.3° | 18.1° |
| mars_1 | 9.78 | 11.38 | 202.8 | 223.1 | -10.0% (-20.3 J) | 29.8° | 23.7° |
| mars_2 | 10.69 | 10.78 | 208.0 | 198.8 | +4.4% (+9.2 J) | 46.8° | 16.3° |
| twin_peaks | 16.56 | 12.26 | 377.2 | 195.5 | +48.2% (+181.7 J) | 20.1° | 4.3° |

---

## How to Run on Your Laptop (Step-by-Step Guide)

Follow these steps to run the simulation on **Windows, Linux, or macOS**:

### Step 1: Install Prerequisites
1. **Download & Install CoppeliaSim Edu (v4.7 or newer):**
   - Download from the official website: [https://www.coppeliarobotics.com/downloads](https://www.coppeliarobotics.com/downloads)
   - Extract/install and launch **CoppeliaSim**.
2. **Install Python (3.10 or newer) & Git:**
   - Verify in your terminal or VS Code PowerShell (`Ctrl + ~`):
     ```bash
     python --version
     git --version
     ```

---

### Step 2: Clone the Repository & Install Python Dependencies
Open a terminal (Linux/macOS) or VS Code PowerShell (Windows) and run:

```bash
git clone [https://github.com/Simplicity005/topocost-autonomous-rover.git](https://github.com/Simplicity005/topocost-autonomous-rover.git)
cd topocost-autonomous-rover
```

Create a virtual environment and install all required packages from `requirements.txt`:

**On Windows (VS Code PowerShell):**
```powershell
Set-ExecutionPolicy -Scope Process -ExecutionPolicy RemoteSigned
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
```

**On Linux / macOS:**
```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

---

### Step 3: Load the Arena Scene in CoppeliaSim
1. Open the **CoppeliaSim** application on your laptop.
2. In the top menu bar, click **File → Open scene...**
3. Browse to the cloned repository folder and select:
   ```text
   scenes/topocost_arena.ttt
   ```
4. **IMPORTANT — Do NOT click the Play button in CoppeliaSim:**
   - Leave the simulation **Stopped** inside CoppeliaSim. Python controls simulation startup, synchronous `50 ms` stepping, and shutdown automatically over ZeroMQ (port `23000`).

---

### Step 4: Spawn a Terrain (`build_arena.py`)
With CoppeliaSim open and **Stopped**, choose either a procedural terrain preset or a Mars HiRISE heightmap:

* **Option A — Procedural Terrain Presets** (`default`, `twin_peaks`, `ridge_saddle`, `craters`, `ridges`, `valley`, `plateaus`):
  ```bash
  python build_arena.py --terrain craters
  ```

* **Option B — Real Mars HiRISE Heightmaps** (`mars_1.png` or `mars_2.png`):
  ```bash
  python build_arena.py --heightmap mars_1.png --max-height 1.0
  ```

---

### Step 5: Run the Simulation from Your Terminal (`main_loop.py`)
Keep **CoppeliaSim** open and run either planning mode:

#### 1. Run Full **TopoCost** Mode (Energy-Optimal Path Planner)
Scans terrain with the depth camera, draws a **green 3D path** on the surface, and routes around steep inclines to conserve battery:
```bash
python main_loop.py --mode topocost
```

#### 2. Run **Baseline** Mode (Shortest 2D Distance Planner)
Draws a **red 3D path** and plans purely by 2D geometric distance for direct comparison:
```bash
python main_loop.py --mode baseline
```

> **Note Between Runs:** Before switching modes (`baseline` vs. `topocost`) or building a new terrain, reload `scenes/topocost_arena.ttt` in CoppeliaSim (while **Stopped**) so `/PioneerP3DX` resets cleanly to `(-4.0, -4.0)`.

#### 3. Standalone Controller & Module Tests (Optional)
```bash
# Test only Pure Pursuit waypoint tracking along a fixed S-curve
python main_loop.py --mock

# Test live 2.5D depth-camera elevation mapping (requires CoppeliaSim open)
python -m src.perception

# Test Baseline vs. TopoCost A* planner offline (no CoppeliaSim needed)
python -m src.planner
```

---

### Step 6: View the Results
As soon as the rover reaches `(3.5, 3.5)` (or if you stop early with `Ctrl+C`):
1. CoppeliaSim automatically stops the simulation.
2. A **3-panel Matplotlib window** pops up showing:
   - **Panel 1:** Rover 2D Trajectory (`X` vs `Y` in meters)
   - **Panel 2:** Virtual Battery State of Charge (`SoC %`) over time
   - **Panel 3:** Rover Pitch Angle (`deg`) over time
3. Both result files are saved automatically to the `results/` folder tagged by terrain and mode:
   - `results/<terrain>_<mode>.csv` — Full timestamped telemetry (`time_s`, `x_m`, `y_m`, `z_m`, `pitch_deg`, `roll_deg`, `energy_j`, `soc_pct`)
   - `results/<terrain>_<mode>.png` — High-resolution 3-panel benchmark plot

---

## Troubleshooting Common Laptop Issues

- **`ConnectionRefusedError` or Script Hangs at `"Connecting to CoppeliaSim via ZeroMQ..."`:**
  - Make sure **CoppeliaSim** is open and running before executing `build_arena.py` or `main_loop.py`.
  - Make sure no previous simulation is paused or running inside CoppeliaSim (click the **Stop** square button in CoppeliaSim's top toolbar, then re-run).
- **`ModuleNotFoundError: No module named 'coppeliasim_zmqremoteapi_client'`:**
  - Make sure your `.venv` virtual environment is activated (`.\.venv\Scripts\Activate.ps1` on Windows or `source .venv/bin/activate` on Linux/macOS).
- **Rover Spawns Below Terrain or Stalls on Steep Rims:**
  - Ensure you ran `build_arena.py` after opening `scenes/topocost_arena.ttt` so `/Terrain` is vertically aligned to `START_SURFACE_Z = -0.55 m` and wheel motor torque is initialized to `15.0 N·m`. Always reload `scenes/topocost_arena.ttt` before starting a new run.

---

## System Architecture & Physics Model

1. **Onboard 3D Perception (`src/perception.py`)**: Extracts real-time depth buffers from `/PioneerP3DX/DepthCamera` (`64×64`, `60°` FOV, `0.10m–3.50m` range), projects pixels into the CoppeliaSim world frame, and updates a `100×100` elevation grid (`0.1m` resolution over a `10m × 10m` arena).
2. **Physics-Informed Energy Costmap (`src/costmap.py` & `src/planner.py`)**:
   - **Energy Formula**: `E(A -> B) = m * g * max(0, dh) + mu * m * g * cos(theta) * dd`
   - **Constants**: `m = 10.0 kg`, `g = 9.81 m/s²`, `mu = 0.15`, `battery_capacity = 2500.0 J`
   - **Rollover Safety**: Slopes exceeding `theta > 25°` (`0.436 rad`) are assigned infinite cost.
3. **Closed-Loop Control & Telemetry (`src/controller.py` & `main_loop.py`)**: Drives `/PioneerP3DX` along planned waypoints using Pure Pursuit lookahead + proportional yaw steering with `15.0 N·m` max joint torque, renders 3D trajectories inside CoppeliaSim, and logs energy and stability metrics.

---

## Repository Structure

```text
topocost-autonomous-rover/
├── scenes/
│   └── topocost_arena.ttt              # CoppeliaSim 10x10m uneven terrain & Pioneer P3-DX scene
├── src/
│   ├── __init__.py
│   ├── config.py                       # Shared arena, grid, and physics parameters
│   ├── terrains.py                     # 7 procedural terrain generators + heightmap DEM loader
│   ├── perception.py                   # Member 1: Depth camera projection & 2.5D map memory
│   ├── costmap.py                      # Member 2: Slope gradient & battery energy model
│   ├── planner.py                      # Member 2: Baseline A* vs. TopoCost Energy A*
│   └── controller.py                   # Member 3: Pure Pursuit controller, 3D path drawing & telemetry
├── results/
│   ├── <terrain>_<mode>.csv            # Per-terrain Baseline & TopoCost telemetry logs
│   └── <terrain>_<mode>.png            # Per-terrain 3-panel trajectory, battery SoC, and pitch plots
├── build_arena.py                      # Procedural & Mars DEM CoppeliaSim terrain builder
├── main_loop.py                        # Master synchronous ZeroMQ simulation runner
├── mars_1.png                          # Mars HiRISE orbital heightmap (aeolian ripple field)
├── mars_2.png                          # Mars HiRISE orbital heightmap (steep central massif)
├── requirements.txt                    # Python package dependencies
└── README.md
```