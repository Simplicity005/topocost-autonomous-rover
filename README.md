# TopoCost: Elevation-Aware & Energy-Optimized Rover Path Planning (D\* Lite + A\*)

An autonomous off-road rover simulation built in **CoppeliaSim** and **Python** via the ZeroMQ Remote API, powered by a **4WD Robotnik Summit XL** rover with independent spring-damper suspension and a calibrated onboard `64×64` RGB-D depth camera. Instead of relying on standard shortest-distance routing, **TopoCost** uses physics-informed mechanical energy costs (gravitational climb work + rolling resistance) inside an **incremental D\* Lite** (and Repeated A\*) planner to find the lowest-battery-drain, rollover-safe trajectory — while fusing live onboard depth-camera observations to dodge unmapped obstacles in real time.

---

## Project Status: Complete & Benchmarked (36 D\* Lite Runs Across 9 Terrains)

| Module | Owner | Files | Status |
| :--- | :--- | :--- | :--- |
| **1. 3D Terrain, Rover & Onboard Perception** | Member 1 | `scenes/topocost_arena.ttt`, `build_arena.py`, `src/terrains.py`, `src/rover_builder.py`, `src/perception.py` | **Complete & Verified** |
| **2. Physics Costmap, D\* Lite & A\* Planners** | Member 2 | `src/config.py`, `src/costmap.py`, `src/dstar_lite.py`, `src/planner.py` | **Complete & Verified** |
| **3. 4WD Control, GUI, Master Loop & Analytics** | Member 3 | `src/controller.py`, `main_loop.py`, `gui.py`, `compare_results.py`, `generate_summary_charts.py`, `results/` | **Complete & Verified** |
| **End-to-End 36-Run D\* Lite Benchmark** | Full Team | 9 Terrains × 2 Map Modes (`hybrid`, `local`) × 2 Cost Functions (`baseline`, `topocost`) | **Complete (`18/18` TopoCost Goal Reached — 100%)** |

### Key Features
- [x] **Incremental TopoCost D\* Lite (`src/dstar_lite.py`) + Repeated A\* (`src/planner.py`)**: Full Koenig & Likhachev D\* Lite search supporting asymmetric gravitational climb costs (`E = m*g*max(0, dh) + mu*m*g*cos(theta)*dd`, `m = 10 kg`, `mu = 0.07`), `25°` rollover safety cutoff, `0.5m` arena border safety margin, and circular obstacle inflation (`0.40m` clearance radius).
- [x] **True Hybrid Mode — Global Orbital DEM + Live Unmapped Obstacle Avoidance (`main_loop.py`, `src/perception.py`)**:
  - **Hybrid Mode (`--map-mode hybrid`)**: Initializes with the full `100×100` orbital DEM (`ground_truth_elevation.npy`) for global energy optimality, while continuously scanning ahead every `0.20s` with `DepthCamera` (`detect_unmapped_obstacles`). Any unmapped boulder/crate protruding `> 0.14m` above the local orbital terrain triggers incremental D\* Lite path repair in milliseconds (**verified live**: `1.3 ms`, `36` expanded nodes, `0.75m` obstacle clearance, zero collision).
  - **Onboard Camera Only (`--map-mode local`)**: Starts blind (`0.0m` assumption) and incrementally maps and replans using only `DepthCamera` every `0.40s`.
- [x] **4WD Robotnik Summit XL Platform (`src/rover_builder.py`, `scenes/topocost_arena.ttt`)**: Built-in CoppeliaSim 4WD off-road rover with independent 4-wheel suspension, `4 × 50 N·m` torque, `1.8` tire friction, and a calibrated `64×64` (`60°` FOV, `20°` downward tilt) RGB-D `DepthCamera`.
- [x] **Multi-Terrain & Mars HiRISE Arena Builder (`build_arena.py`, `src/terrains.py`)**: Generates `10m × 10m` heightfields across **7 procedural presets** (`default`, `twin_peaks`, `ridge_saddle`, `craters`, `ridges`, `valley`, `plateaus`) and **2 real Mars HiRISE orbital DEMs** (`mars_1.png`, `mars_2.png`), with exact `Z = 0.000m` start-pad leveling and perimeter safety guardrails (`±5.0m`).
- [x] **Cross-Platform Control Panel GUI (`gui.py`)**: Pure-Python `tkinter`/`ttk` desktop app compatible with **Windows, Linux, and macOS** — pick terrain, cost function (`TopoCost` vs `Baseline`), planner (`D* Lite` vs `Repeated A*`), map mode (`Hybrid` vs `Local`), drop unmapped obstacles live mid-run (`+ Drop Obstacle`), manually clear 3D path lines (`Clear Paths`), and generate benchmark plots.

---

## Complete 9-Terrain D\* Lite Benchmark Results (Robotnik Summit XL)

![Complete 9-Terrain Benchmark Summary](results/summary_overall_benchmark.png)

### 1. Hybrid D\* Lite (`--map-mode hybrid` — Global Orbital DEM + Live Camera Obstacles)

| Terrain | Base Dist (m) | Topo Dist (m) | Base Energy (J) | Topo Energy (J) | Energy Saved | Base Max Pitch | Topo Max Pitch | 4-Curve Report |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | :--- |
| **`default`** | 11.21 | 12.76 | 146.3 | **90.6** | **+38.1% (+55.7 J)** | 25.0° | **1.1°** | [summary_default.png](results/default/summary_default.png) |
| **`twin_peaks`** | 11.72 | 12.86 | 124.1 | **95.3** | **+23.2% (+28.7 J)** | 9.0° | **1.7°** | [summary_twin_peaks.png](results/twin_peaks/summary_twin_peaks.png) |
| **`ridge_saddle`** | 11.28 | 11.44 | 113.2 | **93.7** | **+17.2% (+19.5 J)** | 17.9° | **8.8°** | [summary_ridge_saddle.png](results/ridge_saddle/summary_ridge_saddle.png) |
| **`ridges`** | 10.45 | 11.71 | 128.1 | **113.0** | **+11.7% (+15.0 J)** | 13.1° | **12.7°** | [summary_ridges.png](results/ridges/summary_ridges.png) |
| **`mars_2`** | 11.19 | 11.37 | 127.9 | **123.3** | **+3.6% (+4.6 J)** | 17.9° | **13.5°** | [summary_mars_2.png](results/mars_2/summary_mars_2.png) |
| **`plateaus`** | 10.44 | 10.47 | 95.1 | **94.2** | **+0.9% (+0.9 J)** | 14.4° | 14.4° | [summary_plateaus.png](results/plateaus/summary_plateaus.png) |
| **`mars_1`** | 10.59 | 11.09 | 149.7 | **149.2** | **+0.3% (+0.5 J)** | 27.2° | **25.8°** | [summary_mars_1.png](results/mars_1/summary_mars_1.png) |
| **`craters`** | 10.46 | 10.45 | 118.6 | **118.5** | **+0.1% (+0.1 J)** | 23.0° | 23.2° | [summary_craters.png](results/craters/summary_craters.png) |
| **`valley`** | 10.46 | 10.46 | 81.4 | 81.4 | +0.0% (+0.0 J) | 4.6° | 4.6° | [summary_valley.png](results/valley/summary_valley.png) |

### 2. Onboard Camera Only (`--map-mode local` — Blind Start, Incremental D\* Lite)

| Terrain | Base Dist (m) | Topo Dist (m) | Base Energy (J) | Topo Energy (J) | Energy Saved | Base Max Pitch | Topo Max Pitch |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| **`default`** | 10.44 | 12.38 | 171.9 | **92.0** | **+46.5% (+79.9 J)** | 31.5° | **1.8°** |
| **`craters`** | 21.58 | 15.70 | 279.7 | **205.8** | **+26.4% (+73.9 J)** | 23.4° | **23.3°** |
| **`twin_peaks`** | 11.85 | 12.78 | 125.9 | **97.8** | **+22.3% (+28.1 J)** | 11.5° | **2.2°** |
| **`ridges`** | 11.04 | 11.60 | 141.8 | **116.9** | **+17.5% (+24.8 J)** | 15.7° | **11.6°** |
| **`ridge_saddle`** | 11.58 | 11.57 | 111.4 | **97.7** | **+12.3% (+13.8 J)** | 21.4° | **7.9°** |
| **`mars_1`** | 14.61* *(stalled)* | **16.58** *(reached)* | 223.0* | **211.6** | **+5.1% (+11.4 J)** | 41.2° | **18.1°** |
| **`plateaus`** | 10.45 | 10.56 | 95.1 | **94.2** | **+0.9% (+0.9 J)** | 14.4° | **14.2°** |
| **`valley`** | 10.46 | 10.46 | 81.4 | 81.4 | +0.0% (+0.0 J) | 4.6° | 4.6° |
| **`mars_2`** | 11.07 | 11.76 | 126.5 | 127.4 | -0.6% (-0.8 J) | 17.6° | **17.4°** |

### Terrain-by-Terrain Observations
- **`default` (Central Hill & Mound):** Strongest TopoCost showcase. Hybrid Baseline climbed partway over the `1.09m` hill (`146.3 J`, `25.0°` pitch) and Local Baseline climbed straight up (`171.9 J`, `31.5°` pitch), whereas TopoCost D\* Lite hugged the flat outer basin (`90.6 J` hybrid / `92.0 J` local, peak pitch **`1.1°–1.8°`**), saving **`+38.1%` (hybrid)** and **`+46.5%` (local)**.
  ![Default Terrain Summary](results/default/summary_default.png)
- **`twin_peaks` (Twin Peaks & Valley):** TopoCost routed cleanly around the flat outer valley (`95.3 J` hybrid / `97.8 J` local, **`1.7°–2.2°` pitch**), saving **`+23.2%` (hybrid)** and **`+22.3%` (local)** while arriving ~`6–7s` faster.
- **`ridge_saddle` (Steep Ridge & Saddle Pass):** TopoCost consistently found the lower saddle pass, saving **`+17.2%` (hybrid)** and **`+12.3%` (local)** while cutting peak pitch by more than **half** (`17.9° → 8.8°` hybrid; `21.4° → 7.9°` local).
- **`craters` & `ridges`:** On `ridges`, TopoCost weaved through troughs between rolling waves to save **`+11.7%` (hybrid)** and **`+17.5%` (local)**. On `craters`, both converged to the optimal corridor in Hybrid mode (`118.5 J`), while in blind Local mode TopoCost avoided costly crater-rim backtracking to save **`+26.4%` (`73.9 J`)**.
- **`mars_1` & `mars_2` (Real Mars HiRISE Orbital DEMs):** On `mars_2`, Hybrid TopoCost followed the lowland canyon (`123.3 J`, **`13.5°` pitch** vs Baseline `17.9°`, **`+3.6%` saved**). On `mars_1`'s steep aeolian ripple field, Local Baseline stalled at `41.2°` pitch, while **TopoCost D\* Lite reached the goal in both Hybrid and Local modes** (keeping Local max pitch down to **`18.1°`**).
  ![Mars 2 Terrain Summary](results/mars_2/summary_mars_2.png)
- **`plateaus` & `valley`:** On `valley`, the flat floor runs directly along `(-4, -4) → (3.5, 3.5)`, so all 4 modes converged identically (`81.4 J`, `4.6°` pitch), confirming zero unnecessary detours. On `plateaus`, TopoCost achieved a modest **`+0.9%`** improvement across broad gentle tiers.

---

## How to Run on Your Laptop (Windows, Linux & macOS)

### Step 1: Prerequisites
1. **CoppeliaSim Edu (v4.7 or newer):** Download from [https://www.coppeliarobotics.com/downloads](https://www.coppeliarobotics.com/downloads) and launch it.
2. **Python 3.10+** and **Git**.

### Step 2: Clone & Install Dependencies
```bash
git clone https://github.com/Simplicity005/topocost-autonomous-rover.git
cd topocost-autonomous-rover
```

**On Windows (PowerShell):**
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

### Step 3: Open the Scene in CoppeliaSim
1. Launch **CoppeliaSim**.
2. Click **File → Open scene...** and open `scenes/topocost_arena.ttt` (loads **Robotnik Summit XL** directly).
3. **Leave CoppeliaSim Stopped** (do **not** press Play manually — Python controls start, `50 ms` stepping, and stop over ZeroMQ).

### Step 4: Launch the Cross-Platform Control Panel GUI (Recommended)
```bash
python gui.py
```
From the GUI you can:
1. Pick any of the **7 procedural terrains**, **2 Mars HiRISE DEMs**, or a **Custom PNG/JPG/CSV heightmap**.
2. Choose **TopoCost** (green) vs **Baseline** (red), **D\* Lite** vs **Repeated A\***, and **Hybrid (Global DEM + Live Camera Obstacles)** vs **Onboard Camera Only**.
3. Click **▶ Build & Run** (or **Build Terrain** / **Run Only**).
4. Click **`+ Drop Obstacle`** mid-run (or drag any object in CoppeliaSim directly ahead of the rover!) to watch `DepthCamera` + **D\* Lite** detect the unmapped obstacle and bend the 3D path around it in real time.
5. Click **Clear Paths** whenever you want to clear 3D path lines, or **Compare Results** / **Open Results** to view benchmark plots.

### Alternative: Command-Line Execution
```bash
# 1. Spawn a terrain with Robotnik Summit XL
python build_arena.py --rover summit --terrain default
# or Mars HiRISE DEM:
python build_arena.py --rover summit --heightmap mars_2.png --max-height 1.2

# 2. Run TopoCost or Baseline with D* Lite (or --planner astar)
python main_loop.py --mode topocost --planner dstar_lite --map-mode hybrid
python main_loop.py --mode baseline --planner dstar_lite --map-mode hybrid
python main_loop.py --mode topocost --planner dstar_lite --map-mode local

# 3. Generate side-by-side comparison charts & 4-curve summary reports
python compare_results.py
python generate_summary_charts.py
```

---

## Repository Structure

```text
topocost-autonomous-rover/
├── scenes/
│   └── topocost_arena.ttt              # CoppeliaSim scene with Robotnik Summit XL & default arena
├── src/
│   ├── __init__.py
│   ├── config.py                       # Arena size, grid resolution, physics constants (mu = 0.07)
│   ├── terrains.py                     # 7 procedural terrain generators + Mars DEM heightmap loader
│   ├── rover_builder.py                # Robotnik Summit XL loader + calibrated 64x64 DepthCamera
│   ├── perception.py                   # 2.5D elevation mapper & live unmapped obstacle detector
│   ├── costmap.py                      # Slope gradient & Joules mechanical energy cost model
│   ├── dstar_lite.py                   # Incremental TopoCost D* Lite planner + obstacle inflation
│   ├── planner.py                      # 8-connected Repeated A* planner + border safety margin
│   └── controller.py                   # 4WD skid-steer Pure Pursuit controller & telemetry logger
├── results/
│   ├── summary_overall_benchmark.png           # Master 9-terrain / 36-run D* Lite summary dashboard
│   └── <terrain>/                              # Organized per terrain (default, twin_peaks, craters, mars_1, ...)
│       ├── summary_<terrain>.png               # 4-curve contour, energy & pitch report
│       ├── compare_<terrain>_<map>.png         # Side-by-side Baseline vs. TopoCost comparison plots
│       └── <terrain>_<map>_<mode>.csv/.png     # Raw timestamped telemetry logs & individual run plots
├── gui.py                              # Cross-platform tkinter/ttk Rover Control Panel (+ Drop Obstacle)
├── build_arena.py                      # Procedural & Mars DEM terrain + guardrail builder
├── main_loop.py                        # Master synchronous ZeroMQ runner (Hybrid & Local D* Lite / A*)
├── compare_results.py                  # Automated Baseline vs. TopoCost table & plot generator
├── generate_summary_charts.py          # Multi-curve per-terrain & overall report chart generator
├── mars_1.png                          # Mars HiRISE orbital heightmap (aeolian ripples)
├── mars_2.png                          # Mars HiRISE orbital heightmap (steep central massif)
├── requirements.txt                    # Python package dependencies
└── README.md
```
