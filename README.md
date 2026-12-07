# TopoCost: Elevation-Aware & Energy-Optimized Rover Path Planning

An autonomous off-road rover simulation built in **CoppeliaSim** and **Python** via the ZeroMQ Remote API, powered by a **4WD Robotnik Summit XL** rover with independent spring-damper suspension and a calibrated onboard `64×64` RGB-D depth camera. Instead of relying on standard shortest-distance routing, **TopoCost** uses physics-informed mechanical energy costs (gravitational climb work + rolling resistance) to find the lowest-battery-drain, rollover-safe trajectory across synthetic terrains and real Mars HiRISE orbital elevation maps.

---

## Project Status: Complete & Benchmarked (36 Runs Across 9 Terrains)

| Module | Owner | Files | Status |
| :--- | :--- | :--- | :--- |
| **1. 3D Terrain, Rover & Onboard Perception** | Member 1 | `scenes/topocost_arena.ttt`, `build_arena.py`, `src/terrains.py`, `src/rover_builder.py`, `src/perception.py` | **Complete & Verified** |
| **2. Physics Costmap & Path Planner** | Member 2 | `src/config.py`, `src/costmap.py`, `src/planner.py` | **Complete & Verified** |
| **3. 4WD Control, GUI, Master Loop & Analytics** | Member 3 | `src/controller.py`, `main_loop.py`, `gui.py`, `compare_results.py`, `generate_summary_charts.py`, `results/` | **Complete & Verified** |
| **End-to-End 36-Run Benchmark** | Full Team | 9 Terrains × 2 Map Modes (`global`, `local`) × 2 Planners (`baseline`, `topocost`) | **Complete (`35/36` Goal Reached)** |

### Key Features
- [x] **4WD Robotnik Summit XL Platform (`src/rover_builder.py`, `scenes/topocost_arena.ttt`)**: Built-in CoppeliaSim 4WD off-road rover with independent 4-wheel suspension, `4 × 50 N·m` wheel torque, `1.8` off-road tire friction, and a calibrated `64×64` (`60°` FOV, `20°` downward tilt) RGB-D `DepthCamera`.
- [x] **Multi-Terrain & Mars HiRISE Arena Builder (`build_arena.py`, `src/terrains.py`)**: Generates `10m × 10m` heightfields across **7 procedural presets** (`default`, `twin_peaks`, `ridge_saddle`, `craters`, `ridges`, `valley`, `plateaus`) and **2 real Mars HiRISE orbital DEMs** (`mars_1.png`, `mars_2.png`), with exact `Z = 0.000m` start-pad leveling and perimeter safety guardrails (`±5.0m`).
- [x] **Dual Map Modes — Global Orbital DEM vs. Onboard Camera (`main_loop.py`, `src/perception.py`)**:
  - **Global Orbital DEM (`--map-mode global`)**: Uses the full `100×100` orbital elevation map upfront for globally energy-optimal routing (analogous to Mars HiRISE satellite route planning).
  - **Onboard Camera Only (`--map-mode local`)**: Starts blind (`0.0m` assumption) and incrementally constructs the 2.5D map from `DepthCamera` every `0.5s` for real-time reactive replanning in unknown environments.
- [x] **Fair Controlled A\* Benchmark (`src/costmap.py`, `src/planner.py`)**: Both **Baseline** (2D shortest-distance A\*) and **TopoCost** (energy-optimal A\*) share the exact same `25°` rollover safety cutoff, `0.5m` arena edge safety margin, rover platform, and map source — isolating the effect of the physics energy cost function (`E = m*g*max(0, dh) + mu*m*g*cos(theta)*dd`, `m = 10 kg`, `mu = 0.07`).
- [x] **Cross-Platform Desktop Control Panel (`gui.py`)**: Lightweight pure-Python `tkinter`/`ttk` GUI compatible with **Windows, Linux, and macOS** — select terrain, route algorithm, map source, and goal coordinates, run simulations with live color-coded console logs, manually clear 3D CoppeliaSim path lines (`Clear Paths`), and generate comparisons with one click.

---

## Complete 9-Terrain Benchmark Results (Robotnik Summit XL)

![Complete 9-Terrain Benchmark Summary](results/summary_overall_benchmark.png)

### 1. Global Orbital DEM (`--map-mode global`)

| Terrain | Base Dist (m) | Topo Dist (m) | Base Energy (J) | Topo Energy (J) | Energy Saved | Base Max Pitch | Topo Max Pitch | 4-Curve Report |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | :--- |
| **`default`** | 10.97 | 12.75 | 142.9 | **90.6** | **+36.6% (+52.3 J)** | 24.1° | **1.1°** | [summary_default.png](results/summary_default.png) |
| **`twin_peaks`** | 11.53 | 12.87 | 124.5 | **95.3** | **+23.5% (+29.2 J)** | 14.1° | **1.7°** | [summary_twin_peaks.png](results/summary_twin_peaks.png) |
| **`ridge_saddle`** | 11.02 | 11.63 | 111.8 | **94.9** | **+15.1% (+16.8 J)** | 16.1° | **8.3°** | [summary_ridge_saddle.png](results/summary_ridge_saddle.png) |
| **`ridges`** | 10.45 | 11.71 | 128.1 | **113.0** | **+11.8% (+15.1 J)** | 13.1° | **12.7°** | [summary_ridges.png](results/summary_ridges.png) |
| **`mars_2`** | 10.91 | 11.38 | 134.4 | **123.3** | **+8.3% (+11.1 J)** | 19.6° | **13.5°** | [summary_mars_2.png](results/summary_mars_2.png) |
| **`mars_1`** | 10.61 | 11.08 | 152.8 | **148.8** | **+2.7% (+4.1 J)** | 29.8° | **25.7°** | [summary_mars_1.png](results/summary_mars_1.png) |
| **`plateaus`** | 10.44 | 10.47 | 95.1 | **94.2** | **+1.0% (+0.9 J)** | 14.4° | 14.4° | [summary_plateaus.png](results/summary_plateaus.png) |
| **`craters`** | 10.46 | 10.45 | 118.5 | 118.5 | +0.0% (+0.0 J) | 23.2° | 23.2° | [summary_craters.png](results/summary_craters.png) |
| **`valley`** | 10.46 | 10.46 | 81.4 | 81.4 | +0.0% (+0.0 J) | 4.6° | 4.6° | [summary_valley.png](results/summary_valley.png) |

### 2. Onboard Camera Only (`--map-mode local` — Blind Start)

| Terrain | Base Dist (m) | Topo Dist (m) | Base Energy (J) | Topo Energy (J) | Energy Saved | Base Max Pitch | Topo Max Pitch |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| **`twin_peaks`** | 11.54 | 13.00 | 126.7 | **99.4** | **+21.5% (+27.3 J)** | 11.4° | **2.0°** |
| **`default`** | 11.18 | 12.43 | 115.4 | **91.1** | **+21.0% (+24.3 J)** | 15.6° | **1.8°** |
| **`ridge_saddle`** | 11.08 | 11.81 | 109.7 | **98.1** | **+10.6% (+11.6 J)** | 16.6° | **7.2°** |
| **`ridges`** | 10.51 | 11.14 | 127.5 | **117.5** | **+7.9% (+10.1 J)** | 13.1° | **12.3°** |
| **`plateaus`** | 10.46 | 10.64 | 96.1 | **95.4** | **+0.7% (+0.7 J)** | 14.4° | **14.3°** |
| **`mars_2`** | 10.78 | 11.75 | 127.8 | **127.6** | **+0.1% (+0.2 J)** | 16.1° | 18.3° |
| **`valley`** | 10.46 | 10.46 | 81.4 | 81.4 | +0.0% (+0.0 J) | 4.6° | 4.6° |
| **`craters`** | 10.47 | 11.42 | 119.5 | 136.8 | -14.5% (-17.3 J) | 23.2° | 23.1° |
| **`mars_1`** *(stalled)* | 11.31 | 8.18* | 164.6 | 137.6* | *(timed out on ripple)* | 23.6° | 35.3° |

### Terrain-by-Terrain Observations
- **`default` (Central Hill & Mound):** Strongest TopoCost showcase. Global Baseline climbed the `1.09m` hill (`142.9 J`, `24.1°` pitch), whereas TopoCost hugged the flat outer basin (`90.6 J`, **`1.1°` pitch**, **`+36.6%` saved**) and finished `3.75s` faster. Onboard Camera mode also saved **`+21.0%`**.
  ![Default Terrain Summary](results/summary_default.png)
- **`twin_peaks` (Twin Peaks & Valley):** Baseline clipped the sloped flanks (`124.5 J`, `14.1°` pitch); TopoCost routed around the flat perimeter (`95.3 J`, **`1.7°` pitch**), saving **`+23.5%` (global)** and **`+21.5%` (local)**.
- **`ridge_saddle` (Steep Ridge & Saddle Pass):** TopoCost consistently found the lower saddle pass, saving **`+15.1%` (global)** and **`+10.6%` (local)** while cutting peak pitch roughly in **half** (`16.1° → 8.3°` global; `16.6° → 7.2°` local).
- **`ridges` (Sinusoidal Ridges):** All crests are legally traversable (`≤ 18°`), so Baseline climbed straight over every wave (`128.1 J`) while TopoCost weaved through troughs to save **`+11.8%` (global)** and **`+7.9%` (local)**.
- **`mars_2` (Mars HiRISE Steep Massif):** With the Global Orbital DEM, TopoCost followed the lowland canyon (`123.3 J`, **`13.5°` pitch**) while Baseline crossed the foothills (`134.4 J`, `19.6°` pitch, **`+8.3%` saved**).
  ![Mars 2 Terrain Summary](results/summary_mars_2.png)
- **`mars_1` (Mars HiRISE Aeolian Ripples):** High-frequency micro-ripples (`> 25°`). With the Global Orbital DEM, TopoCost saved **`+2.7%`** and reduced peak pitch (`29.8° → 25.7°`). Blind camera-only TopoCost stalled on an unmapped `35.3°` ripple — illustrating why planetary rovers pair orbital DEMs with onboard cameras.
- **`plateaus`, `craters`, & `valley`:** On `valley`, the flat floor lies directly along `(-4, -4) → (3.5, 3.5)`, so all 4 modes converged identically (`81.4 J`, `4.6°` pitch), confirming zero unnecessary detours. On `plateaus` and `craters` (Global), the diagonal corridor is nearly optimal (`+0.0%` to `+1.0%`), whereas blind replanning on `craters` caused a late rim detour (`-14.5%`).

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
2. Choose **TopoCost A\*** (green 3D path) or **Baseline A\*** (red 3D path) and **Global Orbital DEM** or **Onboard Camera Only**.
3. Click **▶ Build & Run** (or **Build Terrain** / **Run Only**).
4. Run both Baseline and TopoCost back-to-back to see both red and green lines overlaid in CoppeliaSim, then click **Clear Paths** whenever you want to wipe the lines.
5. Click **Compare Results** or **Open Results** to inspect generated charts and CSV telemetry.

### Alternative: Command-Line Execution
```bash
# 1. Spawn a terrain with Robotnik Summit XL
python build_arena.py --rover summit --terrain default
# or Mars HiRISE DEM:
python build_arena.py --rover summit --heightmap mars_2.png --max-height 1.2

# 2. Run TopoCost or Baseline (Global Orbital DEM or Local Onboard Camera)
python main_loop.py --mode topocost --map-mode global
python main_loop.py --mode baseline --map-mode global
python main_loop.py --mode topocost --map-mode local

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
│   ├── perception.py                   # Depth camera 3D-to-2.5D elevation grid mapper
│   ├── costmap.py                      # Slope gradient & Joules mechanical energy cost model
│   ├── planner.py                      # 8-connected A* planner (Baseline vs. TopoCost) + border margin
│   └── controller.py                   # 4WD skid-steer Pure Pursuit controller & telemetry logger
├── results/
│   ├── summary_overall_benchmark.png   # Master 9-terrain / 36-run summary dashboard
│   ├── summary_<terrain>.png           # Per-terrain 4-curve contour, energy & pitch reports
│   ├── compare_<terrain>_<map>.png     # Side-by-side Baseline vs. TopoCost comparison plots
│   └── <terrain>_<map>_<mode>.csv/.png # Raw timestamped telemetry logs & individual run plots
├── gui.py                              # Cross-platform tkinter/ttk Rover Control Panel
├── build_arena.py                      # Procedural & Mars DEM terrain + guardrail builder
├── main_loop.py                        # Master synchronous ZeroMQ simulation runner
├── compare_results.py                  # Automated Baseline vs. TopoCost table & plot generator
├── generate_summary_charts.py          # Multi-curve per-terrain & overall report chart generator
├── mars_1.png                          # Mars HiRISE orbital heightmap (aeolian ripples)
├── mars_2.png                          # Mars HiRISE orbital heightmap (steep central massif)
├── requirements.txt                    # Python package dependencies
└── README.md
```
