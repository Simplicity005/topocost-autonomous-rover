import os
import time
import argparse
import numpy as np
from scipy.ndimage import gaussian_filter
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
from src.controller import RoverController
from src.perception import TerrainMapper
from src.planner import plan_path
from src.dstar_lite import TopoCostDStarLite, inflate_obstacles


def main():
    parser = argparse.ArgumentParser(
        description="TopoCost Master Synchronous Simulation Runner"
    )
    parser.add_argument(
        "--mode",
        choices=["topocost", "baseline"],
        default="topocost",
        help="Cost function: 'topocost' (energy-optimal) or 'baseline' (shortest 2D distance)",
    )
    parser.add_argument(
        "--planner",
        choices=["dstar_lite", "astar"],
        default="dstar_lite",
        help="Search algorithm: 'dstar_lite' (incremental replanning) or 'astar' (Repeated A*)",
    )
    parser.add_argument(
        "--map-mode",
        choices=["hybrid", "global", "local"],
        default="hybrid",
        help=(
            "Map source: 'hybrid' / 'global' (Global Orbital DEM + live DepthCamera obstacle fusion) "
            "or 'local' (onboard DepthCamera only — blind start)"
        ),
    )
    parser.add_argument(
        "--goal",
        type=float,
        nargs=2,
        default=[3.5, 3.5],
        metavar=("GOAL_X", "GOAL_Y"),
        help="Goal coordinates in world meters (default: 3.5 3.5)",
    )
    parser.add_argument(
        "--mock",
        action="store_true",
        help="Force standalone controller test mode using mock S-curve waypoints",
    )
    parser.add_argument(
        "--no-show",
        action="store_true",
        help="Save telemetry CSV and plot without opening an interactive Matplotlib window",
    )
    args = parser.parse_args()

    os.makedirs("results", exist_ok=True)
    use_hybrid = args.map_mode in ("hybrid", "global")
    map_tag = "global" if args.map_mode == "global" else args.map_mode

    # 1. Connect to CoppeliaSim ZeroMQ Remote API in Synchronous Stepping Mode
    print("[Main] Connecting to CoppeliaSim via ZeroMQ...")
    client = RemoteAPIClient()
    sim = client.require("sim")
    sim.stopSimulation()
    try:
        sim.setStepping(True)
    except Exception:
        client.setStepping(True)

    # 2. Initialize Rover Controller (auto-detects RobotnikSummitXL / TopoRover / PioneerP3DX)
    rover = RoverController(sim)

    # 3. Configure Map Source (Hybrid: Orbital DEM + Live Camera, or Local Camera Only)
    global_elevation_map = None
    mapper = None
    if not args.mock:
        if use_hybrid:
            if os.path.exists("ground_truth_elevation.npy"):
                global_elevation_map = np.load("ground_truth_elevation.npy").astype(np.float32)
                print(
                    f"[Main] Loaded Global Orbital DEM (ground_truth_elevation.npy) | "
                    f"Planner: {args.planner.upper()} | Mode: {args.mode.upper()}"
                )
            else:
                print(
                    "[Main] Warning: ground_truth_elevation.npy not found (run build_arena.py first). "
                    "Falling back to onboard DepthCamera ('local') mode."
                )

        # Always connect DepthCamera in both Hybrid and Local modes so unmapped obstacles are detected live!
        try:
            mapper = TerrainMapper(sim)
            if global_elevation_map is not None:
                print("[Main] Hybrid Mode Active: DepthCamera scanning live for unmapped obstacles.")
            else:
                print(
                    f"[Main] Local Mode Active: Onboard DepthCamera only | "
                    f"Planner: {args.planner.upper()} | Mode: {args.mode.upper()}"
                )
        except Exception:
            if global_elevation_map is None:
                print("[Main] DepthCamera not found — falling back to standalone mock waypoints.")
            else:
                print("[Main] DepthCamera not found — running Global DEM without live obstacle updates.")

    # 4. Start Simulation
    sim.startSimulation()
    print("[Main] Simulation started in synchronous mode.")

    active_waypoints = [
        (-3.0, -3.0),
        (-2.2, -2.5),
        (-1.5, -1.0),
        (-0.8,  1.2),
        ( 0.5,  2.2),
        ( 2.0,  2.8),
        ( 3.2,  3.2),
    ]
    goal_world = (float(args.goal[0]), float(args.goal[1]))
    path_color = (0.0, 1.0, 0.2) if args.mode == "topocost" else (1.0, 0.2, 0.2)

    dstar = None
    inflated_obstacles = np.zeros((100, 100), dtype=bool)
    rx, ry, _, _, _, _ = rover.get_pose()

    if global_elevation_map is not None:
        if args.planner == "dstar_lite":
            dstar = TopoCostDStarLite(
                (rx, ry), goal_world, global_elevation_map, mode=args.mode
            )
            planned_wps, total_cost = dstar.get_path((rx, ry))
            init_ms = dstar.last_replan_ms
        else:
            t0 = time.perf_counter()
            planned_wps, total_cost = plan_path(
                (rx, ry), goal_world, global_elevation_map, mode=args.mode
            )
            init_ms = (time.perf_counter() - t0) * 1000.0

        if planned_wps:
            active_waypoints = planned_wps
            rover.draw_path_3d(
                active_waypoints,
                color=path_color,
                elevation_map=global_elevation_map,
            )
            unit = "J" if args.mode == "topocost" else "m"
            print(
                f"[Main] Initial {args.planner.upper()} ({args.mode.upper()}) path: "
                f"{len(active_waypoints)} wps | Cost: {total_cost:.1f} {unit} | {init_ms:.1f} ms"
            )
    elif mapper is not None:
        if args.planner == "dstar_lite":
            dstar = TopoCostDStarLite(
                (rx, ry), goal_world, mapper.elevation_map, mode=args.mode
            )
    else:
        rover.draw_path_3d(active_waypoints, color=path_color)

    step_count = 0
    max_steps = 1500  # 75 seconds at 50ms timestep

    try:
        while step_count < max_steps:
            sim_time = sim.getSimulationTime()

            # --- HYBRID MODE: Live DepthCamera unmapped obstacle detection & incremental replanning ---
            if global_elevation_map is not None and mapper is not None and step_count % 4 == 0:
                rx, ry, _, _, _, _ = rover.get_pose()
                raw_obs_mask, newly_added = mapper.detect_unmapped_obstacles(
                    global_elevation_map, rover_xy=(rx, ry), height_thresh=0.14, min_hits=2
                )
                if newly_added > 0:
                    # Inflate detected obstacles by 4 cells (0.40m) for Robotnik Summit XL clearance
                    inflated_obstacles = inflate_obstacles(raw_obs_mask, radius_cells=4)

                    if dstar is not None:
                        changed = dstar.update_obstacles(inflated_obstacles, (rx, ry))
                        planned_wps, new_cost = dstar.get_path((rx, ry))
                        replan_ms = dstar.last_replan_ms
                        extra = f", expanded {dstar.last_expanded} nodes"
                    else:
                        t0 = time.perf_counter()
                        planned_wps, new_cost = plan_path(
                            (rx, ry),
                            goal_world,
                            global_elevation_map,
                            mode=args.mode,
                            obstacle_mask=inflated_obstacles,
                        )
                        replan_ms = (time.perf_counter() - t0) * 1000.0
                        extra = ""

                    if planned_wps:
                        active_waypoints = planned_wps
                        rover.draw_path_3d(
                            active_waypoints,
                            color=path_color,
                            elevation_map=global_elevation_map,
                        )
                        print(
                            f"[{args.planner.upper()}] t={sim_time:.2f}s | Unmapped obstacle detected "
                            f"(+{newly_added} raw cells)! Repaired path in {replan_ms:.1f} ms{extra}"
                        )
                    else:
                        print(
                            f"[{args.planner.upper()}] t={sim_time:.2f}s | Warning: Obstacle completely blocks path!"
                        )

            # --- LOCAL MODE: Blind start, live 2.5D elevation mapping & replanning ---
            elif global_elevation_map is None and mapper is not None and step_count % 8 == 0:
                raw_elevation_map = mapper.update_map()
                elevation_map = gaussian_filter(raw_elevation_map, sigma=1.6)
                rx, ry, _, _, _, _ = rover.get_pose()

                # Also detect sharp sudden vertical obstacles relative to smooth local terrain
                local_baseline = gaussian_filter(raw_elevation_map, sigma=4.0)
                sharp_obs = (raw_elevation_map - local_baseline) > 0.22
                local_inflated = inflate_obstacles(sharp_obs, radius_cells=3) if np.any(sharp_obs) else None

                if dstar is not None:
                    dstar.update_elevation(elevation_map, (rx, ry))
                    if local_inflated is not None:
                        dstar.update_obstacles(local_inflated, (rx, ry))
                    planned_wps, _ = dstar.get_path((rx, ry))
                else:
                    planned_wps, _ = plan_path(
                        (rx, ry),
                        goal_world,
                        elevation_map,
                        mode=args.mode,
                        obstacle_mask=local_inflated,
                    )

                if planned_wps:
                    active_waypoints = planned_wps
                    rover.draw_path_3d(
                        active_waypoints,
                        color=path_color,
                        elevation_map=elevation_map,
                    )

            # Drive rover toward next lookahead waypoint
            goal_reached = rover.compute_wheel_velocities(active_waypoints)
            rover.log_telemetry(sim_time)

            if goal_reached:
                print(
                    f"[Main] Goal reached in {sim_time:.2f}s! "
                    f"Total Energy: {rover.energy_used_j:.1f} J"
                )
                break

            # Advance CoppeliaSim physics by exactly 1 timestep (50ms)
            sim.step()
            step_count += 1

    finally:
        rover.stop()
        sim.stopSimulation()
        print("[Main] Simulation stopped.")

        terrain_tag = "default"
        if os.path.exists("current_terrain.txt"):
            with open("current_terrain.txt", "r") as f:
                terrain_tag = f.read().strip() or "default"

        terrain_dir = os.path.join("results", terrain_tag)
        os.makedirs(terrain_dir, exist_ok=True)
        csv_out = os.path.join(terrain_dir, f"{terrain_tag}_{map_tag}_{args.mode}.csv")
        png_out = os.path.join(terrain_dir, f"{terrain_tag}_{map_tag}_{args.mode}.png")
        rover.save_and_plot_results(
            csv_path=csv_out,
            plot_path=png_out,
            show_plot=not args.no_show,
        )


if __name__ == "__main__":
    main()
