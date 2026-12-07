import os
import time
import argparse
import numpy as np
from scipy.ndimage import gaussian_filter
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
from src.config import ARENA_SIZE_M, GRID_SIZE, world_to_grid
from src.terrains import TERRAIN_REGISTRY, get_terrain, load_heightmap

# Keep at -0.40m (already verified to spawn Pioneer P3-DX cleanly on top of the surface)
START_SURFACE_Z = -0.55


def create_arena(terrain_name: str = "default", heightmap_path: str | None = None, max_height: float = 1.5):
    if heightmap_path:
        label, Z = load_heightmap(heightmap_path, max_height=max_height)
        tag = os.path.splitext(os.path.basename(heightmap_path))[0]
    else:
        label, Z = get_terrain(terrain_name)
        tag = terrain_name

    # Smooth heightfield facets and scale vertical relief so slopes stay within Pioneer P3-DX clearance (~20 deg)
    Z = gaussian_filter(Z, sigma=1.0, mode="nearest") * 0.65
    Z = Z - float(Z.min())

    r0, c0 = world_to_grid(-4.0, -4.0)
    z_start = float(Z[r0, c0])

    # Level a small 0.45m wheel pad to the terrain's natural start elevation z_start (no artificial pit)
    coords = np.linspace(-ARENA_SIZE_M / 2.0, ARENA_SIZE_M / 2.0, GRID_SIZE)
    X, Y = np.meshgrid(coords, coords)
    dist_start = np.hypot(X + 4.0, Y + 4.0)
    t = np.clip((dist_start - 0.45) / 0.85, 0.0, 1.0)
    blend = t * t * (3.0 - 2.0 * t)
    Z = z_start * (1.0 - blend) + Z * blend

    client = RemoteAPIClient()
    sim = client.require("sim")

    sim.stopSimulation()
    while sim.getSimulationState() != sim.simulation_stopped:
        time.sleep(0.05)

    try:
        floor_handle = sim.getObject("/Floor")
        sim.removeObjects([floor_handle])
    except Exception:
        pass

    try:
        old_terrain = sim.getObject("/Terrain")
        sim.removeObjects([old_terrain])
    except Exception:
        pass

    # Flip Y so CoppeliaSim's (+Y to -Y) row order matches Z's world coordinates 1-to-1
    heights = np.flipud(Z).flatten().tolist()
    terrain_handle = sim.createHeightfieldShape(2, 0.5, GRID_SIZE, GRID_SIZE, ARENA_SIZE_M, heights)
    sim.setObjectAlias(terrain_handle, "Terrain")

    # Shift /Terrain vertically so z_start at (-4.0, -4.0) sits at exact START_SURFACE_Z (-0.30m)
    z_mid = float(Z.max() + Z.min()) / 2.0
    z_shift = z_mid - z_start + START_SURFACE_Z
    sim.setObjectPosition(terrain_handle, [0.0, 0.0, z_shift])

    Z_world = Z + (z_shift - z_mid)
    np.save("ground_truth_elevation.npy", Z_world.astype(np.float32))
    with open("current_terrain.txt", "w") as f:
        f.write(tag)

    print(
        f"[Arena] Spawned '{label}' | Start pad Z = {START_SURFACE_Z:+.3f}m | "
        f"Terrain Z range = [{Z_world.min():+.2f}m, {Z_world.max():+.2f}m]"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Build 10x10m CoppeliaSim Heightfield Terrain")
    parser.add_argument(
        "--terrain",
        choices=list(TERRAIN_REGISTRY.keys()),
        default="default",
        help="Procedural terrain preset to spawn (default: 'default')",
    )
    parser.add_argument(
        "--heightmap",
        type=str,
        default=None,
        help="Optional path to grayscale PNG/JPG or CSV heightmap (overrides --terrain)",
    )
    parser.add_argument(
        "--max-height",
        type=float,
        default=1.5,
        help="Peak elevation in meters when loading --heightmap (default: 1.5)",
    )
    args = parser.parse_args()
    create_arena(terrain_name=args.terrain, heightmap_path=args.heightmap, max_height=args.max_height)