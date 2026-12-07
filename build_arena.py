import os
import math
import time
import argparse
import numpy as np
from scipy.ndimage import gaussian_filter
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
from src.config import ARENA_SIZE_M, GRID_SIZE, world_to_grid
from src.terrains import TERRAIN_REGISTRY, get_terrain, load_heightmap
from src.rover_builder import spawn_rover

START_SURFACE_Z = 0.0  # Exact world Z for the leveled start pad at (-4.0, -4.0)


def _set_terrain_friction(sim, handle: int, friction: float = 1.5):
    for param_name in (
        "bullet_body_friction",
        "ode_body_friction",
        "newton_body_staticfriction",
        "newton_body_kineticfriction",
    ):
        param = getattr(sim, param_name, None)
        if param is not None:
            try:
                sim.setEngineFloatParam(param, handle, friction)
            except Exception:
                pass


def _build_perimeter_walls(sim, z_min: float, z_max: float):
    """Spawns 4 subtle semi-transparent boundary guardrails around ±5.0m so the rover never falls off."""
    wall_names = ("ArenaWall_N", "ArenaWall_S", "ArenaWall_E", "ArenaWall_W")
    for name in wall_names:
        try:
            sim.removeObjects([sim.getObject(f"/{name}")])
        except Exception:
            pass

    half = ARENA_SIZE_M / 2.0
    thickness = 0.08
    wall_h = max(0.8, (z_max - z_min) + 0.6)
    wall_z = z_min + wall_h / 2.0 - 0.15

    specs = [
        ("ArenaWall_N", [ARENA_SIZE_M + thickness * 2, thickness, wall_h], [0.0, half + thickness / 2.0, wall_z]),
        ("ArenaWall_S", [ARENA_SIZE_M + thickness * 2, thickness, wall_h], [0.0, -half - thickness / 2.0, wall_z]),
        ("ArenaWall_E", [thickness, ARENA_SIZE_M, wall_h], [half + thickness / 2.0, 0.0, wall_z]),
        ("ArenaWall_W", [thickness, ARENA_SIZE_M, wall_h], [-half - thickness / 2.0, 0.0, wall_z]),
    ]
    for name, dims, pos in specs:
        w = sim.createPrimitiveShape(sim.primitiveshape_cuboid, dims, 0)
        sim.setObjectAlias(w, name)
        sim.setObjectInt32Param(w, sim.shapeintparam_static, 1)
        sim.setObjectInt32Param(w, sim.shapeintparam_respondable, 1)
        sim.setObjectInt32Param(w, sim.shapeintparam_respondable_mask, 0xFFFF)
        sim.setShapeColor(w, None, sim.colorcomponent_ambient_diffuse, [0.35, 0.45, 0.55])
        sim.setShapeColor(w, None, sim.colorcomponent_transparency, [0.78])
        sim.setObjectPosition(w, pos, sim.handle_world)


def create_arena(
    terrain_name: str = "default",
    heightmap_path: str | None = None,
    max_height: float = 1.5,
    rover_type: str = "summit",
):
    if heightmap_path:
        label, Z = load_heightmap(heightmap_path, max_height=max_height)
        tag = os.path.splitext(os.path.basename(heightmap_path))[0]
    else:
        label, Z = get_terrain(terrain_name)
        tag = terrain_name

    # Light smoothing to prevent sharp jagged triangle facets while preserving realistic hills
    Z = gaussian_filter(Z, sigma=0.9, mode="nearest") * 0.80
    Z = Z - float(Z.min())

    r0, c0 = world_to_grid(-4.0, -4.0)
    z_start = float(Z[r0, c0])

    # Level a small 0.55m start pad around (-4.0, -4.0) for stable initial settling
    coords = np.linspace(-ARENA_SIZE_M / 2.0, ARENA_SIZE_M / 2.0, GRID_SIZE)
    X, Y = np.meshgrid(coords, coords)
    dist_start = np.hypot(X + 4.0, Y + 4.0)
    t = np.clip((dist_start - 0.55) / 0.85, 0.0, 1.0)
    blend = t * t * (3.0 - 2.0 * t)
    Z = z_start * (1.0 - blend) + Z * blend

    client = RemoteAPIClient()
    sim = client.require("sim")

    sim.stopSimulation()
    while sim.getSimulationState() != sim.simulation_stopped:
        time.sleep(0.05)

    for old_alias in ("/Floor", "/ResizableFloor_5_25", "/Terrain"):
        try:
            sim.removeObjects([sim.getObject(old_alias)])
        except Exception:
            pass

    # Remove any previously dropped unmapped demo obstacles
    try:
        for h in sim.getObjectsInTree(sim.handle_scene, sim.object_shape_type, 0):
            if sim.getObjectAlias(h, 0).startswith("DynamicObstacle"):
                sim.removeObjects([h])
    except Exception:
        pass

    # Flip Y so CoppeliaSim's (+Y to -Y) row order matches Z's world coordinates 1-to-1
    heights = np.flipud(Z).flatten().tolist()
    terrain_handle = sim.createHeightfieldShape(2, 0.5, GRID_SIZE, GRID_SIZE, ARENA_SIZE_M, heights)
    sim.setObjectAlias(terrain_handle, "Terrain")
    _set_terrain_friction(sim, terrain_handle, friction=1.5)

    # Local heightfield vertices span [0, Z.max()], so shifting by (START_SURFACE_Z - z_start)
    # places the start pad at exact world Z = START_SURFACE_Z (0.000m)
    z_shift = START_SURFACE_Z - z_start
    sim.setObjectPosition(terrain_handle, [0.0, 0.0, z_shift], sim.handle_world)

    Z_world = Z + z_shift
    _build_perimeter_walls(sim, float(Z_world.min()), float(Z_world.max()))

    # Spawn selected 4WD rover cleanly onto the start pad facing the goal (3.5, 3.5)
    spawn_rover(
        sim,
        rover_type=rover_type,
        start_xy=(-4.0, -4.0),
        ground_z=START_SURFACE_Z,
        yaw_rad=math.pi / 4.0,
    )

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
    parser.add_argument(
        "--rover",
        choices=["summit", "custom"],
        default="summit",
        help="4WD rover model to spawn: 'summit' (Robotnik Summit XL) or 'custom' (TopoRover)",
    )
    args = parser.parse_args()
    create_arena(
        terrain_name=args.terrain,
        heightmap_path=args.heightmap,
        max_height=args.max_height,
        rover_type=args.rover,
    )
