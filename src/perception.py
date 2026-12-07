import math
import numpy as np
import matplotlib.pyplot as plt
from scipy.ndimage import maximum_filter
from coppeliasim_zmqremoteapi_client import RemoteAPIClient


class TerrainMapper:
    def __init__(self, sim, cam_alias=None, grid_size=100, arena_size=10.0):
        self.sim = sim
        candidates = (
            [cam_alias]
            if cam_alias
            else [
                '/RobotnikSummitXL/DepthCamera',
                '/TopoRover/DepthCamera',
                '/PioneerP3DX/DepthCamera',
                '/DepthCamera',
            ]
        )
        self.cam_handle = None
        for alias in candidates:
            try:
                self.cam_handle = sim.getObject(alias)
                break
            except Exception:
                continue
        if self.cam_handle is None:
            raise RuntimeError(f"Could not find DepthCamera using aliases: {candidates}")

        self.grid_size = grid_size
        self.arena_size = arena_size
        self.resolution = arena_size / grid_size  # 0.1m per cell
        self.half_arena = arena_size / 2.0        # 5.0m

        # Persistent 2.5D elevation memory (initialized to 0.0m flat assumption)
        self.elevation_map = np.zeros((grid_size, grid_size), dtype=np.float32)
        self.visited_mask = np.zeros((grid_size, grid_size), dtype=bool)
        # Persistent unmapped obstacle mask discovered in real time by DepthCamera
        self.obstacle_mask = np.zeros((grid_size, grid_size), dtype=bool)

        # Camera intrinsics matching CoppeliaSim Vision Sensor settings
        self.res_x = 64
        self.res_y = 64
        self.fov_rad = math.radians(60.0)
        self.near_clip = 0.10
        self.far_clip = 3.50

        # Precompute pixel ray multipliers for fast vectorized projection
        u = np.arange(self.res_x, dtype=np.float32)
        v = np.arange(self.res_y, dtype=np.float32)
        uu, vv = np.meshgrid(u, v)

        tan_half_fov = math.tan(self.fov_rad / 2.0)
        # CoppeliaSim sensor frame: +Z forward, +Y up, +X left
        self.ray_x = -((uu - (self.res_x - 1) / 2.0) / (self.res_x / 2.0)) * tan_half_fov
        self.ray_y = ((vv - (self.res_y - 1) / 2.0) / (self.res_y / 2.0)) * tan_half_fov

    def _capture_world_points(self, min_depth: float | None = None):
        """Captures depth image and projects valid pixels into CoppeliaSim world coordinates."""
        self.sim.handleVisionSensor(self.cam_handle)
        depth_bytes, res = self.sim.getVisionSensorDepth(self.cam_handle, 1)
        depth = np.array(self.sim.unpackFloatTable(depth_bytes), dtype=np.float32)
        depth = depth.reshape((res[1], res[0]))

        min_d = (self.near_clip + 0.02) if min_depth is None else min_depth
        valid = (depth > min_d) & (depth < self.far_clip - 0.05)
        if not np.any(valid):
            return None

        z_cam = depth[valid]
        x_cam = self.ray_x[valid] * z_cam
        y_cam = self.ray_y[valid] * z_cam

        ones = np.ones_like(z_cam)
        pts_cam = np.vstack((x_cam, y_cam, z_cam, ones))

        mat = np.array(self.sim.getObjectMatrix(self.cam_handle), dtype=np.float32).reshape(3, 4)
        pts_world = mat @ pts_cam
        xw, yw, zw = pts_world[0], pts_world[1], pts_world[2]

        cols = np.floor((xw + self.half_arena) / self.resolution).astype(np.int32)
        rows = np.floor((yw + self.half_arena) / self.resolution).astype(np.int32)

        in_bounds = (rows >= 0) & (rows < self.grid_size) & (cols >= 0) & (cols < self.grid_size)
        return rows[in_bounds], cols[in_bounds], xw[in_bounds], yw[in_bounds], zw[in_bounds]

    def update_map(self):
        """Reads depth camera, projects to 3D world coords, and updates 100x100 elevation grid."""
        captured = self._capture_world_points(min_depth=0.45)
        if captured is None:
            return self.elevation_map

        rows, cols, _, _, zw = captured

        # Update grid using exponential moving average to suppress sensor noise
        for r, c, z in zip(rows, cols, zw):
            if not self.visited_mask[r, c]:
                self.elevation_map[r, c] = z
                self.visited_mask[r, c] = True
            else:
                self.elevation_map[r, c] = 0.7 * self.elevation_map[r, c] + 0.3 * z

        return self.elevation_map

    def detect_unmapped_obstacles(
        self,
        prior_elevation_map: np.ndarray,
        rover_xy: tuple[float, float] | None = None,
        height_thresh: float = 0.14,
        min_hits: int = 2,
    ) -> tuple[np.ndarray, int]:
        """
        Compares live DepthCamera 3D points against the Global Orbital DEM (prior_elevation_map).
        Any surface protruding > height_thresh above the known terrain (e.g. a boulder/box dropped
        into the CoppeliaSim scene) is flagged in self.obstacle_mask.
        Returns (obstacle_mask, newly_detected_cell_count).
        """
        captured = self._capture_world_points(min_depth=0.45)
        if captured is None:
            return self.obstacle_mask, 0

        rows, cols, xw, yw, zw = captured

        # Ignore perimeter guardrails near +/-5.0m
        inside_walls = (np.abs(xw) < self.half_arena - 0.35) & (np.abs(yw) < self.half_arena - 0.35)
        if rover_xy is not None:
            # Ignore points belonging to the rover's own chassis/wheels
            far_from_rover = np.hypot(xw - rover_xy[0], yw - rover_xy[1]) > 0.48
            keep = inside_walls & far_from_rover
        else:
            keep = inside_walls

        rows, cols, zw = rows[keep], cols[keep], zw[keep]
        if len(rows) == 0:
            return self.obstacle_mask, 0

        # Compare measured world Z against 3x3 local max of orbital DEM to eliminate slope-edge false alarms
        local_max_prior = maximum_filter(prior_elevation_map, size=3, mode="nearest")
        expected_z = local_max_prior[rows, cols]
        protruding = zw > (expected_z + height_thresh)
        if not np.any(protruding):
            return self.obstacle_mask, 0

        obs_rows = rows[protruding]
        obs_cols = cols[protruding]

        # Require at least min_hits pixels per grid cell to filter single-pixel depth noise
        hit_counts = np.zeros((self.grid_size, self.grid_size), dtype=np.int32)
        np.add.at(hit_counts, (obs_rows, obs_cols), 1)
        new_cells = (hit_counts >= min_hits) & (~self.obstacle_mask)
        newly_added = int(np.sum(new_cells))
        if newly_added > 0:
            self.obstacle_mask |= new_cells

        return self.obstacle_mask, newly_added


# Standalone test mode for Member 1
if __name__ == '__main__':
    client = RemoteAPIClient()
    sim = client.require('sim')
    client.setStepping(True)
    sim.startSimulation()

    mapper = TerrainMapper(sim)

    plt.ion()
    fig, ax = plt.subplots(figsize=(6, 5))
    img = ax.imshow(mapper.elevation_map, origin='lower', extent=[-5, 5, -5, 5], vmin=0, vmax=1.5, cmap='terrain')
    plt.colorbar(img, label='Elevation Z (m)')
    ax.set_title('Live 2.5D Elevation Map (Member 1 Test)')
    ax.set_xlabel('World X (m)')
    ax.set_ylabel('World Y (m)')

    try:
        for step in range(300):
            sim.step()
            if step % 5 == 0:
                grid = mapper.update_map()
                img.set_data(grid)
                plt.pause(0.01)
    finally:
        sim.stopSimulation()
        plt.ioff()
        plt.show()