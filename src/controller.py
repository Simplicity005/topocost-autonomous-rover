import os
import math
import csv
import numpy as np
import matplotlib.pyplot as plt
from src.config import ROVER_MASS_KG, GRAVITY, FRICTION_COEFF, world_to_grid


def clear_all_paths_3d(sim, max_handle: int = 64) -> int:
    """Removes any 3D path drawing objects in CoppeliaSim and returns count removed."""
    removed = 0
    for handle in range(1, max_handle + 1):
        try:
            sim.removeDrawingObject(handle)
            removed += 1
        except Exception:
            pass
    return removed


class RoverController:
    def __init__(
        self,
        sim,
        rover_path=None,
        left_motor=None,
        right_motor=None,
    ):
        self.sim = sim
        self.left_motors: list[int] = []
        self.right_motors: list[int] = []
        self.left_motor_sign = 1.0
        self.right_motor_sign = 1.0

        # Auto-detect rover: RobotnikSummitXL (4WD suspension) -> TopoRover (custom 4WD) -> PioneerP3DX (2WD)
        rover_kind = "pioneer"
        if rover_path is None:
            for candidate, kind in (
                ("/RobotnikSummitXL", "summit"),
                ("/TopoRover", "custom_4wd"),
                ("/PioneerP3DX", "pioneer"),
            ):
                try:
                    self.rover_handle = self.sim.getObject(candidate)
                    rover_path = candidate
                    rover_kind = kind
                    break
                except Exception:
                    continue
            else:
                raise RuntimeError("No supported rover found (/RobotnikSummitXL, /TopoRover, or /PioneerP3DX).")
        else:
            self.rover_handle = self.sim.getObject(rover_path)
            if "Summit" in rover_path:
                rover_kind = "summit"
            elif "TopoRover" in rover_path:
                rover_kind = "custom_4wd"

        if rover_kind == "summit" and left_motor is None and right_motor is None:
            self.left_motors = [
                self.sim.getObject(f"{rover_path}/front_left_wheel"),
                self.sim.getObject(f"{rover_path}/back_left_wheel"),
            ]
            self.right_motors = [
                self.sim.getObject(f"{rover_path}/front_right_wheel"),
                self.sim.getObject(f"{rover_path}/back_right_wheel"),
            ]
            # Summit XL right wheel joint +Z axes point along -Y (opposite to left wheels)
            self.left_motor_sign = 1.0
            self.right_motor_sign = -1.0
            for m in self.left_motors + self.right_motors:
                self.sim.setJointMaxForce(m, 50.0)

            self.wheel_radius = 0.117    # meters (23.4 cm off-road tires)
            self.wheel_base = 0.468      # meters track width
            self.base_speed = 0.55       # m/s cruise speed
            self.kp_yaw = 2.6
            self.skid_turn_boost = 1.65
            self.lookahead_dist = 0.50
            print("[Controller] Connected to 4WD Robotnik Summit XL (independent suspension, 4x 50 N*m).")
        elif rover_kind == "custom_4wd" and left_motor is None and right_motor is None:
            self.left_motors = [
                self.sim.getObject(f"{rover_path}/frontLeftMotor"),
                self.sim.getObject(f"{rover_path}/rearLeftMotor"),
            ]
            self.right_motors = [
                self.sim.getObject(f"{rover_path}/frontRightMotor"),
                self.sim.getObject(f"{rover_path}/rearRightMotor"),
            ]
            for m in self.left_motors + self.right_motors:
                self.sim.setJointMaxForce(m, 25.0)

            self.wheel_radius = 0.12     # meters (24 cm tires)
            self.wheel_base = 0.49       # meters between left and right wheel tracks
            self.base_speed = 0.55       # m/s cruise speed
            self.kp_yaw = 2.6            # Skid-steer proportional turning gain
            self.skid_turn_boost = 1.45  # Compensates lateral tire grip during skid-steer turns
            self.lookahead_dist = 0.45   # meters
            print("[Controller] Connected to rugged 4WD '/TopoRover' (4x 25.0 N*m).")
        else:
            lm_path = left_motor or f"{rover_path}/leftMotor"
            rm_path = right_motor or f"{rover_path}/rightMotor"
            self.left_motors = [self.sim.getObject(lm_path)]
            self.right_motors = [self.sim.getObject(rm_path)]
            for m in self.left_motors + self.right_motors:
                self.sim.setJointMaxForce(m, 15.0)

            self.wheel_radius = 0.0975
            self.wheel_base = 0.381
            self.base_speed = 0.4
            self.kp_yaw = 1.8
            self.skid_turn_boost = 1.0
            self.lookahead_dist = 0.35

            try:
                script_handle = self.sim.getObject(f"{rover_path}/Script")
                self.sim.removeObjects([script_handle])
            except Exception:
                pass
            print(f"[Controller] Connected to 2WD '{rover_path}'.")

        # Keep single-motor aliases for backward compatibility
        self.left_motor = self.left_motors[0]
        self.right_motor = self.right_motors[0]

        # Virtual Battery & Physics Telemetry Constants
        self.mass = ROVER_MASS_KG
        self.g = GRAVITY
        self.mu = FRICTION_COEFF
        self.battery_capacity_j = 2500.0  # Total battery in Joules
        self.energy_used_j = 0.0

        # Telemetry history
        self.prev_pos = None
        self.history = {
            "time": [],
            "x": [],
            "y": [],
            "z": [],
            "pitch_deg": [],
            "roll_deg": [],
            "energy_j": [],
            "soc_pct": [],
        }
        self.drawing_handle = None

    def clear_path_3d(self):
        """Removes the active 3D trajectory line from CoppeliaSim."""
        if self.drawing_handle is not None:
            try:
                self.sim.removeDrawingObject(self.drawing_handle)
            except Exception:
                pass
            self.drawing_handle = None

    def get_pose(self):
        """Returns (x, y, z, roll, pitch, yaw) in world coordinates using the 3x4 pose matrix."""
        m = self.sim.getObjectMatrix(self.rover_handle, self.sim.handle_world)
        x, y, z = m[3], m[7], m[11]
        # Rover local +X is forward (m[0], m[4], m[8]), local +Y is left (m[1], m[5], m[9])
        yaw = math.atan2(m[4], m[0])
        pitch = math.asin(max(-1.0, min(1.0, m[8])))
        roll = math.asin(max(-1.0, min(1.0, m[9])))
        return x, y, z, roll, pitch, yaw

    def draw_path_3d(self, waypoints, color=(0.0, 1.0, 0.2), z_offset=0.12, elevation_map=None):
        """Draws the planned waypoint path as a 3D line inside CoppeliaSim."""
        self.clear_path_3d()

        if not waypoints or len(waypoints) < 2:
            return

        # Create a 3D line drawing object (width = 4 pixels)
        self.drawing_handle = self.sim.addDrawingObject(
            self.sim.drawing_lines, 4, 0.0, -1, 1000, list(color)
        )
        for i in range(len(waypoints) - 1):
            x1, y1 = waypoints[i][0], waypoints[i][1]
            x2, y2 = waypoints[i + 1][0], waypoints[i + 1][1]

            if len(waypoints[i]) > 2:
                z1 = waypoints[i][2]
            elif elevation_map is not None:
                r1, c1 = world_to_grid(x1, y1)
                z1 = float(elevation_map[r1, c1]) + z_offset
            else:
                z1 = z_offset

            if len(waypoints[i + 1]) > 2:
                z2 = waypoints[i + 1][2]
            elif elevation_map is not None:
                r2, c2 = world_to_grid(x2, y2)
                z2 = float(elevation_map[r2, c2]) + z_offset
            else:
                z2 = z_offset

            self.sim.addDrawingObjectItem(self.drawing_handle, [x1, y1, z1, x2, y2, z2])

    def compute_wheel_velocities(self, waypoints, goal_tolerance=0.25):
        """Pure-Pursuit + Proportional steering toward the active lookahead waypoint."""
        if not waypoints:
            self.stop()
            return False

        x, y, z, roll, pitch, yaw = self.get_pose()

        # Check if we reached the final goal
        goal_x, goal_y = waypoints[-1][0], waypoints[-1][1]
        dist_to_goal = math.hypot(goal_x - x, goal_y - y)
        if dist_to_goal < goal_tolerance:
            self.stop()
            return True  # Goal reached

        # Find the closest waypoint to current rover position so we only look forward along the path
        closest_idx = min(
            range(len(waypoints)),
            key=lambda i: math.hypot(waypoints[i][0] - x, waypoints[i][1] - y),
        )

        # Find the first waypoint ahead of closest_idx that is at least lookahead_dist away
        target_wp = waypoints[-1]
        for wp in waypoints[closest_idx:]:
            if math.hypot(wp[0] - x, wp[1] - y) >= self.lookahead_dist:
                target_wp = wp
                break

        # Compute desired heading and wrap angle error to [-pi, pi]
        desired_yaw = math.atan2(target_wp[1] - y, target_wp[0] - x)
        yaw_error = math.atan2(math.sin(desired_yaw - yaw), math.cos(desired_yaw - yaw))

        # Reduce forward linear speed during sharp turns or steep roll/pitch for off-road stability
        turn_scale = max(0.20, 1.0 - abs(yaw_error) / (math.pi * 0.85))
        tilt_rad = max(abs(pitch), abs(roll))
        tilt_scale = max(0.55, 1.0 - tilt_rad / math.radians(40.0))
        v = self.base_speed * turn_scale * tilt_scale
        omega = self.kp_yaw * yaw_error * self.skid_turn_boost

        # Differential / 4WD skid-steer inverse kinematics
        v_left = v - (omega * self.wheel_base / 2.0)
        v_right = v + (omega * self.wheel_base / 2.0)

        # Clamp individual wheel linear speeds for smooth traction
        max_wheel_v = self.base_speed * 2.2
        v_left = max(-max_wheel_v, min(max_wheel_v, v_left))
        v_right = max(-max_wheel_v, min(max_wheel_v, v_right))

        w_left = (v_left / self.wheel_radius) * self.left_motor_sign
        w_right = (v_right / self.wheel_radius) * self.right_motor_sign
        for m in self.left_motors:
            self.sim.setJointTargetVelocity(m, w_left)
        for m in self.right_motors:
            self.sim.setJointTargetVelocity(m, w_right)
        return False

    def log_telemetry(self, sim_time):
        """Calculates instantaneous physics energy expenditure and logs rover state."""
        x, y, z, roll, pitch, yaw = self.get_pose()

        if self.prev_pos is not None:
            dx = x - self.prev_pos[0]
            dy = y - self.prev_pos[1]
            dz = z - self.prev_pos[2]
            dd = math.hypot(dx, dy)
            slope_angle = math.atan2(abs(dz), dd + 1e-6)

            # Gravitational climb work + Rolling resistance work
            e_gravity = self.mass * self.g * max(0.0, dz)
            e_friction = self.mu * self.mass * self.g * math.cos(slope_angle) * dd
            self.energy_used_j += e_gravity + e_friction

        self.prev_pos = (x, y, z)
        soc_pct = max(0.0, 100.0 * (1.0 - self.energy_used_j / self.battery_capacity_j))

        self.history["time"].append(sim_time)
        self.history["x"].append(x)
        self.history["y"].append(y)
        self.history["z"].append(z)
        self.history["pitch_deg"].append(math.degrees(pitch))
        self.history["roll_deg"].append(math.degrees(roll))
        self.history["energy_j"].append(self.energy_used_j)
        self.history["soc_pct"].append(soc_pct)

    def stop(self):
        for m in self.left_motors + self.right_motors:
            self.sim.setJointTargetVelocity(m, 0.0)

    def save_and_plot_results(
        self,
        csv_path="results/telemetry_logs.csv",
        plot_path="results/benchmark_comparison.png",
        show_plot=True,
    ):
        """Saves CSV telemetry and generates a 3-panel Matplotlib report."""
        os.makedirs(os.path.dirname(csv_path) or ".", exist_ok=True)
        os.makedirs(os.path.dirname(plot_path) or ".", exist_ok=True)

        with open(csv_path, mode="w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(
                ["time_s", "x_m", "y_m", "z_m", "pitch_deg", "roll_deg", "energy_j", "soc_pct"]
            )
            for i in range(len(self.history["time"])):
                writer.writerow(
                    [
                        round(self.history["time"][i], 2),
                        round(self.history["x"][i], 3),
                        round(self.history["y"][i], 3),
                        round(self.history["z"][i], 3),
                        round(self.history["pitch_deg"][i], 2),
                        round(self.history["roll_deg"][i], 2),
                        round(self.history["energy_j"][i], 2),
                        round(self.history["soc_pct"][i], 2),
                    ]
                )

        fig, axes = plt.subplots(1, 3, figsize=(15, 4.5))

        # Panel 1: 2D Trajectory
        axes[0].plot(
            self.history["x"],
            self.history["y"],
            color="green",
            linewidth=2,
            label="Driven Path",
        )
        axes[0].set_title("Rover 2D Trajectory")
        axes[0].set_xlabel("X (m)")
        axes[0].set_ylabel("Y (m)")
        axes[0].grid(True)
        axes[0].legend()

        # Panel 2: Battery State-of-Charge (%)
        axes[1].plot(
            self.history["time"],
            self.history["soc_pct"],
            color="blue",
            linewidth=2,
        )
        axes[1].set_title("Battery State of Charge (SoC %)")
        axes[1].set_xlabel("Simulation Time (s)")
        axes[1].set_ylabel("Battery SoC (%)")
        axes[1].grid(True)

        # Panel 3: Chassis Pitch Angle (deg)
        axes[2].plot(
            self.history["time"],
            self.history["pitch_deg"],
            color="crimson",
            linewidth=1.8,
        )
        axes[2].set_title("Rover Pitch Angle (Stability)")
        axes[2].set_xlabel("Simulation Time (s)")
        axes[2].set_ylabel("Pitch (deg)")
        axes[2].grid(True)

        plt.tight_layout()
        plt.savefig(plot_path, dpi=150)
        print(f"[Telemetry] Saved CSV to {csv_path} and plot to {plot_path}")
        if show_plot:
            plt.show()