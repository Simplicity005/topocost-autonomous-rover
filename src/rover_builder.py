"""
Rover builders for CoppeliaSim:
  1. Robotnik Summit XL (/RobotnikSummitXL) — Built-in 4WD off-road robot with
     4-wheel independent suspension + calibrated 64x64 RGB-D DepthCamera.
  2. Custom Rugged 4WD Rover (/TopoRover) — Procedural wide-stance 4WD skid-steer
     rover with calibrated 64x64 RGB-D DepthCamera.
"""

import os
import math
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

ROVER_ALIAS = "TopoRover"
SUMMIT_ALIAS = "RobotnikSummitXL"

WHEEL_RADIUS = 0.12      # 24 cm diameter rugged tires (custom 4WD)
WHEEL_WIDTH = 0.08       # Wide off-road tires
CHASSIS_L = 0.48         # Length along +X (m)
CHASSIS_W = 0.36         # Width along +Y (m)
CHASSIS_H = 0.10         # Height along +Z (m)
AXLE_X = 0.21            # Front/rear axle offset from center (+0.21m / -0.21m)
TRACK_Y = 0.245          # Left/right wheel center offset (+0.245m / -0.245m -> 0.49m track)
CHASSIS_Z_OFFSET = 0.15  # Chassis center Z above ground (clearance = 0.10m, axle Z = 0.12m)
WHEEL_Z_IN_CHASSIS = WHEEL_RADIUS - CHASSIS_Z_OFFSET  # -0.03m relative to chassis center
MOTOR_MAX_TORQUE = 25.0  # N*m per wheel (4WD = 100 N*m combined)
WHEEL_FRICTION = 1.6     # High rubber off-road traction


def _set_color(sim, handle: int, rgb: list[float], transparency: float | None = None):
    sim.setShapeColor(handle, None, sim.colorcomponent_ambient_diffuse, rgb)
    if transparency is not None:
        sim.setShapeColor(handle, None, sim.colorcomponent_transparency, [transparency])


def _set_wheel_friction(sim, handle: int, friction: float = WHEEL_FRICTION):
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


def _remove_if_exists(sim, alias: str):
    try:
        h = sim.getObject(alias)
        tree = sim.getObjectsInTree(h, sim.handle_all, 0)
        sim.removeObjects(tree)
    except Exception:
        pass


def _remove_all_rovers(sim):
    for alias in ("/PioneerP3DX", f"/{ROVER_ALIAS}", f"/{SUMMIT_ALIAS}"):
        _remove_if_exists(sim, alias)


def _attach_depth_camera(sim, parent_handle: int, rel_pos: list[float], tilt_deg: float = 18.0) -> int:
    """Attaches a calibrated 64x64 perspective RGB-D DepthCamera matching src/perception.py."""
    # options bitfield: 1 (explicit handling) | 2 (perspective projection) = 3, depth enabled
    int_params = [64, 64, 0, 0]
    float_params = [
        0.10,               # near clipping plane (m)
        3.50,               # far clipping plane (m)
        math.radians(60.0), # perspective FOV angle (60 deg)
        0.04,               # sensor visual size
        0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    ]
    cam = sim.createVisionSensor(3, int_params, float_params)
    sim.setObjectAlias(cam, "DepthCamera")
    sim.setObjectParent(cam, parent_handle, False)

    # Align camera frame to src/perception.py convention:
    # +Z forward tilted down tilt_deg, +X left (+Y_rover), +Y up (+Z_rover tilted forward)
    tilt = math.radians(tilt_deg)
    cam_mat = [
        0.0, math.sin(tilt),  math.cos(tilt), rel_pos[0],
        1.0, 0.0,             0.0,            rel_pos[1],
        0.0, math.cos(tilt), -math.sin(tilt), rel_pos[2],
    ]
    sim.setObjectMatrix(cam, cam_mat, parent_handle)
    return cam


def spawn_summit_xl_rover(
    sim,
    start_xy: tuple[float, float] = (-4.0, -4.0),
    ground_z: float = 0.0,
    yaw_rad: float = math.pi / 4.0,
) -> int:
    """
    Loads CoppeliaSim's built-in 4WD Robotnik Summit XL with independent suspension,
    disables its default demo script, tunes wheel torque/friction for steep climbs,
    and attaches the calibrated 64x64 DepthCamera.
    """
    app_dir = sim.getStringParam(sim.stringparam_application_path)
    model_path = os.path.join(app_dir, "models", "robots", "mobile", "Robotnik_Summit_XL140701.ttm")
    if not os.path.isfile(model_path):
        print(f"[Rover] Summit XL model not found at {model_path}; falling back to custom 4WD rover.")
        return spawn_rugged_4wd_rover(sim, start_xy=start_xy, ground_z=ground_z, yaw_rad=yaw_rad)

    _remove_all_rovers(sim)
    rover = sim.loadModel(model_path)
    sim.setObjectAlias(rover, SUMMIT_ALIAS)

    # Remove built-in demo script so Python has full motor control
    try:
        script_h = sim.getObject(f"/{SUMMIT_ALIAS}/Script")
        sim.removeObjects([script_h])
    except Exception:
        pass

    # Tune 4WD motor torque and tire grip for steep hills (Summit XL is ~36 kg total)
    for motor_name in ("front_left_wheel", "back_left_wheel", "front_right_wheel", "back_right_wheel"):
        try:
            mh = sim.getObject(f"/{SUMMIT_ALIAS}/{motor_name}")
            sim.setJointMaxForce(mh, 50.0)
            sim.setJointTargetVelocity(mh, 0.0)
        except Exception:
            pass

    for wheel_name in (
        "SummitXLFrontLeftWheel",
        "SummitXLRearLeftWheel",
        "SummitXLFrontRightWheel",
        "SummitXLRearRightWheel",
    ):
        try:
            wh = sim.getObject(f"/{SUMMIT_ALIAS}/{wheel_name}")
            _set_wheel_friction(sim, wh, 1.8)
        except Exception:
            pass

    # Summit XL wheel bottom sits ~0.308m below root center; spawn 2cm clear of ground_z
    sx, sy = float(start_xy[0]), float(start_xy[1])
    rover_z = float(ground_z) + 0.33
    sim.setObjectPosition(rover, [sx, sy, rover_z], sim.handle_world)
    sim.setObjectOrientation(rover, [0.0, 0.0, yaw_rad], sim.handle_world)

    # Mount calibrated 64x64 DepthCamera on front top deck of Summit XL
    _attach_depth_camera(sim, rover, rel_pos=[0.30, 0.0, 0.22], tilt_deg=20.0)

    print(
        f"[Rover] Spawned 4WD Robotnik Summit XL '/{SUMMIT_ALIAS}' at ({sx:.2f}, {sy:.2f}, {rover_z:.3f}) "
        "| Independent Suspension | 4x 50 N*m"
    )
    return rover


def spawn_rugged_4wd_rover(
    sim,
    start_xy: tuple[float, float] = (-4.0, -4.0),
    ground_z: float = 0.0,
    yaw_rad: float = math.pi / 4.0,
) -> int:
    """
    Removes any existing rover and builds a custom rugged 4WD rover (/TopoRover)
    resting cleanly on ground_z at start_xy, facing yaw_rad.
    """
    _remove_all_rovers(sim)

    sx, sy = float(start_xy[0]), float(start_xy[1])
    chassis_z = float(ground_z) + CHASSIS_Z_OFFSET + 0.02

    # 1. Main Dynamic Chassis Body (8.0 kg; + 4x0.5 kg wheels = 10.0 kg total)
    chassis = sim.createPrimitiveShape(sim.primitiveshape_cuboid, [CHASSIS_L, CHASSIS_W, CHASSIS_H], 0)
    sim.setObjectAlias(chassis, ROVER_ALIAS)
    sim.setObjectInt32Param(chassis, sim.shapeintparam_static, 0)
    sim.setObjectInt32Param(chassis, sim.shapeintparam_respondable, 1)
    sim.setObjectInt32Param(chassis, sim.shapeintparam_respondable_mask, 0xFFF0)
    sim.setShapeMass(chassis, 8.0)
    _set_color(sim, chassis, [0.18, 0.22, 0.28])
    sim.setObjectPosition(chassis, [sx, sy, chassis_z], sim.handle_world)
    sim.setObjectOrientation(chassis, [0.0, 0.0, yaw_rad], sim.handle_world)

    # 2. Decorative Visual Top Deck, Solar Panel & Camera Mast
    deck = sim.createPrimitiveShape(sim.primitiveshape_cuboid, [0.36, 0.30, 0.03], 0)
    sim.setObjectAlias(deck, "TopDeck")
    sim.setObjectInt32Param(deck, sim.shapeintparam_static, 1)
    sim.setObjectInt32Param(deck, sim.shapeintparam_respondable, 0)
    _set_color(sim, deck, [0.85, 0.62, 0.16])
    sim.setObjectParent(deck, chassis, False)
    sim.setObjectPosition(deck, [-0.03, 0.0, CHASSIS_H / 2.0 + 0.015], chassis)
    sim.setObjectOrientation(deck, [0.0, 0.0, 0.0], chassis)

    mast = sim.createPrimitiveShape(sim.primitiveshape_cylinder, [0.035, 0.035, 0.20], 0)
    sim.setObjectAlias(mast, "CameraMast")
    sim.setObjectInt32Param(mast, sim.shapeintparam_static, 1)
    sim.setObjectInt32Param(mast, sim.shapeintparam_respondable, 0)
    _set_color(sim, mast, [0.75, 0.78, 0.82])
    sim.setObjectParent(mast, chassis, False)
    sim.setObjectPosition(mast, [0.16, 0.0, CHASSIS_H / 2.0 + 0.10], chassis)
    sim.setObjectOrientation(mast, [0.0, 0.0, 0.0], chassis)

    cam_head = sim.createPrimitiveShape(sim.primitiveshape_cuboid, [0.06, 0.12, 0.05], 0)
    sim.setObjectAlias(cam_head, "CameraHousing")
    sim.setObjectInt32Param(cam_head, sim.shapeintparam_static, 1)
    sim.setObjectInt32Param(cam_head, sim.shapeintparam_respondable, 0)
    _set_color(sim, cam_head, [0.12, 0.12, 0.14])
    sim.setObjectParent(cam_head, chassis, False)
    sim.setObjectPosition(cam_head, [0.18, 0.0, CHASSIS_H / 2.0 + 0.21], chassis)
    sim.setObjectOrientation(cam_head, [0.0, math.radians(18.0), 0.0], chassis)

    # 3. Four High-Torque Driven Revolute Joints + Rugged Wheels
    wheel_specs = [
        ("frontLeftMotor", "frontLeftWheel", +AXLE_X, +TRACK_Y),
        ("rearLeftMotor", "rearLeftWheel", -AXLE_X, +TRACK_Y),
        ("frontRightMotor", "frontRightWheel", +AXLE_X, -TRACK_Y),
        ("rearRightMotor", "rearRightWheel", -AXLE_X, -TRACK_Y),
    ]

    for motor_name, wheel_name, wx, wy in wheel_specs:
        joint = sim.createJoint(sim.joint_revolute, sim.jointmode_dynamic, 0, [0.08, 0.025])
        sim.setObjectAlias(joint, motor_name)
        sim.setObjectParent(joint, chassis, False)
        sim.setObjectPosition(joint, [wx, wy, WHEEL_Z_IN_CHASSIS], chassis)
        sim.setObjectOrientation(joint, [-math.pi / 2.0, 0.0, 0.0], chassis)
        sim.setObjectInt32Param(joint, sim.jointintparam_dynctrlmode, sim.jointdynctrl_velocity)
        sim.setJointMaxForce(joint, MOTOR_MAX_TORQUE)
        sim.setJointTargetVelocity(joint, 0.0)

        wheel = sim.createPrimitiveShape(
            sim.primitiveshape_cylinder, [WHEEL_RADIUS * 2.0, WHEEL_RADIUS * 2.0, WHEEL_WIDTH], 0
        )
        sim.setObjectAlias(wheel, wheel_name)
        sim.setObjectInt32Param(wheel, sim.shapeintparam_static, 0)
        sim.setObjectInt32Param(wheel, sim.shapeintparam_respondable, 1)
        sim.setObjectInt32Param(wheel, sim.shapeintparam_respondable_mask, 0xFF0F)
        sim.setShapeMass(wheel, 0.5)
        _set_color(sim, wheel, [0.12, 0.12, 0.13])
        _set_wheel_friction(sim, wheel, WHEEL_FRICTION)
        sim.setObjectParent(wheel, joint, False)
        sim.setObjectPosition(wheel, [0.0, 0.0, 0.0], joint)
        sim.setObjectOrientation(wheel, [0.0, 0.0, 0.0], joint)

        hub = sim.createPrimitiveShape(
            sim.primitiveshape_cuboid, [WHEEL_RADIUS * 1.1, 0.03, WHEEL_WIDTH + 0.008], 0
        )
        sim.setObjectAlias(hub, f"{wheel_name}_hub")
        sim.setObjectInt32Param(hub, sim.shapeintparam_static, 1)
        sim.setObjectInt32Param(hub, sim.shapeintparam_respondable, 0)
        _set_color(sim, hub, [0.88, 0.45, 0.10])
        sim.setObjectParent(hub, wheel, False)
        sim.setObjectPosition(hub, [0.0, 0.0, 0.0], wheel)
        sim.setObjectOrientation(hub, [0.0, 0.0, 0.0], wheel)

    # 4. Calibrated 64x64 Perspective RGB-D DepthCamera
    _attach_depth_camera(sim, chassis, rel_pos=[0.22, 0.0, CHASSIS_H / 2.0 + 0.21], tilt_deg=18.0)

    print(
        f"[Rover] Spawned rugged 4WD '/{ROVER_ALIAS}' at ({sx:.2f}, {sy:.2f}, {chassis_z:.3f}) "
        f"| 4x {MOTOR_MAX_TORQUE:.0f} N*m | R={WHEEL_RADIUS:.2f}m | Track={TRACK_Y * 2:.2f}m"
    )
    return chassis


def spawn_rover(
    sim,
    rover_type: str = "summit",
    start_xy: tuple[float, float] = (-4.0, -4.0),
    ground_z: float = 0.0,
    yaw_rad: float = math.pi / 4.0,
) -> int:
    if rover_type == "summit":
        return spawn_summit_xl_rover(sim, start_xy=start_xy, ground_z=ground_z, yaw_rad=yaw_rad)
    return spawn_rugged_4wd_rover(sim, start_xy=start_xy, ground_z=ground_z, yaw_rad=yaw_rad)


if __name__ == "__main__":
    client = RemoteAPIClient()
    sim = client.require("sim")
    sim.stopSimulation()
    spawn_rover(sim, rover_type="summit")
