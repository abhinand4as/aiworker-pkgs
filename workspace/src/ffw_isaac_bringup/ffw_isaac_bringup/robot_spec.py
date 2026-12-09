"""What we expect the upstream FFW-SG2 to be, written down once.

Contract tests compare upstream's URDF and controller YAML against these names, so an upstream
rename or a new joint fails a test instead of a simulation. Nothing here is read from upstream:
if this file and ai_worker disagree, a human decides which one is wrong.
"""

from __future__ import annotations

from dataclasses import dataclass

MODEL = "ffw_sg2_rev1_follower"
XACRO_PACKAGE = "ffw_description"
CONTROLLERS_PACKAGE = "ffw_bringup"
CONTROLLERS_RELPATH = f"config/{MODEL}/ffw_sg2_follower_ai_hardware_controller.yaml"

CONTROLLER_MANAGER = "controller_manager"

ARM_L_JOINTS = tuple(f"arm_l_joint{i}" for i in range(1, 8))
ARM_R_JOINTS = tuple(f"arm_r_joint{i}" for i in range(1, 8))
HEAD_JOINTS = ("head_joint1", "head_joint2")
LIFT_JOINTS = ("lift_joint",)
STEER_JOINTS = ("left_wheel_steer", "right_wheel_steer", "rear_wheel_steer")
WHEEL_JOINTS = ("left_wheel_drive", "right_wheel_drive", "rear_wheel_drive")
GRIPPER_JOINTS = ("gripper_l_joint1", "gripper_r_joint1")


@dataclass(frozen=True)
class Mimic:
    """A URDF <mimic> joint: follower = multiplier * leader (+ offset 0 for the SG2)."""

    follower: str
    leader: str
    multiplier: float


MIMIC_JOINTS = tuple(
    Mimic(f"gripper_{side}_joint{i}", f"gripper_{side}_joint1", 1.0)
    for side in ("l", "r")
    for i in (2, 3, 4)
)

# ros2_control system "ffw_sg2_follower": 22 position-commanded joints.
FOLLOWER_JOINTS = (
    *ARM_R_JOINTS,
    GRIPPER_JOINTS[1],
    *ARM_L_JOINTS,
    GRIPPER_JOINTS[0],
    *HEAD_JOINTS,
    *LIFT_JOINTS,
    *STEER_JOINTS,
)
# ros2_control system "ffw_sg2_base": 3 velocity-commanded joints.
BASE_JOINTS = WHEEL_JOINTS

FOLLOWER_SYSTEM = "ffw_sg2_follower"
BASE_SYSTEM = "ffw_sg2_base"
SENSOR_SYSTEM = "ffw_sg2_sensor"

# Command / state interfaces per ros2_control system, as upstream declares them.
SYSTEM_INTERFACES = {
    FOLLOWER_SYSTEM: (("position",), ("position", "velocity", "effort")),
    BASE_SYSTEM: (("velocity",), ("position", "velocity", "effort")),
}
SYSTEM_JOINTS = {FOLLOWER_SYSTEM: FOLLOWER_JOINTS, BASE_SYSTEM: BASE_JOINTS}

# Every non-fixed URDF joint: controllable ones plus the mimic followers.
CONTROLLABLE_JOINTS = (*FOLLOWER_JOINTS, *BASE_JOINTS)
ALL_MOVABLE_JOINTS = (*CONTROLLABLE_JOINTS, *(m.follower for m in MIMIC_JOINTS))
# Prismatic joints: gains in N/m, not converted to per-degree like the revolute ones.
LINEAR_JOINTS = LIFT_JOINTS

# Frames other components attach to (sensors in Isaac, scan merger, Nav2, MoveIt).
BASE_LINK = "base_link"
LIDAR_LINKS = ("lidar_l_link", "lidar_r_link")
IMU_LINK = "imu_link"
CAMERA_LINKS = ("zed_camera_link", "camera_left_link", "camera_right_link")
END_EFFECTOR_LINKS = ("end_effector_l_link", "end_effector_r_link")
REQUIRED_LINKS = (BASE_LINK, *LIDAR_LINKS, IMU_LINK, *CAMERA_LINKS, *END_EFFECTOR_LINKS)

# Base footprint polygon in base_link (m): the base mesh bounds (x -0.40..0.23, y -0.30..0.30)
# padded (architecture 7.2). Nav2's costmaps use it (ffw_isaac_navigation test_frames_contract) and
# the test arena's spawn clearances are checked against it (test_worlds).
BASE_FOOTPRINT = ((0.25, 0.32), (0.25, -0.32), (-0.42, -0.32), (-0.42, 0.32))

# Controllers we spawn, in order. Each stage starts only after the previous one succeeded.
JOINT_STATE_BROADCASTER = "joint_state_broadcaster"
MOTION_CONTROLLERS = (
    "arm_l_controller",
    "arm_r_controller",
    "head_controller",
    "lift_controller",
    "swerve_drive_controller",
)
SPAWN_STAGES = ((JOINT_STATE_BROADCASTER,), MOTION_CONTROLLERS)
SPAWNED_CONTROLLERS = (JOINT_STATE_BROADCASTER, *MOTION_CONTROLLERS)

# Defined upstream, never spawned here (architecture 3.1 rule 3): the robot manager drives LEDs
# and torque on real Dynamixels, and the steering-initial-position JTC would claim the steering
# joints that swerve_drive_controller owns.
NEVER_SPAWNED = ("ffw_robot_manager", "swerve_steering_initial_position_controller")

# Joints each spawned controller must claim, and with which command interface.
CONTROLLER_JOINTS = {
    "arm_l_controller": ((*ARM_L_JOINTS, GRIPPER_JOINTS[0]), "position"),
    "arm_r_controller": ((*ARM_R_JOINTS, GRIPPER_JOINTS[1]), "position"),
    "head_controller": (HEAD_JOINTS, "position"),
    "lift_controller": (LIFT_JOINTS, "position"),
}
SWERVE_CONTROLLER = "swerve_drive_controller"
