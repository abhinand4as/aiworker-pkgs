"""MoveIt parameters and nodes for the SG2, built in one place for every launch file and test.

The robot description is ffw_isaac_bringup's `description.for_rsp()`, the same URDF
robot_state_publisher publishes, so MoveIt and RViz plan on identical geometry (architecture 7.3).
MoveItConfigsBuilder loads everything else from this package's config/. Our pipeline files sit
directly in config/, where Jazzy's builder looks, so upstream's reload workaround is not needed.

move_group starts only after `wait_for_controllers.py` sees the trajectory controllers active:
MoveIt's simple controller manager connects to each action server once, at startup.

Imports launch, launch_ros and moveit_configs_utils only: no rclpy, so tier-1 tests can build
every action.
"""

from __future__ import annotations

import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from ffw_bringup.launch_utils import start_after_success
from launch import LaunchContext
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ffw_isaac_bringup import controllers, description, robot_spec as spec

PACKAGE = "ffw_isaac_moveit_config"
SRDF = "config/ffw_sg2.srdf"
CONTROLLERS_YAML = "config/moveit_controllers.yaml"
RVIZ_CONFIG = "config/moveit.rviz"
URDF_FILENAME = "ffw_sg2.urdf"

PIPELINES = ("ompl", "pilz_industrial_motion_planner", "chomp")
DEFAULT_PIPELINE = "ompl"
BOOL_CHOICES = ("true", "false")

# Wall seconds wait_for_controllers gives the bring-up: Isaac start, a USD import if stale, the
# spawners. Measured startup ~35 s cached, ~56 s with an import (Phase 5); as navigation's wait.
CONTROLLERS_TIMEOUT_S = 300.0


def share() -> Path:
    return Path(get_package_share_directory(PACKAGE))


def text(context: LaunchContext, name: str) -> str:
    return LaunchConfiguration(name).perform(context).strip()


def choice(context: LaunchContext, name: str, choices: tuple[str, ...]) -> str:
    value = text(context, name).lower()
    if value not in choices:
        raise ValueError(f"{name}:={value!r} is not one of {', '.join(choices)}")
    return value


def flag(context: LaunchContext, name: str) -> bool:
    return choice(context, name, BOOL_CHOICES) == "true"


def moveit_controllers(pkg: Path) -> dict[str, list[str]]:
    """Controller name -> joints, from config/moveit_controllers.yaml."""
    doc = yaml.safe_load((pkg / CONTROLLERS_YAML).read_text(encoding="utf-8"))
    scm = doc["moveit_simple_controller_manager"]
    return {name: list(scm[name]["joints"]) for name in scm["controller_names"]}


def write_urdf(run_dir: Path | None = None) -> Path:
    """Render and validate the RSP variant of the SG2 URDF into a new run directory."""
    urdf = description.for_rsp(description.render_xacro())
    description.validate(urdf, "rsp")
    out = run_dir or controllers.default_run_dir() / "moveit"
    out.mkdir(parents=True, exist_ok=True)
    path = out / URDF_FILENAME
    path.write_text(urdf, encoding="utf-8")
    return path


def configs(urdf_path: Path, pipeline: str = DEFAULT_PIPELINE):
    """MoveItConfigs for the SG2: our SRDF, limits, kinematics, pipelines and controllers."""
    from moveit_configs_utils import MoveItConfigsBuilder

    if pipeline not in PIPELINES:
        raise ValueError(f"pipeline:={pipeline!r} is not one of {', '.join(PIPELINES)}")
    return (
        MoveItConfigsBuilder(robot_name="ffw_sg2", package_name=PACKAGE)
        # An absolute path: the builder joins it to the package path, which keeps it as is.
        .robot_description(file_path=str(urdf_path))
        .robot_description_semantic(file_path=SRDF)
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path=CONTROLLERS_YAML, moveit_manage_controllers=False)
        .planning_scene_monitor(
            # robot_state_publisher owns /robot_description (CLAUDE.md rule 2).
            publish_robot_description=False,
            publish_robot_description_semantic=True,
        )
        .planning_pipelines(default_planning_pipeline=pipeline, pipelines=list(PIPELINES))
        .pilz_cartesian_limits(file_path="config/pilz_cartesian_limits.yaml")
        .sensors_3d(file_path="config/sensors_3d.yaml")
        .to_moveit_configs()
    )


def wait_for_controllers(use_sim_time: bool, pkg: Path | None = None) -> Node:
    names = list(moveit_controllers(pkg or share()))
    return Node(
        package=PACKAGE,
        executable="wait_for_controllers.py",
        arguments=[
            *names,
            "--controller-manager",
            f"/{spec.CONTROLLER_MANAGER}",
            "--timeout",
            str(CONTROLLERS_TIMEOUT_S),
        ],
        parameters=[{"use_sim_time": use_sim_time}],
        output="screen",
    )


def move_group(cfg, use_sim_time: bool) -> Node:
    return Node(
        package="moveit_ros_move_group",
        executable="move_group",
        parameters=[cfg.to_dict(), {"use_sim_time": use_sim_time}],
        output="screen",
    )


def move_group_after_controllers(cfg, use_sim_time: bool) -> list:
    """[waiter, handler that starts move_group once the waiter exits 0]."""
    wait = wait_for_controllers(use_sim_time)
    node = move_group(cfg, use_sim_time)
    return [
        wait,
        RegisterEventHandler(
            OnProcessExit(target_action=wait, on_exit=start_after_success([wait], node))
        ),
    ]


def rviz(cfg, use_sim_time: bool, config: Path | None = None) -> Node:
    """RViz with the MotionPlanning display; it reads the model from its own parameters."""
    return Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_moveit",
        arguments=["-d", os.fspath(config or share() / RVIZ_CONFIG)],
        parameters=[
            cfg.robot_description,
            cfg.robot_description_semantic,
            cfg.robot_description_kinematics,
            cfg.planning_pipelines,
            cfg.joint_limits,
            {"use_sim_time": use_sim_time},
        ],
        output="log",
    )
