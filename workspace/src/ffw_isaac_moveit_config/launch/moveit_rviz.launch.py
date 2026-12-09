"""RViz with MoveIt's MotionPlanning display (config/moveit.rviz), for a running move_group."""

from __future__ import annotations

from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction

from ffw_isaac_moveit_config import launching

ARGS = (("use_sim_time", "true", "false only with ffw_isaac_bringup hardware:=mock (wall time)"),)


def _setup(context: LaunchContext) -> list:
    use_sim_time = launching.flag(context, "use_sim_time")
    cfg = launching.configs(launching.write_urdf())
    return [launching.rviz(cfg, use_sim_time)]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            *(DeclareLaunchArgument(n, default_value=d, description=h) for n, d, h in ARGS),
            OpaqueFunction(function=_setup),
        ]
    )
