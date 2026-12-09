"""move_group for the SG2, started once the trajectory controllers it drives are active.

Runs against whatever hosts the controllers: Isaac Sim (ffw_isaac_bringup bringup.launch.py, the
default, on /clock) or ros2_control_node with mock hardware (robot.launch.py hardware:=mock, which
runs on wall time: pass use_sim_time:=false).
"""

from __future__ import annotations

from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction

from ffw_isaac_moveit_config import launching

ARGS = (
    ("use_sim_time", "true", "false only with ffw_isaac_bringup hardware:=mock (wall time)"),
    (
        "pipeline",
        launching.DEFAULT_PIPELINE,
        "default planning pipeline: ompl, pilz_industrial_motion_planner or chomp",
    ),
)


def _setup(context: LaunchContext) -> list:
    use_sim_time = launching.flag(context, "use_sim_time")
    pipeline = launching.choice(context, "pipeline", launching.PIPELINES)
    cfg = launching.configs(launching.write_urdf(), pipeline)
    return launching.move_group_after_controllers(cfg, use_sim_time)


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            *(DeclareLaunchArgument(n, default_value=d, description=h) for n, d, h in ARGS),
            OpaqueFunction(function=_setup),
        ]
    )
