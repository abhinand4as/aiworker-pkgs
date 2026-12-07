"""RViz with the bring-up view: robot model, TF, /scan and /odom in the odom frame."""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE = "ffw_isaac_bringup"


def _setup(context: LaunchContext) -> list:
    config = LaunchConfiguration("rviz_config").perform(context)
    if not config:
        config = os.path.join(
            get_package_share_directory(PACKAGE), "config", "rviz", "bringup.rviz"
        )
    if not os.path.isfile(config):
        raise FileNotFoundError(f"rviz_config:={config} does not exist")
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower()
    if use_sim_time not in ("true", "false"):
        raise ValueError(f"use_sim_time:={use_sim_time!r} is not true or false")
    return [
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", config],
            parameters=[{"use_sim_time": use_sim_time == "true"}],
            output="log",
        )
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "rviz_config",
                default_value="",
                description="RViz config file; empty for config/rviz/bringup.rviz",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                choices=["true", "false"],
                description="false only without a simulator (hardware:=mock)",
            ),
            OpaqueFunction(function=_setup),
        ]
    )
