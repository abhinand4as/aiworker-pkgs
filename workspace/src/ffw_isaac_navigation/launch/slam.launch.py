"""slam_toolbox (online async, mapping) on /scan, publishing /map and TF map -> odom.

Expects the robot to be up (bringup.launch.py); nav_stack.launch.py adds the wait for it. The map
frame is where the robot stood when mapping started; scripts/save_map moves a saved map into the
world frame (maps/README.md).
"""

from __future__ import annotations

from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction

from ffw_isaac_navigation import launching, nav_params, stack


def _setup(context: LaunchContext) -> list:
    files = nav_params.prepare(
        launching.share(),
        ["slam"],
        launching.text(context, "params_overrides"),
        launching.run_dir(),
    )
    return stack.slam(files["slam"])


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_overrides",
                default_value="",
                description="JSON shaped like config/*.yaml, merged over them",
            ),
            stack.use_sim_time(),
            OpaqueFunction(function=_setup),
        ]
    )
