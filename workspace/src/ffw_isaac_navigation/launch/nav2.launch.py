"""Nav2 navigation servers for the SG2: SmacPlanner2D, MPPI (Omni), behaviors, BT navigator,
waypoint follower and the velocity smoother, which is the only /cmd_vel writer.

Needs TF map -> odom from slam.launch.py or localization.launch.py; nav_stack.launch.py starts
the right pair.
"""

from __future__ import annotations

from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction

from ffw_isaac_navigation import launching, nav_params, stack


def _setup(context: LaunchContext) -> list:
    files = nav_params.prepare(
        launching.share(),
        ["nav2"],
        launching.text(context, "params_overrides"),
        launching.run_dir(),
    )
    return stack.nav2(files["nav2"])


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
