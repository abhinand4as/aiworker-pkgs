"""Shared plumbing for this package's tier-3 (`simulator`) suites, on ffw_isaac_bringup's harness.

Each suite runs its own nav_sim.launch.py in test_arena, headless, no RViz (one Isaac per suite;
CTest's RESOURCE_LOCK keeps them serial) and subclasses NavTestCase, which waits for the six
controllers (sim_harness.SimTestCase) and then for the navigation stack's lifecycle managers.

Frames: ground truth (`/isaac/ground_truth/odom`) is the base pose relative to the spawn pose.
world_pose() composes it with the spawn pose from spawn.yaml, giving the true pose in the world
frame, which is also the frame of every committed map (maps/README.md). Goals are in `map`.

ffw_isaac_bringup's test/ and tools/ are not installed, so they are read from its source tree:
CMake passes FFW_ISAAC_BRINGUP_SRC (the sibling package in this repository).

Not a test module: launch_testing only collects files named test_*.launch.py.
"""

from __future__ import annotations

import importlib.util
import math
import os
import sys
import time
from pathlib import Path

import launch_testing
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.time import Time
from std_srvs.srv import Trigger

BRINGUP_SRC = Path(
    os.environ.get(
        "FFW_ISAAC_BRINGUP_SRC", Path(__file__).resolve().parents[2] / "ffw_isaac_bringup"
    )
)
sys.path.insert(0, str(BRINGUP_SRC / "test"))
import sim_harness as h  # noqa: E402

from ffw_isaac_bringup import spawn as spawn_mod  # noqa: E402

PACKAGE = "ffw_isaac_navigation"
WORLD = "test_arena"
STACK_TIMEOUT_S = 120.0  # wall, after the controllers are active: lifecycle bring-up + AMCL/SLAM

# drive_to: ground-truth P control for scripted routes. Waypoints are reached within these.
DRIVE_GAIN = 1.5  # 1/s
DRIVE_TOLERANCE_M = 0.05
DRIVE_TOLERANCE_RAD = 0.05


def arena():
    """ffw_isaac_bringup's tools/build_test_arena.py: the arena geometry, in the world frame."""
    path = BRINGUP_SRC / "tools" / "build_test_arena.py"
    module_spec = importlib.util.spec_from_file_location("build_test_arena", path)
    module = importlib.util.module_from_spec(module_spec)
    sys.modules[module_spec.name] = module  # dataclasses resolve annotations through sys.modules
    module_spec.loader.exec_module(module)
    return module


def spawn_pose(preset: str = spawn_mod.DEFAULT_PRESET) -> h.Pose2D:
    path = Path(get_package_share_directory("ffw_isaac_bringup")) / "config/isaac/spawn.yaml"
    s = spawn_mod.resolve(path, WORLD, preset)
    return h.Pose2D(s.x, s.y, s.z, s.yaw)


def nav_sim_description(run_dir: Path, **args: str) -> LaunchDescription:
    """nav_sim.launch.py in test_arena, headless, no RViz, plus ReadyToTest."""
    h.ensure_robot_usd()
    share = get_package_share_directory(PACKAGE)
    launch_args = {"world": WORLD, "headless": "true", "rviz": "false", "run_dir": str(run_dir)}
    launch_args.update(args)
    nav_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "nav_sim.launch.py")),
        launch_arguments=launch_args.items(),
    )
    return LaunchDescription([nav_sim, launch_testing.actions.ReadyToTest()])


def compose(base: h.Pose2D, rel: h.Pose2D) -> h.Pose2D:
    c, s = math.cos(base.yaw), math.sin(base.yaw)
    return h.Pose2D(
        base.x + c * rel.x - s * rel.y,
        base.y + s * rel.x + c * rel.y,
        rel.z,
        h.wrap(base.yaw + rel.yaw),
    )


class NavTestCase(h.SimTestCase):
    """Subclasses set RUN_DIR and LIFECYCLE_MANAGERS (names without the `lifecycle_manager_`)."""

    LIFECYCLE_MANAGERS: tuple[str, ...] = ()
    SPAWN: h.Pose2D

    @classmethod
    def setUpClass(cls) -> None:
        super().setUpClass()
        cls.SPAWN = spawn_pose()
        cls.stack_state = cls._wait_for_stack()

    def setUp(self) -> None:
        super().setUp()
        if not all(self.stack_state.values()):
            self.fail(f"navigation stack not up: {self.stack_state}")

    @classmethod
    def _wait_for_stack(cls) -> dict[str, bool]:
        state = dict.fromkeys(cls.LIFECYCLE_MANAGERS, False)
        state["tf map -> base_link"] = False
        deadline = time.monotonic() + STACK_TIMEOUT_S
        while time.monotonic() < deadline and not all(state.values()):
            for manager in cls.LIFECYCLE_MANAGERS:
                if not state[manager]:
                    res = cls._call(
                        Trigger, f"/lifecycle_manager_{manager}/is_active", Trigger.Request()
                    )
                    state[manager] = bool(res and res.success)
            state["tf map -> base_link"] = cls.tf.can_transform("map", "base_link", Time())
            time.sleep(0.5)
        return state

    def world_pose(self) -> h.Pose2D:
        """True base pose in the world (= committed map) frame."""
        return compose(self.SPAWN, self.gt_pose())

    def drive_to(
        self, x: float, y: float, yaw: float, v_max: float = 0.3, sim_timeout: float = 60.0
    ) -> h.Pose2D:
        """Drive to a world pose on ground-truth feedback (P control), for scripted mapping runs.

        Publishes /cmd_vel itself, so only for suites without Nav2 (one writer at a time).
        """
        end = self.now() + sim_timeout
        wall_end = time.monotonic() + h.WALL_GUARD_S + h.WALL_PER_SIM_S * sim_timeout
        start = self.world_pose()
        # Translate along the fixed start->target direction, then rotate. Re-aiming at the target
        # every step (P control on the error vector) made the swerve modules re-steer whenever
        # the error direction swung near a waypoint: 507 s of sim time for a 12 m route.
        heading = math.atan2(y - start.y, x - start.x)
        remaining = math.hypot(x - start.x, y - start.y)
        msg = Twist()
        while remaining > DRIVE_TOLERANCE_M and self.now() < end and time.monotonic() < wall_end:
            p = self.world_pose()
            remaining = (x - p.x) * math.cos(heading) + (y - p.y) * math.sin(heading)
            speed = min(v_max, max(0.05, DRIVE_GAIN * remaining))
            rel = heading - p.yaw  # world direction expressed in the base frame
            msg.linear.x, msg.linear.y = speed * math.cos(rel), speed * math.sin(rel)
            msg.angular.z = 0.0
            self.cmd_vel.publish(msg)
            self.spin_for(0.05)
        msg = Twist()
        while self.now() < end and time.monotonic() < wall_end:
            dyaw = h.wrap(yaw - self.world_pose().yaw)
            if abs(dyaw) < DRIVE_TOLERANCE_RAD:
                break
            msg.angular.z = math.copysign(min(0.5, max(0.1, DRIVE_GAIN * abs(dyaw))), dyaw)
            self.cmd_vel.publish(msg)
            self.spin_for(0.05)
        self.spin_for(1.0, lambda: self.cmd_vel.publish(Twist()))
        return self.world_pose()

    def navigate(self, x: float, y: float, yaw: float, sim_timeout: float):
        """NavigateToPose to (x, y, yaw) in `map`; records ground truth while it runs.

        Returns (status, sim seconds taken, world poses seen). Cancels on timeout.
        """
        client = ActionClient(self.node, NavigateToPose, "/navigate_to_pose")
        try:
            self.assertTrue(
                client.wait_for_server(timeout_sec=h.CALL_TIMEOUT_S), "navigate_to_pose"
            )
            goal = NavigateToPose.Goal()
            goal.pose = PoseStamped()
            goal.pose.header.frame_id = "map"
            goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
            goal.pose.pose.orientation.z = math.sin(yaw / 2)
            goal.pose.pose.orientation.w = math.cos(yaw / 2)
            poses: list[h.Pose2D] = []
            start = self.now()
            handle = self._wait_future(client.send_goal_async(goal), h.CALL_TIMEOUT_S)
            self.assertTrue(handle is not None and handle.accepted, "goal rejected")
            result = handle.get_result_async()

            def done() -> bool:
                poses.append(self.world_pose())
                return result.done()

            finished = self.spin_until(done, sim_timeout)
            took = self.now() - start
            if not finished:
                self._wait_future(handle.cancel_goal_async(), h.CALL_TIMEOUT_S)
                return GoalStatus.STATUS_UNKNOWN, took, poses
            return result.result().status, took, poses
        finally:
            client.destroy()


def trace(poses: list, every: int = 200) -> str:
    """Every `every`-th pose as (x, y, yaw): where a run went, for the evidence line."""
    picked = poses[::every] + poses[-1:]
    return " ".join(f"({p.x:.2f},{p.y:.2f},{p.yaw:.2f})" for p in picked)


def status_name(status: int) -> str:
    names = {
        GoalStatus.STATUS_SUCCEEDED: "succeeded",
        GoalStatus.STATUS_ABORTED: "aborted",
        GoalStatus.STATUS_CANCELED: "canceled",
        GoalStatus.STATUS_UNKNOWN: "timed out",
    }
    return names.get(status, str(status))
