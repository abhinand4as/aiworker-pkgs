"""MoveIt plans and executes through the real controller wiring, without a simulator.

robot.launch.py hardware:=mock (ros2_control_node + mock_components, the controllers and merged
YAML Isaac uses) plus move_group.launch.py on wall time. Plan criterion: `arm_l` to `ready` via the
MoveGroup action. Also gripper_l to `close`: a one-joint trajectory that MoveIt must route through
the 8-joint arm_l_controller as a partial goal, the wiring architecture 7.3 relies on. Mock hardware
mirrors commands into states, so final positions match the targets closely.
"""

from __future__ import annotations

import os
import sys
import time
import unittest
from pathlib import Path

import launch_testing
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from sensor_msgs.msg import JointState

sys.path.insert(0, str(Path(__file__).resolve().parent))
import moveit_harness as mh  # noqa: E402

# Wall seconds for the mock controllers to activate and move_group to load.
READY_WITHIN_S = 90.0  # measured 7.0 s on the dev machine
MAX_ERROR_RAD = 0.005  # mock hardware copies commands to states; JTC ends on the last point
ALLOWED_EXIT_CODES = (0, -2, -15)
# launch names processes <executable>-<n>. Exit codes not checked; see TestShutdown.
UNCHECKED_PROCESSES = ("move_group-", "ros2_control_node-")


def _include(package: str, name: str, args: dict[str, str]) -> IncludeLaunchDescription:
    path = os.path.join(get_package_share_directory(package), "launch", name)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=args.items()
    )


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription(
        [
            _include("ffw_isaac_bringup", "robot.launch.py", {"hardware": "mock", "rviz": "false"}),
            _include("ffw_isaac_moveit_config", "move_group.launch.py", {"use_sim_time": "false"}),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestMoveItMockExecute(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node("test_moveit_mock_execute")
        cls.joints: dict[str, float] = {}
        cls.node.create_subscription(JointState, "/joint_states", cls._on_joints, 10)
        cls.moveit = mh.MoveGroupClient(
            cls.node, spin=lambda: rclpy.spin_once(cls.node, timeout_sec=mh.POLL_S)
        )
        start = time.monotonic()
        cls.ready = cls.moveit.wait_for_server(READY_WITHIN_S)
        print(f"move_group ready after {time.monotonic() - start:.1f} s wall", flush=True)

    @classmethod
    def tearDownClass(cls) -> None:
        cls.moveit.destroy()
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _on_joints(cls, msg: JointState) -> None:
        cls.joints.update(zip(msg.name, msg.position, strict=True))

    def _move(self, group: str, state: str) -> None:
        self.assertTrue(self.ready, f"{mh.MOVE_ACTION} not up within {READY_WITHIN_S} s")
        targets = mh.named_target(group, state)
        code, took = self.moveit.move(group, targets)
        # Let /joint_states catch up with the last trajectory point.
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=mh.POLL_S)
        errors = {j: abs(self.joints.get(j, float("inf")) - v) for j, v in targets.items()}
        worst = max(errors.values())
        print(
            f"{group} -> {state}: {mh.error_name(code)} in {took:.1f} s wall; "
            f"worst error {worst:.5f}",
            flush=True,
        )
        self.assertEqual(code, mh.SUCCESS, f"{group} -> {state}: {mh.error_name(code)}")
        self.assertLess(worst, MAX_ERROR_RAD, errors)

    def test_arm_l_to_ready(self) -> None:
        self._move("arm_l", "ready")

    def test_gripper_l_close(self) -> None:
        self._move("gripper_l", "close")


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info) -> None:
        # SIGINT at teardown: rclcpp nodes exit 0 or -2, rclpy nodes may report -2 / -15.
        # wait_for_controllers exits 0 once the controllers are up.
        #
        # Not checked: two stock Jazzy binaries that do not survive their own teardown.
        # - move_group segfaulted in rclcpp::Executor::~Executor() called from its main() after
        #   SIGINT (-11, CI on ros:jazzy, PR #9); locally it hangs until launch escalates to
        #   SIGTERM (-15) or, once in three runs, SIGKILL (-9).
        # - ros2_control_node logs "[pal_statistics]: Exception in publisher thread: context
        #   cannot be slept with because it's invalid!" at every shutdown; sometimes it then hangs
        #   until SIGKILL (-9).
        # Neither exit status says anything about our configuration; the test methods above check
        # that MoveIt planned and the controllers executed.
        failed = [
            f"{info.process_name} exited with {info.returncode}"
            for info in proc_info
            if not info.process_name.startswith(UNCHECKED_PROCESSES)
            and info.returncode not in ALLOWED_EXIT_CODES
        ]
        self.assertFalse(failed, failed)
