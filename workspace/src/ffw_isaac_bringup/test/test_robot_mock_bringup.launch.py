"""robot.launch.py hardware:=mock: every spawned controller reaches `active`.

Proves the description variant, the merged controller YAML and the spawner chain fit together,
including the third-party ffw_swerve_drive_controller, before any simulator is involved.
"""

from __future__ import annotations

import os
import time
import unittest

import launch_testing
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

from ffw_isaac_bringup import robot_spec as spec

ACTIVE_WITHIN_S = 30.0

ALLOWED_EXIT_CODES = (0, -2, -15)
# launch names processes <executable>-<n>. Exit code not checked; see TestShutdown.
UNCHECKED_PROCESSES = ("ros2_control_node-",)


@pytest.mark.launch_test
def generate_test_description():
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("ffw_isaac_bringup"), "launch", "robot.launch.py"
            )
        ),
        launch_arguments={"hardware": "mock", "rviz": "false"}.items(),
    )
    return LaunchDescription([robot, launch_testing.actions.ReadyToTest()])


class TestMockBringup(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node("test_robot_mock_bringup")

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()
        rclpy.shutdown()

    def _list_controllers(self, client) -> dict[str, str]:
        future = client.call_async(ListControllers.Request())
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=2.0)
        if not future.done() or future.result() is None:
            return {}
        return {c.name: c.state for c in future.result().controller}

    def test_all_controllers_active(self) -> None:
        client = self.node.create_client(
            ListControllers, f"/{spec.CONTROLLER_MANAGER}/list_controllers"
        )
        states: dict[str, str] = {}
        deadline = time.monotonic() + ACTIVE_WITHIN_S
        while time.monotonic() < deadline:
            if client.wait_for_service(timeout_sec=0.5):
                states = self._list_controllers(client)
                if all(states.get(c) == "active" for c in spec.SPAWNED_CONTROLLERS):
                    break
            time.sleep(0.5)
        not_active = {c: states.get(c, "absent") for c in spec.SPAWNED_CONTROLLERS}
        not_active = {c: s for c, s in not_active.items() if s != "active"}
        self.assertFalse(not_active, f"not active after {ACTIVE_WITHIN_S:.0f} s: {not_active}")
        for name in spec.NEVER_SPAWNED:
            self.assertNotIn(name, states)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info) -> None:
        # SIGINT at teardown: rclcpp nodes exit 0 or -2, rclpy spawners may report -2 / -15.
        #
        # Not checked: ros2_control_node. Jazzy's stock binary logs "[pal_statistics]: Exception
        # in publisher thread: context cannot be slept with because it's invalid!" at every
        # shutdown; sometimes it then segfaults (-11, CI on ros:jazzy, PR #15) or hangs until
        # SIGKILL (-9). Its exit status says nothing about our configuration; the test methods
        # above check that the controllers came up and worked. Same as test_moveit_mock_execute.
        failed = [
            f"{info.process_name} exited with {info.returncode}"
            for info in proc_info
            if not info.process_name.startswith(UNCHECKED_PROCESSES)
            and info.returncode not in ALLOWED_EXIT_CODES
        ]
        self.assertFalse(failed, failed)
