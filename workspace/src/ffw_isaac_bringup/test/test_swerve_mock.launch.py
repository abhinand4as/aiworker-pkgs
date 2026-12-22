"""robot.launch.py hardware:=mock: /cmd_vel drives /odom and TF odom -> base_link.

mock_components mirrors each command into its state, so this checks the swerve controller's
wiring and kinematics (module geometry, interfaces, holonomic y), not physics.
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
from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from ffw_isaac_bringup import robot_spec as spec

ACTIVE_WITHIN_S = 45.0
CMD_RATE_HZ = 20.0
DRIVE_S = 3.0
SPEED_MPS = 0.2
# 0.2 m/s for 3 s is 0.6 m. Measured on mock hardware (2026-12-07): x 0.602 m, y 0.600 m,
# cross-axis drift 0.000 m; mock states mirror commands, so only start-up timing varies.
MIN_TRAVEL_M = 0.5
MAX_CROSS_DRIFT_M = 0.02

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


class TestSwerveMock(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node("test_swerve_mock")
        cls.odom: Odometry | None = None
        cls.node.create_subscription(Odometry, "/odom", cls._on_odom, 10)
        cls.cmd = cls.node.create_publisher(Twist, "/cmd_vel", 10)
        cls.tf_buffer = Buffer()
        cls.tf_listener = TransformListener(cls.tf_buffer, cls.node)

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _on_odom(cls, msg: Odometry) -> None:
        cls.odom = msg

    def _spin(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def _wait_swerve_active(self) -> None:
        client = self.node.create_client(
            ListControllers, f"/{spec.CONTROLLER_MANAGER}/list_controllers"
        )
        deadline = time.monotonic() + ACTIVE_WITHIN_S
        while time.monotonic() < deadline:
            if client.wait_for_service(timeout_sec=0.5):
                future = client.call_async(ListControllers.Request())
                rclpy.spin_until_future_complete(self.node, future, timeout_sec=2.0)
                states = {
                    c.name: c.state
                    for c in (future.result() or ListControllers.Response()).controller
                }
                if states.get(spec.SWERVE_CONTROLLER) == "active" and self.odom is not None:
                    return
            self._spin(0.5)
        self.fail(f"{spec.SWERVE_CONTROLLER} not active with /odom within {ACTIVE_WITHIN_S:.0f} s")

    def _drive(self, vx: float, vy: float, seconds: float) -> None:
        msg = Twist()
        msg.linear.x, msg.linear.y = vx, vy
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.cmd.publish(msg)
            self._spin(1.0 / CMD_RATE_HZ)
        self.cmd.publish(Twist())
        self._spin(1.0)  # let the base stop and the last odometry arrive

    def _position(self) -> tuple[float, float]:
        p = self.odom.pose.pose.position
        return p.x, p.y

    def test_drive_x_then_y(self) -> None:
        self._wait_swerve_active()
        x0, y0 = self._position()

        self._drive(SPEED_MPS, 0.0, DRIVE_S)
        x1, y1 = self._position()
        self.assertGreater(x1 - x0, MIN_TRAVEL_M, f"x travel {x1 - x0:.3f} m")
        self.assertLess(abs(y1 - y0), MAX_CROSS_DRIFT_M, f"y drift {y1 - y0:.3f} m")

        self._drive(0.0, SPEED_MPS, DRIVE_S)
        x2, y2 = self._position()
        self.assertGreater(y2 - y1, MIN_TRAVEL_M, f"y travel {y2 - y1:.3f} m")
        self.assertLess(abs(x2 - x1), MAX_CROSS_DRIFT_M, f"x drift {x2 - x1:.3f} m")

        tf = self.tf_buffer.lookup_transform(
            self.odom.header.frame_id, spec.BASE_LINK, Time(), timeout=Duration(seconds=2.0)
        )
        self.assertEqual(self.odom.header.frame_id, "odom")
        self.assertAlmostEqual(tf.transform.translation.x, x2, delta=0.05)
        self.assertAlmostEqual(tf.transform.translation.y, y2, delta=0.05)
        self.node.get_logger().info(
            f"measured: x {x1 - x0:.3f} m, then y {y2 - y1:.3f} m; drift {y1 - y0:.3f}/{x2 - x1:.3f} m"
        )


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
