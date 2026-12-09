"""Shared plumbing for the tier-3 (`simulator`) suites: launch, wait, drive, move, measure.

Each suite runs its own bringup.launch.py world:=empty headless (one Isaac per suite; CTest's
RESOURCE_LOCK isaac_sim keeps them serial) and subclasses SimTestCase, which waits for all six
controllers before any test method runs. Time is sim time throughout: `/clock` from Isaac, and
every duration below is in sim seconds unless it says wall.

The node spins in a background executor thread, so every message is received however long a test
step blocks (spin_once in the test thread handled one callback per call and dropped messages at
these rates). Test code only reads the latest values and waits on futures.

Ground truth is `/isaac/ground_truth/odom` (the `gt_odom` graph): pose relative to the spawn pose,
which is also where swerve_drive_controller starts `/odom`, so the two compare directly.

Not a test module: launch_testing only collects files named test_*.launch.py.
"""

from __future__ import annotations

import json
import math
import os
import tempfile
import threading
import time
import unittest
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

import launch_testing
import rclpy
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

from ffw_isaac_bringup import robot_spec as spec, robot_usd

PACKAGE = "ffw_isaac_bringup"
GT_ODOM_TOPIC = "/isaac/ground_truth/odom"  # isaac/graphs.py GT_ODOM_TOPIC

# Wall seconds for Isaac to start and the spawners to finish. Measured: ~35 s. The USD import
# (~21 s, more on a clean clone) runs earlier, in ensure_robot_usd().
STARTUP_TIMEOUT_S = 240.0
CALL_TIMEOUT_S = 15.0  # wall
# A stalled /clock must fail a wait, not hang it: wall guard = this + WALL_PER_SIM_S * sim span.
WALL_GUARD_S = 30.0
WALL_PER_SIM_S = 10.0
POLL_S = 0.005  # wall seconds between checks while waiting; callbacks run in the executor thread


def new_run_dir(suite: str) -> Path:
    return Path(tempfile.mkdtemp(prefix=f"aiw_{suite}_"))


def ensure_robot_usd() -> None:
    """Import the robot USD now if the cache does not have it.

    launch_testing gives a launch 15 s to reach ReadyToTest, and sim.launch.py imports a stale
    USD before it starts anything: on a clean clone the first suite (test_control_gate) timed out
    in its import and no test ran. generate_test_description() runs before that clock starts, so
    importing here leaves the launch a cache hit.
    """
    robot_usd.ensure()


def bringup_description(run_dir: Path, **args: str) -> LaunchDescription:
    """bringup.launch.py world:=empty, headless, no RViz, plus ReadyToTest."""
    ensure_robot_usd()
    share = get_package_share_directory(PACKAGE)
    launch_args = {"world": "empty", "headless": "true", "rviz": "false", "run_dir": str(run_dir)}
    launch_args.update(args)
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "bringup.launch.py")),
        launch_arguments=launch_args.items(),
    )
    return LaunchDescription([bringup, launch_testing.actions.ReadyToTest()])


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    z: float
    yaw: float

    @classmethod
    def of(cls, msg: Odometry) -> Pose2D:
        p = msg.pose.pose
        return cls(p.position.x, p.position.y, p.position.z, yaw_of(p.orientation))

    def delta_in(self, start: Pose2D) -> tuple[float, float, float]:
        """(forward, left, yaw change) from `start` to here, in `start`'s heading."""
        dx, dy = self.x - start.x, self.y - start.y
        c, s = math.cos(start.yaw), math.sin(start.yaw)
        return (c * dx + s * dy, -s * dx + c * dy, wrap(self.yaw - start.yaw))


class Results:
    """`<name> PASS|FAIL: <evidence>` on stdout and in <run_dir>/results.json, so thresholds and
    docs can quote what was measured."""

    def __init__(self, run_dir: Path, file_name: str = "results.json") -> None:
        self.path = run_dir / file_name

    def record(self, name: str, ok: bool, evidence: str) -> None:
        print(f"{name} {'PASS' if ok else 'FAIL'}: {evidence}", flush=True)
        data = json.loads(self.path.read_text()) if self.path.is_file() else {}
        data[name] = {"pass": ok, "evidence": evidence}
        self.path.write_text(json.dumps(data, indent=2, sort_keys=True) + "\n")


class SimTestCase(unittest.TestCase):
    """Base for tier-3 suites. Subclasses set RUN_DIR (the launch's run_dir)."""

    RUN_DIR: Path

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = Node(
            f"sim_test_{cls.__name__.lower()}",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        cls.results = Results(cls.RUN_DIR)
        cls.joints: dict[str, float] = {}
        cls.joint_msgs: list[JointState] = []
        cls.record_joint_msgs = False
        cls.odom: Odometry | None = None
        cls.gt: Odometry | None = None
        cls.gt_msgs: list[Odometry] = []
        cls.record_gt = False
        cls.clock_msgs: list[float] = []
        cls.record_clock = False
        cls.node.create_subscription(JointState, "/joint_states", cls._on_joints, 50)
        cls.node.create_subscription(Odometry, "/odom", cls._on_odom, 10)
        cls.node.create_subscription(Odometry, GT_ODOM_TOPIC, cls._on_gt, 50)
        cls.node.create_subscription(Clock, "/clock", cls._on_clock, 50)
        cls.tf = Buffer()
        cls.tf_listener = TransformListener(cls.tf, cls.node)
        cls.cmd_vel = cls.node.create_publisher(Twist, "/cmd_vel", 10)
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(cls.node)
        cls.spinner = threading.Thread(target=cls.executor.spin, daemon=True)
        cls.spinner.start()
        cls.active = cls._wait_for_controllers()

    @classmethod
    def tearDownClass(cls) -> None:
        cls.cmd_vel.publish(Twist())
        cls.executor.shutdown()
        cls.node.destroy_node()
        rclpy.shutdown()

    def setUp(self) -> None:
        missing = [
            c for c in spec.SPAWNED_CONTROLLERS if self.active.get(c, ("", ""))[1] != "active"
        ]
        if missing:
            self.fail(f"controllers not active after startup: {missing}; state {self.active}")

    # subscriptions ---------------------------------------------------------------------------

    @classmethod
    def _on_joints(cls, msg: JointState) -> None:
        cls.joints.update(zip(msg.name, msg.position, strict=True))
        if cls.record_joint_msgs:
            cls.joint_msgs.append(msg)

    @classmethod
    def _on_odom(cls, msg: Odometry) -> None:
        cls.odom = msg

    @classmethod
    def _on_gt(cls, msg: Odometry) -> None:
        cls.gt = msg
        if cls.record_gt:
            cls.gt_msgs.append(msg)

    @classmethod
    def _on_clock(cls, msg: Clock) -> None:
        if cls.record_clock:
            cls.clock_msgs.append(msg.clock.sec + msg.clock.nanosec * 1e-9)

    # ROS plumbing ----------------------------------------------------------------------------

    @staticmethod
    def _wait_future(future, wall_timeout: float):
        end = time.monotonic() + wall_timeout
        while not future.done() and time.monotonic() < end:
            time.sleep(POLL_S)
        return future.result() if future.done() else None

    @classmethod
    def _call(cls, srv_type, name: str, request):
        client = cls.node.create_client(srv_type, name)
        try:
            if not client.wait_for_service(timeout_sec=CALL_TIMEOUT_S):
                return None
            return cls._wait_future(client.call_async(request), CALL_TIMEOUT_S)
        finally:
            cls.node.destroy_client(client)

    @classmethod
    def controllers(cls) -> dict[str, tuple[str, str]]:
        res = cls._call(
            ListControllers,
            f"/{spec.CONTROLLER_MANAGER}/list_controllers",
            ListControllers.Request(),
        )
        return {} if res is None else {c.name: (c.type, c.state) for c in res.controller}

    @classmethod
    def _wait_for_controllers(cls) -> dict[str, tuple[str, str]]:
        deadline = time.monotonic() + STARTUP_TIMEOUT_S
        state: dict[str, tuple[str, str]] = {}
        while time.monotonic() < deadline:
            state = cls.controllers()
            if all(state.get(c, ("", ""))[1] == "active" for c in spec.SPAWNED_CONTROLLERS):
                # Ground truth and /odom must both be flowing before anything compares them.
                end = time.monotonic() + CALL_TIMEOUT_S
                while (cls.gt is None or cls.odom is None) and time.monotonic() < end:
                    time.sleep(0.1)
                return state
            time.sleep(1.0)
        return state

    def now(self) -> float:
        return self.node.get_clock().now().nanoseconds * 1e-9

    def spin_for(self, sim_seconds: float, each: Callable[[], None] | None = None) -> None:
        end = self.now() + sim_seconds
        wall_end = time.monotonic() + WALL_GUARD_S + WALL_PER_SIM_S * sim_seconds
        while self.now() < end:
            if time.monotonic() > wall_end:
                self.fail(f"/clock stalled: {sim_seconds} s of sim time did not pass")
            if each:
                each()
            time.sleep(POLL_S)

    def spin_until(self, done: Callable[[], bool], sim_timeout: float) -> bool:
        end = self.now() + sim_timeout
        wall_end = time.monotonic() + WALL_GUARD_S + WALL_PER_SIM_S * sim_timeout
        while self.now() < end and time.monotonic() < wall_end:
            if done():
                return True
            time.sleep(POLL_S)
        return done()

    # robot actions ---------------------------------------------------------------------------

    def gt_pose(self) -> Pose2D:
        self.assertIsNotNone(self.gt, f"no {GT_ODOM_TOPIC}")
        return Pose2D.of(self.gt)

    def odom_pose(self) -> Pose2D:
        self.assertIsNotNone(self.odom, "no /odom")
        return Pose2D.of(self.odom)

    def drive(self, vx: float, vy: float, wz: float, seconds: float, settle: float = 1.5) -> None:
        """Publish a constant /cmd_vel for `seconds` (sim), then zero for `settle`."""
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = vx, vy, wz
        self.spin_for(seconds, lambda: self.cmd_vel.publish(msg))
        self.spin_for(settle, lambda: self.cmd_vel.publish(Twist()))

    def trajectory(self, controller: str, targets: dict[str, float], seconds: float):
        """One-point FollowJointTrajectory goal; returns the action result (error_code 0 = ok)."""
        client = ActionClient(
            self.node, FollowJointTrajectory, f"/{controller}/follow_joint_trajectory"
        )
        try:
            self.assertTrue(
                client.wait_for_server(timeout_sec=CALL_TIMEOUT_S), f"{controller} action server"
            )
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = list(targets)
            sec = int(seconds)
            goal.trajectory.points = [
                JointTrajectoryPoint(
                    positions=list(targets.values()),
                    time_from_start=Duration(sec=sec, nanosec=int((seconds - sec) * 1e9)),
                )
            ]
            handle = self._wait_future(client.send_goal_async(goal), CALL_TIMEOUT_S)
            self.assertTrue(handle is not None and handle.accepted, f"{controller} goal rejected")
            result = self._wait_future(
                handle.get_result_async(), CALL_TIMEOUT_S + WALL_PER_SIM_S * seconds
            )
            self.assertIsNotNone(result, f"{controller} goal did not finish")
            return result.result
        finally:
            client.destroy()

    def joint_errors(self, targets: dict[str, float]) -> dict[str, float]:
        return {j: abs(self.joints.get(j, math.inf) - t) for j, t in targets.items()}


def fmt(values: dict[str, float], digits: int = 4) -> str:
    return "{" + ", ".join(f"{k}: {v:.{digits}f}" for k, v in values.items()) + "}"
