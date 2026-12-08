"""Phase 4 gate (ADR-0001): can Isaac's in-process Controller Manager run the SG2's controllers?

Runs bringup.launch.py world:=empty headless, waits for all six controllers to be active, then
checks G1-G7 (implementation plan, Phase 4). Each check prints `G<n> PASS|FAIL: <evidence>` and
writes it to <run_dir>/gate_results.json, so the ADR quotes what was measured. Checks are
independent test methods: one failing does not hide the others' evidence.

Ground truth for G5 is the base pose sim_app.py reads from PhysX into sim_status.json; Phase 5
replaces it with /isaac/ground_truth/odom.

Needs Isaac Sim 6.2.0 and a GPU: label `simulator`, run with ./scripts/dev.sh test-sim.
"""

from __future__ import annotations

import json
import math
import os
import tempfile
import time
import unittest
from pathlib import Path

import launch_testing
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, ListHardwareInterfaces
from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

from ffw_isaac_bringup import controllers, gains, robot_spec as spec

PACKAGE = "ffw_isaac_bringup"
RUN_DIR = Path(tempfile.mkdtemp(prefix="aiw_gate_"))
STATUS = RUN_DIR / "sim_status.json"
RESULTS = RUN_DIR / "gate_results.json"

# Wall seconds for Isaac to start, (re)import the robot if stale, and the spawners to finish.
# Measured: ~35 s with a cached USD; an import adds ~21 s.
STARTUP_TIMEOUT_S = 240.0
CALL_TIMEOUT_S = 15.0

G1_LIBRARY_SCAN_WAIT_S = 6.0  # sim seconds: three of sim_app.py's library scans
G1_EXPECTED_LIBRARIES = (
    "libjoint_state_broadcaster",
    "libjoint_trajectory_controller",
    "libffw_swerve_drive_controller",
)

# Plan Phase 4 pass criteria.
G5_SPEED_MPS = 0.3
G5_DURATION_S = 3.0  # sim seconds
G5_MIN_DISTANCE_M = 0.6
G6_MAX_ERROR_RAD = 0.02
G6_TARGET = {
    "arm_l_joint1": 0.3,
    "arm_l_joint2": 0.4,
    "arm_l_joint3": 0.2,
    "arm_l_joint4": -0.6,
    "arm_l_joint5": 0.2,
    "arm_l_joint6": 0.3,
    "arm_l_joint7": 0.2,
}
G6_MOVE_S = 3
G6_SETTLE_S = 2.0  # sim seconds after the goal succeeds
G7_LEADER = "gripper_l_joint1"
G7_TARGET_RAD = 0.8
G7_MOVE_S = 1
G7_FOLLOW_S = 2.0  # sim seconds for the followers to reach their targets
G7_MAX_ERROR_RAD = 0.05


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory(PACKAGE)
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "bringup.launch.py")),
        launch_arguments={
            "world": "empty",
            "headless": "true",
            "rviz": "false",
            "run_dir": str(RUN_DIR),
        }.items(),
    )
    return LaunchDescription([bringup, launch_testing.actions.ReadyToTest()])


def _record(gate: str, ok: bool, evidence: str) -> None:
    line = f"{gate} {'PASS' if ok else 'FAIL'}: {evidence}"
    print(line, flush=True)
    results = json.loads(RESULTS.read_text()) if RESULTS.is_file() else {}
    results[gate] = {"pass": ok, "evidence": evidence}
    RESULTS.write_text(json.dumps(results, indent=2, sort_keys=True) + "\n")


class TestControlGate(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = Node("control_gate", parameter_overrides=[Parameter("use_sim_time", value=True)])
        cls.joints: dict[str, float] = {}
        cls.odom: list[Odometry] = []
        cls.node.create_subscription(
            JointState,
            "/joint_states",
            lambda m: cls.joints.update(zip(m.name, m.position, strict=True)),
            10,
        )
        cls.node.create_subscription(Odometry, "/odom", cls.odom.append, 10)
        cls.tf = Buffer()
        cls.tf_listener = TransformListener(cls.tf, cls.node)
        cls.cmd_vel = cls.node.create_publisher(Twist, "/cmd_vel", 10)
        cls.share = Path(get_package_share_directory(PACKAGE))
        cls.active = cls._wait_for_controllers()

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()
        rclpy.shutdown()

    # helpers ------------------------------------------------------------------------------

    @classmethod
    def _call(cls, srv_type, name: str, request):
        client = cls.node.create_client(srv_type, name)
        try:
            if not client.wait_for_service(timeout_sec=CALL_TIMEOUT_S):
                return None
            future = client.call_async(request)
            rclpy.spin_until_future_complete(cls.node, future, timeout_sec=CALL_TIMEOUT_S)
            return future.result()
        finally:
            cls.node.destroy_client(client)

    @classmethod
    def _controllers(cls) -> dict[str, tuple[str, str]]:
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
            state = cls._controllers()
            if all(state.get(c, ("", ""))[1] == "active" for c in spec.SPAWNED_CONTROLLERS):
                return state
            rclpy.spin_once(cls.node, timeout_sec=1.0)
        return state

    def _now(self) -> float:
        return self.node.get_clock().now().nanoseconds * 1e-9

    def _spin_for(self, sim_seconds: float, each=None) -> None:
        end = self._now() + sim_seconds
        wall_end = time.monotonic() + 30.0 + 10.0 * sim_seconds  # guards a stalled clock
        while self._now() < end and time.monotonic() < wall_end:
            if each:
                each()
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def _status(self) -> dict:
        return json.loads(STATUS.read_text())

    def _params(self, node: str, names: list[str]) -> list:
        res = self._call(
            GetParameters, f"/{node}/get_parameters", GetParameters.Request(names=names)
        )
        self.assertIsNotNone(res, f"/{node}/get_parameters did not answer")
        return [rclpy.parameter.parameter_value_to_python(v) for v in res.values]

    def _trajectory(self, targets: dict[str, float], seconds: int):
        client = ActionClient(
            self.node, FollowJointTrajectory, "/arm_l_controller/follow_joint_trajectory"
        )
        self.assertTrue(client.wait_for_server(timeout_sec=CALL_TIMEOUT_S), "arm_l action server")
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(targets)
        goal.trajectory.points = [
            JointTrajectoryPoint(
                positions=list(targets.values()), time_from_start=Duration(sec=seconds)
            )
        ]
        sent = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, sent, timeout_sec=CALL_TIMEOUT_S)
        handle = sent.result()
        self.assertTrue(handle is not None and handle.accepted, "goal rejected")
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(
            self.node, result, timeout_sec=CALL_TIMEOUT_S + 10 * seconds
        )
        client.destroy()
        return result.result().result

    # the gate -----------------------------------------------------------------------------

    def test_g1_manager_up_with_system_jazzy_and_overlay(self) -> None:
        res = self._call(
            ListHardwareInterfaces,
            f"/{spec.CONTROLLER_MANAGER}/list_hardware_interfaces",
            ListHardwareInterfaces.Request(),
        )
        # sim_app.py rescans its mapped libraries every LIBRARIES_PERIOD_S (2 s sim); wait for a
        # scan taken after the spawners loaded the controllers.
        end = self._now() + G1_LIBRARY_SCAN_WAIT_S
        controller_libs: list[str] = []
        while True:
            controller_libs = [
                lib
                for lib in self._status().get("libraries", [])
                if any(k in Path(lib).name for k in ("controller", "broadcaster"))
            ]
            loaded = " ".join(controller_libs)
            if all(k in loaded for k in G1_EXPECTED_LIBRARIES) or self._now() >= end:
                break
            self._spin_for(0.2)
        # Isaac's bundled ROS (isaacsim.ros2.core/jazzy) ships its own controller builds; the
        # sim app puts it behind the sourced prefixes so none of them should be loaded.
        from_isaac = [lib for lib in controller_libs if "/isaacsim.ros2.core/" in lib]
        missing = [k for k in G1_EXPECTED_LIBRARIES if k not in " ".join(controller_libs)]
        ok = res is not None and not missing and not from_isaac
        _record(
            "G1",
            ok,
            f"list_hardware_interfaces answered: {res is not None}; controller libraries: "
            f"{controller_libs}; not loaded: {missing or 'none'}; "
            f"from Isaac's bundled ROS: {from_isaac or 'none'}",
        )
        self.assertTrue(ok)

    def test_g2_interfaces(self) -> None:
        res = self._call(
            ListHardwareInterfaces,
            f"/{spec.CONTROLLER_MANAGER}/list_hardware_interfaces",
            ListHardwareInterfaces.Request(),
        )
        self.assertIsNotNone(res, "list_hardware_interfaces did not answer")
        table = gains.resolve(gains.load(self.share / "config" / "isaac" / "drive_gains.yaml"))
        claimed = {}
        offered: dict[str, set[str]] = {}
        for i in res.command_interfaces:
            joint, kind = i.name.rsplit("/", 1)
            offered.setdefault(joint, set()).add(kind)
            if i.is_claimed:
                claimed.setdefault(joint, []).append(kind)
        followers = [m.follower for m in spec.MIMIC_JOINTS]
        problems = [f"{f} offers {sorted(offered[f])}" for f in followers if f in offered]
        for joint in spec.CONTROLLABLE_JOINTS:
            want = table[joint].interface
            if claimed.get(joint) != [want]:
                problems.append(f"{joint} claimed {claimed.get(joint)}, gains say {want}")
        states = {i.name.rsplit("/", 1)[0] for i in res.state_interfaces}
        problems += [f"{f} has no state interfaces" for f in followers if f not in states]
        ok = not problems
        kinds = sorted({(k[0] if k else None) for k in claimed.values()} - {None})
        _record(
            "G2",
            ok,
            f"{len(claimed)} joints claimed one interface each ({kinds}); followers state-only: "
            f"{all(f not in offered for f in followers)}; problems: {problems or 'none'}",
        )
        self.assertTrue(ok, problems)

    def test_g3_upstream_yaml_applied(self) -> None:
        merged = controllers.merge(
            controllers.upstream_path(), self.share / "config" / "controllers_isaac.yaml"
        )
        want_rate = controllers.controller_manager_params(merged)["update_rate"]
        want_radius = controllers.controller_params(merged, spec.SWERVE_CONTROLLER)["wheel_radius"]
        (rate,) = self._params(spec.CONTROLLER_MANAGER, ["update_rate"])
        (radius,) = self._params(spec.SWERVE_CONTROLLER, ["wheel_radius"])
        ok = rate == want_rate == 100 and radius == want_radius == 0.0865
        _record(
            "G3",
            ok,
            f"update_rate {rate} (YAML {want_rate}); wheel_radius {radius} (YAML {want_radius})",
        )
        self.assertTrue(ok)

    def test_g4_third_party_plugin_active(self) -> None:
        state = self._controllers()
        swerve = state.get(spec.SWERVE_CONTROLLER)
        ok = swerve == ("ffw_swerve_drive_controller/SwerveDriveController", "active")
        everything = {name: s for name, (_t, s) in sorted(state.items())}
        _record("G4", ok, f"{spec.SWERVE_CONTROLLER}: {swerve}; all: {everything}")
        self.assertTrue(ok)

    def test_g5_base_drives(self) -> None:
        self.odom.clear()
        start = self._status()["base_pose"]
        msg = Twist()
        msg.linear.x = G5_SPEED_MPS
        self._spin_for(G5_DURATION_S, lambda: self.cmd_vel.publish(msg))
        self._spin_for(1.0, lambda: self.cmd_vel.publish(Twist()))
        end = self._status()["base_pose"]
        dx, dy = end[0] - start[0], end[1] - start[1]
        tf_ok = self.tf.can_transform("odom", spec.BASE_LINK, rclpy.time.Time())
        odom_x = self.odom[-1].pose.pose.position.x if self.odom else None
        ok = dx > G5_MIN_DISTANCE_M and bool(self.odom) and tf_ok
        _record(
            "G5",
            ok,
            f"ground truth dx {dx:.3f} m, dy {dy:.3f} m (need dx > {G5_MIN_DISTANCE_M}); "
            f"/odom messages {len(self.odom)}, last x {odom_x}; TF odom->base_link {tf_ok}",
        )
        self.assertTrue(ok)

    def test_g6_arm_tracks(self) -> None:
        result = self._trajectory(G6_TARGET, G6_MOVE_S)
        self._spin_for(G6_SETTLE_S)
        errors = {j: abs(self.joints[j] - t) for j, t in G6_TARGET.items()}
        worst = max(errors, key=errors.get)
        ok = result.error_code == 0 and errors[worst] < G6_MAX_ERROR_RAD
        _record(
            "G6",
            ok,
            f"error_code {result.error_code}; worst {worst} {errors[worst]:.4f} rad "
            f"(need < {G6_MAX_ERROR_RAD}); all {{{', '.join(f'{j}: {e:.4f}' for j, e in errors.items())}}}",
        )
        self.assertTrue(ok)

    def test_g7_gripper_mimic(self) -> None:
        result = self._trajectory({G7_LEADER: G7_TARGET_RAD}, G7_MOVE_S)
        followers = {
            m.follower: m.multiplier * G7_TARGET_RAD
            for m in spec.MIMIC_JOINTS
            if m.leader == G7_LEADER
        }
        errors: dict[str, float] = {}

        def measure() -> None:
            errors.update({f: abs(self.joints.get(f, math.inf) - t) for f, t in followers.items()})

        end = self._now() + G7_FOLLOW_S
        while self._now() < end:
            self._spin_for(0.1)
            measure()
            if max(errors.values()) < G7_MAX_ERROR_RAD:
                break
        ok = result.error_code == 0 and max(errors.values()) < G7_MAX_ERROR_RAD
        _record(
            "G7",
            ok,
            f"{G7_LEADER} {self.joints.get(G7_LEADER, math.nan):.4f} (target {G7_TARGET_RAD}); "
            f"followers {{{', '.join(f'{f}: {self.joints.get(f, math.nan):.4f}' for f in followers)}}} "
            f"(need within {G7_MAX_ERROR_RAD} in {G7_FOLLOW_S} s)",
        )
        self.assertTrue(ok)

    def test_g0_all_controllers_active(self) -> None:
        """Runs first (sorted): the precondition every check depends on."""
        ok = all(self.active.get(c, ("", ""))[1] == "active" for c in spec.SPAWNED_CONTROLLERS)
        _record("setup", ok, f"controllers after startup: {self.active} (results in {RESULTS})")
        self.assertTrue(ok)
