"""Phase 4 gate (ADR-0001): can Isaac's in-process Controller Manager run the SG2's controllers?

Runs bringup.launch.py world:=empty headless, waits for all six controllers to be active, then
checks G1-G7 (implementation plan, Phase 4). Each check prints `G<n> PASS|FAIL: <evidence>` and
writes it to <run_dir>/gate_results.json, so the ADR quotes what was measured. Checks are
independent test methods: one failing does not hide the others' evidence.

Ground truth for G5 is /isaac/ground_truth/odom (the `gt_odom` graph). Plumbing shared with the
Phase 5 suites is in sim_harness.py.

Needs Isaac Sim 6.2.0 and a GPU: label `simulator`, run with ./scripts/dev.sh test-sim.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import pytest
import rclpy
from controller_manager_msgs.srv import ListHardwareInterfaces
from rcl_interfaces.srv import GetParameters

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sim_harness as h  # noqa: E402

from ffw_isaac_bringup import controllers, gains, robot_spec as spec  # noqa: E402

RUN_DIR = h.new_run_dir("gate")
STATUS = RUN_DIR / "sim_status.json"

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
    return h.bringup_description(RUN_DIR)


class TestControlGate(h.SimTestCase):
    RUN_DIR = RUN_DIR

    @classmethod
    def setUpClass(cls) -> None:
        super().setUpClass()
        cls.results = h.Results(RUN_DIR, "gate_results.json")
        cls.share = Path(h.get_package_share_directory(h.PACKAGE))

    def setUp(self) -> None:
        pass  # test_g0 reports the startup state; the other checks gather their own evidence

    def _record(self, gate: str, ok: bool, evidence: str) -> None:
        self.results.record(gate, ok, evidence)

    def _status(self) -> dict:
        return json.loads(STATUS.read_text())

    def _params(self, node: str, names: list[str]) -> list:
        res = self._call(
            GetParameters, f"/{node}/get_parameters", GetParameters.Request(names=names)
        )
        self.assertIsNotNone(res, f"/{node}/get_parameters did not answer")
        return [rclpy.parameter.parameter_value_to_python(v) for v in res.values]

    # the gate -----------------------------------------------------------------------------

    def test_g1_manager_up_with_system_jazzy_and_overlay(self) -> None:
        res = self._call(
            ListHardwareInterfaces,
            f"/{spec.CONTROLLER_MANAGER}/list_hardware_interfaces",
            ListHardwareInterfaces.Request(),
        )
        # sim_app.py rescans its mapped libraries every LIBRARIES_PERIOD_S (2 s sim); wait for a
        # scan taken after the spawners loaded the controllers.
        end = self.now() + G1_LIBRARY_SCAN_WAIT_S
        controller_libs: list[str] = []
        while True:
            controller_libs = [
                lib
                for lib in self._status().get("libraries", [])
                if any(k in Path(lib).name for k in ("controller", "broadcaster"))
            ]
            loaded = " ".join(controller_libs)
            if all(k in loaded for k in G1_EXPECTED_LIBRARIES) or self.now() >= end:
                break
            self.spin_for(0.2)
        # Isaac's bundled ROS (isaacsim.ros2.core/jazzy) ships its own controller builds; the
        # sim app puts it behind the sourced prefixes so none of them should be loaded.
        from_isaac = [lib for lib in controller_libs if "/isaacsim.ros2.core/" in lib]
        missing = [k for k in G1_EXPECTED_LIBRARIES if k not in " ".join(controller_libs)]
        ok = res is not None and not missing and not from_isaac
        self._record(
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
        self._record(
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
        self._record(
            "G3",
            ok,
            f"update_rate {rate} (YAML {want_rate}); wheel_radius {radius} (YAML {want_radius})",
        )
        self.assertTrue(ok)

    def test_g4_third_party_plugin_active(self) -> None:
        state = self.controllers()
        swerve = state.get(spec.SWERVE_CONTROLLER)
        ok = swerve == ("ffw_swerve_drive_controller/SwerveDriveController", "active")
        everything = {name: s for name, (_t, s) in sorted(state.items())}
        self._record("G4", ok, f"{spec.SWERVE_CONTROLLER}: {swerve}; all: {everything}")
        self.assertTrue(ok)

    def test_g5_base_drives(self) -> None:
        start = self.gt_pose()
        odom_before = self.odom.header.stamp if self.odom else None
        self.drive(G5_SPEED_MPS, 0.0, 0.0, G5_DURATION_S, settle=1.0)
        dx, dy, _ = self.gt_pose().delta_in(start)
        tf_ok = self.tf.can_transform("odom", spec.BASE_LINK, rclpy.time.Time())
        odom_fresh = self.odom is not None and self.odom.header.stamp != odom_before
        odom_x = self.odom.pose.pose.position.x if self.odom else None
        ok = dx > G5_MIN_DISTANCE_M and odom_fresh and tf_ok
        self._record(
            "G5",
            ok,
            f"ground truth dx {dx:.3f} m, dy {dy:.3f} m (need dx > {G5_MIN_DISTANCE_M}); "
            f"/odom updating {odom_fresh}, last x {odom_x}; TF odom->base_link {tf_ok}",
        )
        self.assertTrue(ok)

    def test_g6_arm_tracks(self) -> None:
        result = self.trajectory("arm_l_controller", G6_TARGET, G6_MOVE_S)
        self.spin_for(G6_SETTLE_S)
        errors = {j: abs(self.joints[j] - t) for j, t in G6_TARGET.items()}
        worst = max(errors, key=errors.get)
        ok = result.error_code == 0 and errors[worst] < G6_MAX_ERROR_RAD
        self._record(
            "G6",
            ok,
            f"error_code {result.error_code}; worst {worst} {errors[worst]:.4f} rad "
            f"(need < {G6_MAX_ERROR_RAD}); all {{{', '.join(f'{j}: {e:.4f}' for j, e in errors.items())}}}",
        )
        self.assertTrue(ok)

    def test_g7_gripper_mimic(self) -> None:
        result = self.trajectory("arm_l_controller", {G7_LEADER: G7_TARGET_RAD}, G7_MOVE_S)
        followers = {
            m.follower: m.multiplier * G7_TARGET_RAD
            for m in spec.MIMIC_JOINTS
            if m.leader == G7_LEADER
        }
        errors: dict[str, float] = {}

        def measure() -> None:
            errors.update({f: abs(self.joints.get(f, math.inf) - t) for f, t in followers.items()})

        end = self.now() + G7_FOLLOW_S
        while self.now() < end:
            self.spin_for(0.1)
            measure()
            if max(errors.values()) < G7_MAX_ERROR_RAD:
                break
        ok = result.error_code == 0 and max(errors.values()) < G7_MAX_ERROR_RAD
        self._record(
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
        self._record(
            "setup",
            ok,
            f"controllers after startup: {self.active} (results in {self.results.path})",
        )
        self.assertTrue(ok)
