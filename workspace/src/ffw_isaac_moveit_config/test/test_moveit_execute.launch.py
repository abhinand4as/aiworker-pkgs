"""MoveIt plans and Isaac executes: the Phase 8 criteria, end to end.

Runs ffw_isaac_bringup's bringup.launch.py in test_arena at the `table` spawn (the moveit_sim.launch.py
default), headless, plus move_group.launch.py on /clock. Through the MoveGroup action, as RViz's
"Plan & Execute" would:

1. arm_l to `ready`: succeeds; final error < 0.02 rad on every joint (plan criterion).
2. gripper_l to `close`, then `open`: both succeed; joint1 within 0.02 rad; the mimic followers
   track it (within 0.05 rad, the Phase 4 G7 bound).
3. both_arms to `ready`: one trajectory split across arm_l_controller and arm_r_controller.

Errors are read after SETTLE_S of sim time. Needs Isaac Sim 6.2.0 and a GPU: label `simulator`,
run with ./scripts/dev.sh test-sim.
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

sys.path.insert(0, str(Path(__file__).resolve().parent))
import moveit_harness as mh  # noqa: E402

BRINGUP_SRC = Path(
    os.environ.get(
        "FFW_ISAAC_BRINGUP_SRC", Path(__file__).resolve().parents[2] / "ffw_isaac_bringup"
    )
)
sys.path.insert(0, str(BRINGUP_SRC / "test"))
import sim_harness as h  # noqa: E402

from ffw_isaac_bringup import robot_spec as spec  # noqa: E402

RUN_DIR = h.new_run_dir("moveit_execute")

SETTLE_S = 1.0  # sim
MAX_ERROR_RAD = 0.02  # plan criterion
MAX_MIMIC_ERROR_RAD = 0.05  # Phase 4 G7 / test_gripper_mimic bound
MOVE_GROUP_TIMEOUT_S = 60.0  # wall, after the controllers are active: move_group load


@pytest.mark.launch_test
def generate_test_description():
    bringup = h.bringup_description(RUN_DIR, world="test_arena", spawn="table")
    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("ffw_isaac_moveit_config"),
                "launch",
                "move_group.launch.py",
            )
        ),
        launch_arguments={"use_sim_time": "true"}.items(),
    )
    entities = list(bringup.entities)
    # ReadyToTest stays last.
    return LaunchDescription([*entities[:-1], move_group, entities[-1]])


class TestMoveItExecute(h.SimTestCase):
    RUN_DIR = RUN_DIR

    @classmethod
    def setUpClass(cls) -> None:
        super().setUpClass()
        cls.moveit = mh.MoveGroupClient(cls.node)
        cls.moveit_ready = cls.moveit.wait_for_server(MOVE_GROUP_TIMEOUT_S)

    @classmethod
    def tearDownClass(cls) -> None:
        cls.moveit.destroy()
        super().tearDownClass()

    def _move(self, name: str, group: str, state: str, extra: dict[str, float] | None = None):
        """Move `group` to `state`; check success and tracking. `extra`: more joint targets to
        check (with MAX_MIMIC_ERROR_RAD)."""
        self.assertTrue(self.moveit_ready, f"{mh.MOVE_ACTION} not up")
        targets = mh.named_target(group, state)
        t0 = self.now()
        code, wall = self.moveit.move(group, targets)
        sim = self.now() - t0
        self.spin_for(SETTLE_S)
        errors = self.joint_errors(targets)
        worst = max(errors, key=errors.get)
        ok = code == mh.SUCCESS and errors[worst] < MAX_ERROR_RAD
        evidence = (
            f"{mh.error_name(code)} in {sim:.1f} s sim ({wall:.1f} s wall); worst {worst} "
            f"{errors[worst]:.4f} rad (need < {MAX_ERROR_RAD})"
        )
        if extra:
            extra_errors = self.joint_errors(extra)
            worst_extra = max(extra_errors, key=extra_errors.get)
            ok = ok and extra_errors[worst_extra] < MAX_MIMIC_ERROR_RAD
            evidence += (
                f"; followers worst {worst_extra} {extra_errors[worst_extra]:.4f} rad "
                f"(need < {MAX_MIMIC_ERROR_RAD})"
            )
        self.results.record(name, ok, evidence)
        self.assertTrue(ok, evidence)

    @staticmethod
    def _followers(leader: str, value: float) -> dict[str, float]:
        return {m.follower: m.multiplier * value for m in spec.MIMIC_JOINTS if m.leader == leader}

    # unittest runs methods in name order; each starts where the previous one left the robot.

    def test_1_arm_l_to_ready(self) -> None:
        self._move("arm_l_ready", "arm_l", "ready")

    def test_2_gripper_l_close_then_open(self) -> None:
        leader = spec.GRIPPER_JOINTS[0]
        for state in ("close", "open"):
            value = mh.named_target("gripper_l", state)[leader]
            self._move(f"gripper_l_{state}", "gripper_l", state, self._followers(leader, value))

    def test_3_both_arms_to_ready(self) -> None:
        self._move("both_arms_ready", "both_arms", "ready")
