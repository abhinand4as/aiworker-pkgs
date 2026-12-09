"""The MoveIt configuration still fits the robot upstream describes and the controllers we spawn.

Architecture 11, MoveIt contract: SRDF group joints and collision-pair links exist in the URDF;
MoveIt's controller joints are the merged controller YAML's. Plus what would otherwise surface as a
failed plan in RViz: named states inside the joint limits and free of self-collision, every planned
joint covered by one controller and by velocity/acceleration limits, IK only on chain groups.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

from ffw_isaac_bringup import controllers, robot_spec as spec
from ffw_isaac_moveit_config import launching, srdf

GROUPS = {
    "arm_l": spec.ARM_L_JOINTS,
    "arm_r": spec.ARM_R_JOINTS,
    "both_arms": (*spec.ARM_L_JOINTS, *spec.ARM_R_JOINTS),
    "gripper_l": (spec.GRIPPER_JOINTS[0],),
    "gripper_r": (spec.GRIPPER_JOINTS[1],),
    "arm_l_lift": (*spec.LIFT_JOINTS, *spec.ARM_L_JOINTS),
    "arm_r_lift": (*spec.LIFT_JOINTS, *spec.ARM_R_JOINTS),
    "head": spec.HEAD_JOINTS,
    "lift": spec.LIFT_JOINTS,
}
NAMED_STATES = {
    "arm_l": ("home", "ready"),
    "arm_r": ("home", "ready"),
    "both_arms": ("home", "ready"),
    "gripper_l": ("open", "close"),
    "gripper_r": ("open", "close"),
    "head": ("home",),
    "lift": ("home",),
}
END_EFFECTORS = {
    "eef_l": ("end_effector_l_link", "gripper_l", "arm_l"),
    "eef_r": ("end_effector_r_link", "gripper_r", "arm_r"),
}


def _limits(urdf: str) -> dict[str, tuple[float, float, float]]:
    """Joint -> (lower, upper, velocity) for limited joints."""
    out = {}
    for j in ET.fromstring(urdf).findall("joint"):
        limit = j.find("limit")
        if limit is not None and j.get("type") in ("revolute", "prismatic"):
            out[j.get("name")] = (
                float(limit.get("lower")),
                float(limit.get("upper")),
                float(limit.get("velocity")),
            )
    return out


def _config(pkg_src: Path, name: str) -> dict:
    return yaml.safe_load((pkg_src / "config" / name).read_text(encoding="utf-8"))


# Groups, states, end effectors ---------------------------------------------------------------


def test_robot_name_matches_urdf(sem: srdf.Srdf, urdf: str) -> None:
    assert sem.robot == ET.fromstring(urdf).get("name")


def test_no_virtual_joint(sem: srdf.Srdf) -> None:
    # Planning frame base_link; Nav2 moves the base (architecture 7.3).
    assert sem.virtual_joints == ()


def test_groups_and_their_active_joints(sem: srdf.Srdf, urdf: str) -> None:
    assert set(sem.groups) == set(GROUPS)
    for name, want in GROUPS.items():
        assert srdf.active_joints(sem, urdf, name) == list(want), name


def test_gripper_groups_carry_their_mimic_followers(sem: srdf.Srdf, urdf: str) -> None:
    for side, leader in (("l", spec.GRIPPER_JOINTS[0]), ("r", spec.GRIPPER_JOINTS[1])):
        followers = {m.follower for m in spec.MIMIC_JOINTS if m.leader == leader}
        assert set(srdf.group_joints(sem, urdf, f"gripper_{side}")) == {leader, *followers}


def test_named_states(sem: srdf.Srdf, urdf: str) -> None:
    limits = _limits(urdf)
    want = {(g, s) for g, states in NAMED_STATES.items() for s in states}
    assert set(sem.states) == want
    for (group, name), values in sem.states.items():
        assert list(values) == srdf.active_joints(sem, urdf, group), (group, name)
        for joint, value in values.items():
            lower, upper, _ = limits[joint]
            assert lower <= value <= upper, f"{group}/{name}: {joint}={value} outside limits"


def test_both_arms_states_are_the_single_arm_states(sem: srdf.Srdf) -> None:
    for name in NAMED_STATES["both_arms"]:
        assert sem.states[("both_arms", name)] == {
            **sem.states[("arm_l", name)],
            **sem.states[("arm_r", name)],
        }


def test_home_is_the_urdf_zero(sem: srdf.Srdf) -> None:
    # Isaac spawns every joint at 0 (spawn.yaml), so `home` is where every run starts.
    for (_, name), values in sem.states.items():
        if name == "home":
            assert all(v == 0.0 for v in values.values())


def test_end_effectors(sem: srdf.Srdf, urdf: str) -> None:
    assert sem.end_effectors == END_EFFECTORS
    links = srdf.urdf_links(urdf)
    for parent_link, _, _ in sem.end_effectors.values():
        assert parent_link in links


def test_passive_joints_are_the_swerve_base(sem: srdf.Srdf) -> None:
    assert set(sem.passive_joints) == {*spec.STEER_JOINTS, *spec.WHEEL_JOINTS}


# Collision matrix ------------------------------------------------------------------------------


def test_disabled_pairs_name_collision_links(sem: srdf.Srdf, urdf: str) -> None:
    colliding = srdf.collision_links(urdf)
    unknown = {p for p in sem.disabled if not set(p) <= colliding}
    assert not unknown, f"links missing or without collision geometry: {sorted(unknown)}"
    assert set(sem.disabled.values()) <= set(srdf.REASONS)


def test_rule_pairs_are_disabled(sem: srdf.Srdf, urdf: str) -> None:
    """Adjacent and gripper-linkage pairs need no sampling: a URDF change shows up here first."""
    rules = srdf.rule_pairs(urdf)
    missing = {p: r for p, r in rules.items() if sem.disabled.get(p) != r}
    assert not missing, f"run tools/update_collision_matrix.py; missing or wrong reason: {missing}"
    extra_rule = {
        p: r
        for p, r in sem.disabled.items()
        if r in (srdf.ADJACENT, srdf.GRIPPER) and p not in rules
    }
    assert not extra_rule, f"no longer adjacent / in a gripper: {extra_rule}"


def test_generated_block_is_untouched(srdf_text: str, sem: srdf.Srdf) -> None:
    # Hand edits inside the block would be lost on the next run of the tool.
    assert srdf.with_disabled(srdf_text, sem.disabled) == srdf_text


def test_named_states_are_free_of_self_collision(
    pkg_src: Path, sem: srdf.Srdf, urdf: str, tmp_path: Path
) -> None:
    from moveit.core.collision_detection import CollisionRequest, CollisionResult
    from moveit.core.planning_scene import PlanningScene
    from moveit.core.robot_model import RobotModel

    urdf_path = tmp_path / "robot.urdf"
    urdf_path.write_text(urdf, encoding="utf-8")
    scene = PlanningScene(RobotModel(str(urdf_path), str(pkg_src / "config" / "ffw_sg2.srdf")))
    state = scene.current_state
    colliding = []
    for (group, name), values in sem.states.items():
        state.set_to_default_values()
        state.set_joint_group_positions(group, list(values.values()))
        state.update()
        result = CollisionResult()
        scene.check_self_collision(CollisionRequest(), result, state)
        if result.collision:
            colliding.append(f"{group}/{name}")
    assert not colliding, f"named states in self-collision: {colliding}"


# Controllers, limits, kinematics -----------------------------------------------------------------


@pytest.fixture(scope="module")
def merged_controllers(bringup_src: Path) -> dict:
    return controllers.merge(
        controllers.upstream_path(), bringup_src / "config" / "controllers_isaac.yaml"
    )


def test_moveit_controllers_match_the_spawned_controllers(
    pkg_src: Path, merged_controllers: dict
) -> None:
    moveit = launching.moveit_controllers(pkg_src)
    assert set(moveit) <= set(spec.MOTION_CONTROLLERS)
    for name, joints in moveit.items():
        assert joints == controllers.controller_params(merged_controllers, name)["joints"], name
        assert joints == list(spec.CONTROLLER_JOINTS[name][0]), name


def test_moveit_controllers_are_trajectory_controllers(pkg_src: Path) -> None:
    scm = _config(pkg_src, "moveit_controllers.yaml")["moveit_simple_controller_manager"]
    for name in scm["controller_names"]:
        assert scm[name]["type"] == "FollowJointTrajectory"
        assert scm[name]["action_ns"] == "follow_joint_trajectory"


def test_every_planned_joint_has_one_controller(pkg_src: Path, sem: srdf.Srdf, urdf: str) -> None:
    owner: dict[str, str] = {}
    for name, joints in launching.moveit_controllers(pkg_src).items():
        for joint in joints:
            assert joint not in owner, f"{joint} in {owner.get(joint)} and {name}"
            owner[joint] = name
    for group in sem.groups:
        uncovered = [j for j in srdf.active_joints(sem, urdf, group) if j not in owner]
        assert not uncovered, f"{group}: no controller for {uncovered}"


def test_partial_goals_are_accepted(pkg_src: Path, merged_controllers: dict) -> None:
    # An arm-only or gripper-only trajectory names a subset of an 8-joint controller's joints.
    for name, joints in launching.moveit_controllers(pkg_src).items():
        if len(joints) > 1:
            params = controllers.controller_params(merged_controllers, name)
            assert params.get("allow_partial_joints_goal") is True, name


def test_joint_limits_cover_every_planned_joint(pkg_src: Path, sem: srdf.Srdf, urdf: str) -> None:
    doc = _config(pkg_src, "joint_limits.yaml")
    limits = doc["joint_limits"]
    urdf_limits = _limits(urdf)
    planned = {j for g in sem.groups for j in srdf.active_joints(sem, urdf, g)}
    assert set(limits) == planned
    for joint, lim in limits.items():
        assert lim["has_velocity_limits"] and lim["has_acceleration_limits"], joint
        assert 0 < lim["max_velocity"] <= urdf_limits[joint][2], joint
        assert lim["max_acceleration"] > 0, joint
    assert 0 < doc["default_velocity_scaling_factor"] <= 1
    assert 0 < doc["default_acceleration_scaling_factor"] <= 1


REST_TOLERANCE = 0.001  # rad (m for the lift); joint_limits.yaml header


def test_position_overrides_only_where_the_robot_rests(
    pkg_src: Path, sem: srdf.Srdf, urdf: str
) -> None:
    """A bound is widened, by REST_TOLERANCE, exactly where a named state sits on it."""
    limits = _config(pkg_src, "joint_limits.yaml")["joint_limits"]
    urdf_limits = _limits(urdf)
    want: dict[tuple[str, str], float] = {}
    for values in sem.states.values():
        for joint, value in values.items():
            lower, upper, _ = urdf_limits[joint]
            if value == lower:
                want[(joint, "min_position")] = lower - REST_TOLERANCE
            if value == upper:
                want[(joint, "max_position")] = upper + REST_TOLERANCE
    have = {
        (joint, key): lim[key]
        for joint, lim in limits.items()
        for key in ("min_position", "max_position")
        if key in lim
    }
    assert set(have) == set(want)
    for key, value in want.items():
        assert math.isclose(have[key], value, abs_tol=1e-9), key


def test_ik_only_on_chain_groups(pkg_src: Path, sem: srdf.Srdf) -> None:
    kinematics = _config(pkg_src, "kinematics.yaml")
    for group in kinematics:
        assert group in sem.groups, group
        assert sem.groups[group].chains, f"{group}: KDL needs a chain group"
    for group in ("arm_l", "arm_r", "arm_l_lift", "arm_r_lift"):
        assert group in kinematics


def test_pipeline_files_exist(pkg_src: Path) -> None:
    for pipeline in launching.PIPELINES:
        assert (pkg_src / "config" / f"{pipeline}_planning.yaml").is_file(), pipeline


def test_ready_reaches_forward(sem: srdf.Srdf) -> None:
    # Guard against a sign slip when mirroring: joint2 bends each arm outward, never inward.
    left, right = sem.states[("arm_l", "ready")], sem.states[("arm_r", "ready")]
    assert left["arm_l_joint2"] > 0 > right["arm_r_joint2"]
    assert math.isclose(left["arm_l_joint4"], right["arm_r_joint4"])
