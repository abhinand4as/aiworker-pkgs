"""drive_gains.yaml is per radian; USD angular drives are per degree. gains.py alone converts.

A wrong factor here makes every arm 57x too stiff or too soft without any error, so the conversion
is pinned with literal numbers, and malformed YAML must fail with a message rather than a guess.
"""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from ffw_isaac_bringup import gains, robot_spec as spec


@pytest.fixture(scope="module")
def table(pkg_src: Path) -> dict[str, gains.JointGains]:
    return gains.resolve(gains.load(pkg_src / "config" / "isaac" / "drive_gains.yaml"))


def _one(body: dict, joint: str = "arm_l_joint1") -> gains.JointGains:
    return gains.resolve(gains.parse({"groups": {"g": {"joints": joint, **body}}}), (joint,))[joint]


def test_angular_gains_are_scaled_to_per_degree() -> None:
    usd = _one({"stiffness": 600.0, "damping": 30.0, "max_force": 61.4}).usd()
    assert usd.stiffness == pytest.approx(10.471975512)  # 600 N*m/rad = 10.47 N*m/deg
    assert usd.damping == pytest.approx(0.523598776)
    assert usd.max_force == 61.4  # a torque: no angle in its unit


def test_angular_velocity_limit_is_scaled_to_degrees_per_second() -> None:
    usd = _one({"stiffness": 1.0, "damping": 1.0, "max_velocity": math.pi}).usd()
    assert usd.max_velocity == pytest.approx(180.0)


def test_linear_joint_is_not_converted() -> None:
    assert spec.LINEAR_JOINTS == ("lift_joint",)
    usd = _one({"stiffness": 10000.0, "damping": 100.0, "max_velocity": 0.2}, "lift_joint").usd()
    assert (usd.stiffness, usd.damping, usd.max_velocity) == (10000.0, 100.0, 0.2)


def test_follower_has_no_drive_values() -> None:
    g = _one({"follower": True}, "gripper_l_joint2")
    assert g.usd() is None
    assert g.interface is None


def test_shipped_values_convert(table: dict[str, gains.JointGains]) -> None:
    wheel = table["left_wheel_drive"].usd()
    assert wheel.stiffness == 0.0
    assert wheel.damping == pytest.approx(40.0 * math.pi / 180.0)
    assert table["lift_joint"].usd().stiffness == table["lift_joint"].stiffness
    assert table["arm_r_joint7"].usd().stiffness == pytest.approx(200.0 * math.pi / 180.0)


@pytest.mark.parametrize(
    ("body", "message"),
    [
        ({"stiffness": 1.0, "damping": 1.0, "kp": 3}, "unknown keys"),
        ({"stiffness": 1.0}, "stiffness and damping are required"),
        ({"stiffness": -1.0, "damping": 1.0}, ">= 0"),
        ({"stiffness": True, "damping": 1.0}, "must be a number"),
        ({"stiffness": float("inf"), "damping": 1.0}, "finite"),
        ({"follower": True, "damping": 1.0}, "takes no gains"),
        ({"follower": "yes"}, "true or false"),
    ],
)
def test_malformed_group_is_rejected(body: dict, message: str) -> None:
    with pytest.raises(gains.GainsError, match=message):
        gains.parse({"groups": {"g": {"joints": "x", **body}}})


def test_missing_groups_is_rejected() -> None:
    with pytest.raises(gains.GainsError, match="groups"):
        gains.parse({"gains": {}})


def test_each_joint_matches_exactly_one_group() -> None:
    groups = gains.parse(
        {
            "groups": {
                "a": {"joints": "arm_l_joint[12]", "stiffness": 1.0, "damping": 1.0},
                "b": {"joints": "arm_l_joint2", "stiffness": 1.0, "damping": 1.0},
                "unused": {"joints": "nothing", "stiffness": 1.0, "damping": 1.0},
            }
        }
    )
    with pytest.raises(gains.GainsError) as err:
        gains.resolve(groups, ("arm_l_joint1", "arm_l_joint2", "arm_l_joint3"))
    text = str(err.value)
    assert "arm_l_joint2: matches ['a', 'b']" in text
    assert "arm_l_joint3: matches no group" in text
    assert "['unused']" in text


def test_patterns_match_whole_names() -> None:
    groups = gains.parse(
        {"groups": {"g": {"joints": "arm_l_joint1", "stiffness": 1, "damping": 1}}}
    )
    with pytest.raises(gains.GainsError, match="arm_l_joint10"):
        gains.resolve(groups, ("arm_l_joint1", "arm_l_joint10"))
