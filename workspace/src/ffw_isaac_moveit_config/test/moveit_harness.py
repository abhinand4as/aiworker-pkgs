"""MoveGroup goals to the SRDF's named states, shared by the mock and simulator suites.

A goal is what RViz's MotionPlanning panel sends for "Plan & Execute" to a named goal state: joint
constraints for the group's active joints, current state as start (an empty start state), plan and
execute in one action, at joint_limits.yaml's default scaling (0.1). The scaling is sent
explicitly: RViz and MoveGroupInterface apply those defaults on the client side, while Jazzy's
move_group treats 0 as 1.0 (100 % speed; "Invalid max_velocity_scaling_factor 0.000000" in its log).

Not a test module: launch_testing only collects files named test_*.launch.py.
"""

from __future__ import annotations

import os
import time
from pathlib import Path

import yaml
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from rclpy.action import ActionClient
from rclpy.node import Node

from ffw_isaac_moveit_config import srdf

PKG_SRC = Path(os.environ.get("FFW_ISAAC_MOVEIT_CONFIG_SRC", Path(__file__).resolve().parents[1]))
MOVE_ACTION = "/move_action"

PLANNING_TIME_S = 5.0
PLANNING_ATTEMPTS = 5
# Goal tolerance for the planner (rad, m). Tracking accuracy is checked separately on /joint_states.
GOAL_TOLERANCE = 1e-3
# Wall seconds for one plan + execute. The slowest goal here (both arms to `ready`, 1.6 rad at
# 10 % speed) executes in about 5 s; the rest is margin for planning and a slow simulator.
RESULT_TIMEOUT_S = 90.0
SERVER_TIMEOUT_S = 15.0
POLL_S = 0.01


def semantic() -> srdf.Srdf:
    return srdf.load(PKG_SRC / "config" / "ffw_sg2.srdf")


def default_scaling() -> tuple[float, float]:
    """(velocity, acceleration) scaling defaults from config/joint_limits.yaml."""
    doc = yaml.safe_load((PKG_SRC / "config" / "joint_limits.yaml").read_text(encoding="utf-8"))
    return doc["default_velocity_scaling_factor"], doc["default_acceleration_scaling_factor"]


def named_target(group: str, state: str) -> dict[str, float]:
    return dict(semantic().states[(group, state)])


def goal_for(group: str, targets: dict[str, float]) -> MoveGroup.Goal:
    goal = MoveGroup.Goal()
    req = goal.request
    req.group_name = group
    req.num_planning_attempts = PLANNING_ATTEMPTS
    req.allowed_planning_time = PLANNING_TIME_S
    req.max_velocity_scaling_factor, req.max_acceleration_scaling_factor = default_scaling()
    # MoveIt counts a RobotState message as empty only with is_diff set; as MoveGroupInterface.
    req.start_state.is_diff = True
    goal.planning_options.planning_scene_diff.is_diff = True
    goal.planning_options.planning_scene_diff.robot_state.is_diff = True
    req.goal_constraints = [
        Constraints(
            joint_constraints=[
                JointConstraint(
                    joint_name=joint,
                    position=value,
                    tolerance_above=GOAL_TOLERANCE,
                    tolerance_below=GOAL_TOLERANCE,
                    weight=1.0,
                )
                for joint, value in targets.items()
            ]
        )
    ]
    goal.planning_options.plan_only = False
    goal.planning_options.replan = False
    return goal


def error_name(code: int) -> str:
    for name in dir(MoveItErrorCodes):
        if name.isupper() and getattr(MoveItErrorCodes, name) == code:
            return name
    return str(code)


class MoveGroupClient:
    """Blocking MoveGroup calls for a node that some other thread spins.

    `spin` advances the node when nobody else does (the mock suite spins in the test thread).
    """

    def __init__(self, node: Node, spin=None) -> None:
        self.node = node
        self.client = ActionClient(node, MoveGroup, MOVE_ACTION)
        self._spin = spin or (lambda: time.sleep(POLL_S))

    def wait_for_server(self, timeout_s: float) -> bool:
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            if self.client.server_is_ready():
                return True
            self._spin()
        return self.client.server_is_ready()

    def _wait(self, future, timeout_s: float):
        end = time.monotonic() + timeout_s
        while not future.done() and time.monotonic() < end:
            self._spin()
        return future.result() if future.done() else None

    def move(self, group: str, targets: dict[str, float]) -> tuple[int, float]:
        """Plan and execute; (MoveItErrorCodes value, wall seconds). Raises on no answer."""
        start = time.monotonic()
        handle = self._wait(self.client.send_goal_async(goal_for(group, targets)), SERVER_TIMEOUT_S)
        if handle is None or not handle.accepted:
            raise AssertionError(f"MoveGroup goal for {group} not accepted")
        result = self._wait(handle.get_result_async(), RESULT_TIMEOUT_S)
        if result is None:
            raise AssertionError(f"MoveGroup goal for {group}: no result in {RESULT_TIMEOUT_S} s")
        return result.result.error_code.val, time.monotonic() - start

    def destroy(self) -> None:
        self.client.destroy()


SUCCESS = MoveItErrorCodes.SUCCESS
