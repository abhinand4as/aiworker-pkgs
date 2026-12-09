#!/usr/bin/env python3
"""Exit 0 once every trajectory controller MoveIt uses is `active` in the Controller Manager.

move_group starts only after this succeeds. MoveItSimpleControllerManager looks for each
controller's follow_joint_trajectory action server once, at startup; if Isaac is still loading
(about a minute with a fresh USD import), that controller stays unusable for the whole run.
Exit 1 after --timeout (wall seconds), naming the controllers that were not active. The deadline is
wall time on purpose: with Isaac, it waits for sim time to exist.

Works the same against Isaac's in-process manager and ros2_control_node with mock hardware.
"""

from __future__ import annotations

import argparse
import sys
import time

import rclpy
from controller_manager_msgs.srv import ListControllers
from rclpy.node import Node

POLL_S = 1.0  # wall seconds between list_controllers calls
CALL_TIMEOUT_S = 2.0


def _states(node: Node, client) -> dict[str, str]:
    if not client.wait_for_service(timeout_sec=CALL_TIMEOUT_S):
        return {}
    future = client.call_async(ListControllers.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=CALL_TIMEOUT_S)
    if not future.done() or future.result() is None:
        return {}
    return {c.name: c.state for c in future.result().controller}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("controllers", nargs="+", help="controller names that must be active")
    parser.add_argument("--controller-manager", default="/controller_manager")
    parser.add_argument("--timeout", type=float, default=300.0, help="wall seconds")
    argv = sys.argv if argv is None else argv
    args, _ros_args = parser.parse_known_args(argv[1:])

    rclpy.init(args=argv)
    # use_sim_time comes from launch (CLAUDE.md rule 3); the deadline here is wall time anyway.
    node = Node("wait_for_controllers")
    client = node.create_client(ListControllers, f"{args.controller_manager}/list_controllers")
    deadline = time.monotonic() + args.timeout
    states: dict[str, str] = {}
    try:
        while time.monotonic() < deadline:
            states = _states(node, client)
            if all(states.get(c) == "active" for c in args.controllers):
                node.get_logger().info(f"controllers active: {', '.join(args.controllers)}")
                return 0
            time.sleep(POLL_S)
        missing = {c: states.get(c, "absent") for c in args.controllers}
        missing = {c: s for c, s in missing.items() if s != "active"}
        node.get_logger().error(f"not active after {args.timeout:.0f} s: {missing}")
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
