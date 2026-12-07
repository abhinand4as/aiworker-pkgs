#!/usr/bin/env python3
"""Exit 0 once Isaac is running: /clock advancing and the Controller Manager answering.

robot.launch.py (hardware:=isaac) gates its spawners on this, so no spawner starts against a
simulator that is still loading. Exit 1 after --timeout (wall seconds), saying what was missing.
Runs on wall time on purpose: it is what waits for sim time to exist.
"""

from __future__ import annotations

import argparse
import sys
import time

import rclpy
from controller_manager_msgs.srv import ListControllers
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock


def _seconds(msg: Clock) -> float:
    return msg.clock.sec + msg.clock.nanosec * 1e-9


class SimWaiter(Node):
    def __init__(self, controller_manager: str, min_advance: float) -> None:
        super().__init__("wait_for_sim")
        self._min_advance = min_advance
        self.first_clock: float | None = None
        self.last_clock: float | None = None
        self.manager_ok = False
        self._pending = None
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Clock, "/clock", self._on_clock, qos)
        self._client = self.create_client(
            ListControllers, f"{controller_manager.rstrip('/')}/list_controllers"
        )

    def _on_clock(self, msg: Clock) -> None:
        t = _seconds(msg)
        if self.first_clock is None:
            self.first_clock = t
        self.last_clock = t

    @property
    def clock_advance(self) -> float:
        if self.first_clock is None or self.last_clock is None:
            return 0.0
        return self.last_clock - self.first_clock

    @property
    def clock_ok(self) -> bool:
        return self.clock_advance >= self._min_advance

    def poll_manager(self) -> None:
        if self.manager_ok:
            return
        if self._pending is not None and self._pending.done():
            self.manager_ok = self._pending.result() is not None
            self._pending = None
        if self._pending is None and not self.manager_ok and self._client.service_is_ready():
            self._pending = self._client.call_async(ListControllers.Request())

    def missing(self) -> list[str]:
        out = []
        if self.first_clock is None:
            out.append("no message on /clock")
        elif not self.clock_ok:
            out.append(f"/clock advanced only {self.clock_advance:.2f} s")
        if not self.manager_ok:
            out.append(f"{self._client.srv_name} did not answer")
        return out


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--timeout", type=float, default=180.0, help="wall seconds")
    parser.add_argument("--controller-manager", default="/controller_manager")
    parser.add_argument("--min-clock-advance", type=float, default=0.5, help="sim seconds")
    argv = sys.argv if argv is None else argv
    args, _ros_args = parser.parse_known_args(argv[1:])

    rclpy.init(args=argv)
    node = SimWaiter(args.controller_manager, args.min_clock_advance)
    deadline = time.monotonic() + args.timeout
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            node.poll_manager()
            if node.clock_ok and node.manager_ok:
                node.get_logger().info(
                    f"sim ready: /clock advanced {node.clock_advance:.2f} s, "
                    "controller manager answering"
                )
                return 0
        node.get_logger().error(
            f"sim not ready after {args.timeout:.0f} s: " + "; ".join(node.missing())
        )
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
