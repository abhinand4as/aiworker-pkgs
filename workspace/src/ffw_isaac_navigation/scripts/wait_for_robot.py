#!/usr/bin/env python3
"""Exit 0 once the robot can be navigated: /clock running, TF odom -> base_link, /scan arriving.

nav_stack.launch.py starts slam_toolbox or AMCL, and Nav2, only after this succeeds. Started
before Isaac is up, those nodes would see no clock, no TF and no scans for a minute and log
timeouts (or, for slam_toolbox, configure against nothing). Exit 1 after --timeout (wall seconds),
saying what was missing. The deadline is wall time on purpose: it waits for sim time to exist.
"""

from __future__ import annotations

import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

ODOM_FRAME = "odom"
BASE_FRAME = "base_link"
SCAN_TOPIC = "/scan"


class RobotWaiter(Node):
    def __init__(self) -> None:
        super().__init__(
            "wait_for_robot", parameter_overrides=[Parameter("use_sim_time", value=True)]
        )
        self.clock_seen = False
        self.scans = 0
        self.tf = Buffer()
        self._listener = TransformListener(self.tf, self)
        clock_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Clock, "/clock", self._on_clock, clock_qos)
        self.create_subscription(LaserScan, SCAN_TOPIC, self._on_scan, qos_profile_sensor_data)

    def _on_clock(self, _msg: Clock) -> None:
        self.clock_seen = True

    def _on_scan(self, _msg: LaserScan) -> None:
        self.scans += 1

    def tf_ok(self) -> bool:
        return self.tf.can_transform(ODOM_FRAME, BASE_FRAME, Time())

    def missing(self) -> list[str]:
        out = []
        if not self.clock_seen:
            out.append("no /clock")
        if not self.tf_ok():
            out.append(f"no TF {ODOM_FRAME} -> {BASE_FRAME} (swerve_drive_controller active?)")
        if self.scans < 2:
            out.append(f"{self.scans} messages on {SCAN_TOPIC}")
        return out


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--timeout", type=float, default=300.0, help="wall seconds")
    argv = sys.argv if argv is None else argv
    args, _ros_args = parser.parse_known_args(argv[1:])

    rclpy.init(args=argv)
    node = RobotWaiter()
    deadline = time.monotonic() + args.timeout
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if not node.missing():
                node.get_logger().info("robot ready: /clock, TF odom -> base_link and /scan")
                return 0
        node.get_logger().error(
            f"robot not ready after {args.timeout:.0f} s: " + "; ".join(node.missing())
        )
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
