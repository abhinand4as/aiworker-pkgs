#!/usr/bin/env bash
# MoveIt demo: Isaac Sim (test arena, robot 0.6 m from the table) + move_group + RViz MotionPlanning.
#
#   ./scripts/demos/moveit.sh [launch args...]   e.g. hardware:=mock (no simulator)
#
# In RViz pick a Planning Group (arm_l, gripper_l, both_arms, ...), drag the marker or choose a
# named Goal State (ready, home, open, close), then Plan & Execute. move_group starts once the
# controllers are active, about 35 s after launch. docs/guides/moveit.md explains each step.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
set +u
# shellcheck source=scripts/lib/env.sh
. "${ROOT}/scripts/lib/env.sh"
set -u
exec ros2 launch ffw_isaac_moveit_config moveit_sim.launch.py "$@"
