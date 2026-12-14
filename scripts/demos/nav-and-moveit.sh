#!/usr/bin/env bash
# Combined demo: Isaac Sim (test arena) + AMCL on the committed map + Nav2 + move_group + one RViz
# with the Nav2 panel and MotionPlanning. Drive to the table, then plan an arm motion.
#
#   ./scripts/demos/nav-and-moveit.sh [launch args...]   e.g. headless:=true pipeline:=pilz_industrial_motion_planner
#
# 1. Wait for "You can start planning now!" (move_group, about 40 s after launch).
# 2. "Nav2 Goal" in RViz in front of the table (the table spawn pose: x 3.1, y 2.5, facing +x),
#    or from a sourced terminal:
#      ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
#        "{pose: {header: {frame_id: map}, pose: {position: {x: 3.1, y: 2.5}, orientation: {w: 1.0}}}}"
# 3. Views panel: the saved "Table" view. MotionPlanning: group arm_l, Goal State "ready",
#    Plan & Execute; gripper_l "close" / "open".
#
# docs/guides/moveit.md and docs/guides/mapping-and-navigation.md explain each half.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
set +u
# shellcheck source=scripts/lib/env.sh
. "${ROOT}/scripts/lib/env.sh"
set -u
exec ros2 launch "${ROOT}/scripts/demos/nav_and_moveit.launch.py" "$@"
