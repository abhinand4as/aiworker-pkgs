#!/usr/bin/env bash
# Navigation demo: Isaac Sim (test arena) + AMCL on the committed map + Nav2 + RViz.
#
#   ./scripts/demos/navigation.sh [launch args...]   e.g. spawn:=table
#
# Set goals with "Nav2 Goal" in RViz; the SG2 strafes when that is shorter. AMCL starts at the
# spawn pose, so "2D Pose Estimate" is only needed after moving the robot by hand.
# docs/guides/mapping-and-navigation.md explains each step.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
set +u
# shellcheck source=scripts/lib/env.sh
. "${ROOT}/scripts/lib/env.sh"
set -u
exec ros2 launch ffw_isaac_navigation nav_sim.launch.py mode:=localization nav:=true "$@"
