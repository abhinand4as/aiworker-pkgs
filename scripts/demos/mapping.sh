#!/usr/bin/env bash
# Mapping demo: Isaac Sim (test arena) + slam_toolbox + RViz + keyboard teleop in an xterm.
#
#   ./scripts/demos/mapping.sh [launch args...]      e.g. world:=empty
#
# Drive with the teleop window until the map in RViz covers the area, then, in a second terminal
# (after `source scripts/lib/env.sh`):
#
#   ros2 run ffw_isaac_navigation save_map           # maps/<world>.{pgm,yaml}, world frame
#
# docs/guides/mapping-and-navigation.md explains each step.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
set +u
# shellcheck source=scripts/lib/env.sh
. "${ROOT}/scripts/lib/env.sh"
set -u
exec ros2 launch ffw_isaac_navigation nav_sim.launch.py mode:=mapping teleop:=true "$@"
