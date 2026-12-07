# shellcheck shell=bash
# Environment for everything in this repository, Isaac Sim included:
#
#   source scripts/lib/env.sh
#
# Isaac must start from a shell where system Jazzy AND the workspace overlay are sourced: its
# in-process Controller Manager loads ffw_swerve_drive_controller from the overlay through
# pluginlib, and without ROS sourced Isaac falls back to its bundled Jazzy libraries
# (architecture section 5). Works in bash and zsh. Sourced, so it never exits the caller's shell.

if [ -n "${ZSH_VERSION:-}" ]; then
  _aiw_env_file="${(%):-%x}"
  _aiw_sh="zsh"
else
  _aiw_env_file="${BASH_SOURCE[0]}"
  _aiw_sh="bash"
fi
AIW_ROOT="$(cd "$(dirname "${_aiw_env_file}")/../.." && pwd)"
export AIW_ROOT
AIW_WS="${AIW_ROOT}/workspace"
export AIW_WS

# shellcheck source=scripts/lib/deps.sh
. "${AIW_ROOT}/scripts/lib/deps.sh"

if [ -f "/opt/ros/jazzy/setup.${_aiw_sh}" ]; then
  # shellcheck disable=SC1090
  . "/opt/ros/jazzy/setup.${_aiw_sh}"
else
  echo "[aiw] WARN: /opt/ros/jazzy not found; ROS 2 Jazzy is required" >&2
fi

if [ -f "${AIW_WS}/install/setup.${_aiw_sh}" ]; then
  # shellcheck disable=SC1090
  . "${AIW_WS}/install/setup.${_aiw_sh}"
else
  echo "[aiw] overlay not built yet (${AIW_WS}/install); run ./scripts/dev.sh build" >&2
fi

export ISAACSIM_PATH="${ISAACSIM_PATH:-${HOME}/apps/robotics/isaacsim}"
# Single machine; Isaac's Linux docs use Fast DDS throughout. Not rmw_zenoh_cpp (architecture 5).
export RMW_IMPLEMENTATION="rmw_fastrtps_cpp"

if [ -f "${ISAACSIM_PATH}/VERSION" ]; then
  # e.g. "6.2.0-rc.14+release.52805.02189a84.gljazzy": the official 6.2.0 download reports an
  # rc tag, so only major.minor is compared.
  AIW_ISAAC_VERSION="$(head -n1 "${ISAACSIM_PATH}/VERSION")"
  export AIW_ISAAC_VERSION
  case "${AIW_ISAAC_VERSION}" in
    "${AIW_ISAAC_MAJOR_MINOR}".*) echo "[aiw] Isaac Sim ${AIW_ISAAC_VERSION} at ${ISAACSIM_PATH}" >&2 ;;
    *) echo "[aiw] WARN: Isaac Sim ${AIW_ISAAC_VERSION} at ${ISAACSIM_PATH}; only ${AIW_ISAAC_MAJOR_MINOR}.x is supported" >&2 ;;
  esac
else
  echo "[aiw] WARN: no Isaac Sim at ${ISAACSIM_PATH} (set ISAACSIM_PATH)" >&2
fi

unset _aiw_env_file _aiw_sh
