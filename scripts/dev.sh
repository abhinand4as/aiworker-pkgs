#!/usr/bin/env bash
# Everyday commands, run from anywhere in the repository:
#
#   ./scripts/dev.sh build [pkg...]     colcon build --symlink-install (our packages + their deps)
#   ./scripts/dev.sh test [pkg...]      tests except label "simulator" (what CI runs)
#   ./scripts/dev.sh test-sim [pkg...]  simulator suites only; needs Isaac Sim 6.2 and a GPU
#   ./scripts/dev.sh lint               ruff check + ruff format --check + clang-format + bash -n
#   ./scripts/dev.sh format             ruff format + ruff check --fix + clang-format -i
#   ./scripts/dev.sh clean              remove workspace/{build,install,log}
#   ./scripts/dev.sh doctor             environment sanity check
#
# Sources scripts/lib/env.sh itself, so it works from an unsourced shell too.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# Our packages, in dependency order. Upstream packages are built only as their dependencies.
AIW_PACKAGES=(ffw_isaac_bringup ffw_isaac_navigation ffw_isaac_moveit_config)

# Upstream packages our stack consumes (architecture section 2). Always built, so `build` with no
# arguments yields a usable overlay even before our own packages exist. Their dependencies
# (cyclo_control, dynamixel_hardware_interface, ...) come along through --packages-up-to.
AIW_UPSTREAM_PACKAGES=(ffw_description ffw_bringup ffw_swerve_drive_controller ffw_moveit_config
  ffw_navigation)

# Upstream packages that fail to build on this host and that nothing of ours needs. One line each,
# with the reason. Empty: at ai_worker 6e9f531 the whole workspace builds once rosdep has run.
AIW_SKIP_PACKAGES=()

log() { printf '[dev] %s\n' "$*" >&2; }
die() {
  printf '[dev] ERROR: %s\n' "$*" >&2
  exit 1
}

source_env() {
  # env.sh reads unset variables by design (ROS setup files do too).
  set +u
  # shellcheck source=scripts/lib/env.sh
  . "${ROOT}/scripts/lib/env.sh"
  set -u
}

# Our packages that exist under workspace/src, or the ones named on the command line.
packages_or_args() {
  if [ "$#" -gt 0 ]; then
    printf '%s\n' "$@"
    return
  fi
  local p
  for p in "${AIW_PACKAGES[@]}"; do
    [ -f "${ROOT}/workspace/src/${p}/package.xml" ] && printf '%s\n' "${p}"
  done
  return 0
}

skip_args() {
  if [ "${#AIW_SKIP_PACKAGES[@]}" -gt 0 ]; then
    printf '%s\n' --packages-skip "${AIW_SKIP_PACKAGES[@]}"
  fi
}

cmd_build() {
  source_env
  local pkgs skips
  mapfile -t pkgs < <(packages_or_args "$@")
  [ "$#" -gt 0 ] || pkgs+=("${AIW_UPSTREAM_PACKAGES[@]}")
  [ -d "${ROOT}/workspace/src/ai_worker/ffw_description" ] ||
    die "workspace/src/ai_worker is empty; run ./scripts/setup.sh"
  mapfile -t skips < <(skip_args)
  cd "${ROOT}/workspace"
  colcon build --symlink-install \
    --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
    --packages-up-to "${pkgs[@]}" "${skips[@]}"
}

# $1: ctest label expression flag (-LE or -L); rest: packages.
run_tests() {
  local flag="$1"
  shift
  source_env
  local pkgs
  mapfile -t pkgs < <(packages_or_args "$@")
  if [ "${#pkgs[@]}" -eq 0 ]; then
    log "no ffw_isaac_* packages under workspace/src yet; nothing to test"
    return 0
  fi
  cd "${ROOT}/workspace"
  # One package at a time: CTest's RESOURCE_LOCK (isaac_sim, ros_graph) only orders tests within a
  # package, and packages that do not depend on each other (navigation, moveit_config) would
  # otherwise run two Isaacs or two mock controller managers on one ROS graph (Phase 8: crosstalk
  # on /clock, /joint_states and TF).
  colcon test --executor sequential --packages-select "${pkgs[@]}" --ctest-args "${flag}" simulator
  colcon test-result --verbose
}

# C/C++ sources we own. Upstream and vcs-imported code keep their own style.
cpp_sources() {
  find "${ROOT}/workspace/src" \
    \( -path "${ROOT}/workspace/src/ai_worker" -o -path "${ROOT}/workspace/src/deps" \) -prune -o \
    -type f \( -name '*.cpp' -o -name '*.hpp' -o -name '*.h' -o -name '*.cc' \) -print
}

shell_scripts() {
  find "${ROOT}/scripts" -type f -name '*.sh'
}

require_ruff() {
  command -v ruff >/dev/null || die "ruff not found; run ./scripts/setup.sh (pipx install ruff==${AIW_RUFF_VERSION})"
}

cmd_lint() {
  # shellcheck source=scripts/lib/deps.sh
  . "${ROOT}/scripts/lib/deps.sh"
  require_ruff
  cd "${ROOT}"
  local status=0

  log "ruff check"
  ruff check --config ruff.toml . || status=1
  log "ruff format --check"
  ruff format --config ruff.toml --check . || status=1

  local cpp
  mapfile -t cpp < <(cpp_sources)
  if [ "${#cpp[@]}" -gt 0 ]; then
    log "clang-format (${#cpp[@]} files)"
    clang-format --style=file:.clang-format --dry-run --Werror "${cpp[@]}" || status=1
  else
    log "clang-format: no C/C++ sources of ours"
  fi

  local sh f
  mapfile -t sh < <(shell_scripts)
  log "bash -n (${#sh[@]} scripts)"
  for f in "${sh[@]}"; do
    bash -n "${f}" || status=1
  done

  if [ "${status}" -eq 0 ]; then
    log "lint: PASS"
  else
    log "lint: FAIL"
  fi
  return "${status}"
}

cmd_format() {
  # shellcheck source=scripts/lib/deps.sh
  . "${ROOT}/scripts/lib/deps.sh"
  require_ruff
  cd "${ROOT}"
  ruff format --config ruff.toml .
  ruff check --config ruff.toml --fix .
  local cpp
  mapfile -t cpp < <(cpp_sources)
  if [ "${#cpp[@]}" -gt 0 ]; then
    clang-format --style=file:.clang-format -i "${cpp[@]}"
  fi
}

cmd_clean() {
  local d
  for d in build install log; do
    if [ -d "${ROOT}/workspace/${d}" ]; then
      log "removing workspace/${d}"
      rm -rf "${ROOT:?}/workspace/${d}"
    fi
  done
}

cmd_doctor() {
  local fails=0 warns=0
  pass() { printf '  PASS  %s\n' "$*"; }
  warn() {
    printf '  WARN  %s\n' "$*"
    warns=$((warns + 1))
  }
  fail() {
    printf '  FAIL  %s\n' "$*"
    fails=$((fails + 1))
  }

  # Checked before sourcing: what matters is the caller's shell, which Isaac would inherit.
  echo "Shell environment"
  if [ "${ROS_DISTRO:-}" = "jazzy" ]; then
    pass "ROS_DISTRO=jazzy"
  else
    warn "ROS not sourced in this shell (ROS_DISTRO='${ROS_DISTRO:-}'); source scripts/lib/env.sh"
  fi
  if [[ ":${AMENT_PREFIX_PATH:-}:" == *":${ROOT}/workspace/install/"* ]]; then
    pass "workspace overlay sourced"
  elif [ -d "${ROOT}/workspace/install" ]; then
    warn "overlay built but not sourced in this shell; source scripts/lib/env.sh"
  else
    warn "overlay not built yet (./scripts/dev.sh build)"
  fi
  if [ "${RMW_IMPLEMENTATION:-}" = "rmw_fastrtps_cpp" ]; then
    pass "RMW_IMPLEMENTATION=rmw_fastrtps_cpp"
  else
    warn "RMW_IMPLEMENTATION='${RMW_IMPLEMENTATION:-}' in this shell; env.sh sets rmw_fastrtps_cpp"
  fi

  source_env 2>/dev/null

  echo "ROS 2"
  if [ -f /opt/ros/jazzy/setup.bash ]; then
    pass "/opt/ros/jazzy present"
  else
    fail "/opt/ros/jazzy missing"
  fi

  echo "Isaac Sim"
  if [ -f "${ISAACSIM_PATH}/VERSION" ]; then
    case "${AIW_ISAAC_VERSION}" in
      "${AIW_ISAAC_MAJOR_MINOR}".*) pass "Isaac Sim ${AIW_ISAAC_VERSION} at ${ISAACSIM_PATH}" ;;
      *) fail "Isaac Sim ${AIW_ISAAC_VERSION}; only ${AIW_ISAAC_MAJOR_MINOR}.x is supported" ;;
    esac
    [ -x "${ISAACSIM_PATH}/python.sh" ] && pass "python.sh present" || fail "${ISAACSIM_PATH}/python.sh missing"
  else
    fail "no Isaac Sim at ISAACSIM_PATH=${ISAACSIM_PATH}"
  fi

  echo "GPU"
  if command -v nvidia-smi >/dev/null && nvidia-smi >/dev/null 2>&1; then
    pass "$(nvidia-smi --query-gpu=name,driver_version --format=csv,noheader | head -n1)"
  else
    warn "nvidia-smi unavailable; simulator suites will not run"
  fi

  echo "Packages"
  local p missing=()
  for p in "${AIW_APT_PACKAGES[@]}"; do
    dpkg-query -W -f='${Status}' "${p}" 2>/dev/null | grep -q "install ok installed" || missing+=("${p}")
  done
  if [ "${#missing[@]}" -eq 0 ]; then
    pass "all ${#AIW_APT_PACKAGES[@]} apt packages installed"
  else
    warn "apt packages missing: ${missing[*]} (./scripts/setup.sh)"
  fi
  if command -v ruff >/dev/null; then
    local rv
    rv="$(ruff --version | awk '{print $2}')"
    if [ "${rv}" = "${AIW_RUFF_VERSION}" ]; then
      pass "ruff ${rv}"
    else
      warn "ruff ${rv}; CI pins ${AIW_RUFF_VERSION}"
    fi
  else
    fail "ruff not found (pipx install ruff==${AIW_RUFF_VERSION})"
  fi

  echo "Upstream"
  if git -C "${ROOT}" config -f .gitmodules --get-regexp '^submodule\..*\.path$' >/dev/null 2>&1; then
    local line
    while IFS= read -r line; do
      case "${line}" in
        ' '*) pass "submodule at recorded commit: ${line# }" ;;
        '-'*) fail "submodule not initialised: ${line#-} (git submodule update --init)" ;;
        *) fail "submodule differs from recorded commit: ${line:1}" ;;
      esac
    done < <(git -C "${ROOT}" submodule status)
  else
    fail "no ai_worker submodule (git submodule update --init)"
  fi
  if [ -f "${ROOT}/workspace/deps.repos" ]; then
    local name want have
    while read -r name want; do
      have="$(git -C "${ROOT}/workspace/src/deps/${name}" rev-parse HEAD 2>/dev/null || true)"
      if [ -z "${have}" ]; then
        fail "deps/${name} missing (./scripts/setup.sh)"
      elif [ "${have}" = "${want}" ]; then
        pass "deps/${name} at pinned ${want:0:7}"
      else
        fail "deps/${name} at ${have:0:7}, deps.repos pins ${want:0:7} (./scripts/setup.sh)"
      fi
    done < <(awk '/^  [^ ].*:$/ {n=$1; sub(/:$/, "", n)} /version:/ {print n, $2}' \
      "${ROOT}/workspace/deps.repos")
  fi

  echo
  echo "doctor: ${fails} fail, ${warns} warn"
  [ "${fails}" -eq 0 ]
}

usage() {
  sed -n '2,12p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
}

main() {
  local cmd="${1:-}"
  [ "$#" -gt 0 ] && shift
  case "${cmd}" in
    build) cmd_build "$@" ;;
    test) run_tests -LE "$@" ;;
    test-sim) run_tests -L "$@" ;;
    lint) cmd_lint ;;
    format) cmd_format ;;
    clean) cmd_clean ;;
    doctor) cmd_doctor ;;
    -h | --help | help | "") usage ;;
    *)
      usage
      die "unknown command '${cmd}'"
      ;;
  esac
}

main "$@"
