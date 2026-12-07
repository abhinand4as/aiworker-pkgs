#!/usr/bin/env bash
# One-time (and repeatable) host setup: apt packages, ruff, rosdep, the ai_worker submodule, the
# pinned upstream dependencies and their rosdeps. Safe to re-run: every step checks first.
#
#   ./scripts/setup.sh            developer host (uses sudo for apt)
#   ./scripts/setup.sh --ci       inside the ros:jazzy CI container (root, non-interactive)
#   ./scripts/setup.sh --skip-apt everything except apt, e.g. without sudo rights
#
# Assumes ROS 2 Jazzy is already installed at /opt/ros/jazzy. Does not install Isaac Sim.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=scripts/lib/deps.sh
. "${ROOT}/scripts/lib/deps.sh"

CI=false
SKIP_APT=false
for arg in "$@"; do
  case "${arg}" in
    --ci) CI=true ;;
    --skip-apt) SKIP_APT=true ;;
    -h | --help)
      sed -n '2,9p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
      exit 0
      ;;
    *)
      echo "unknown argument: ${arg}" >&2
      exit 2
      ;;
  esac
done

log() { printf '[setup] %s\n' "$*" >&2; }

SUDO=""
[ "$(id -u)" -ne 0 ] && SUDO="sudo"
export DEBIAN_FRONTEND=noninteractive

[ -f /opt/ros/jazzy/setup.bash ] || {
  log "ERROR: /opt/ros/jazzy not found; install ROS 2 Jazzy first"
  exit 1
}

# --- apt -------------------------------------------------------------------------------------
if [ "${SKIP_APT}" = false ]; then
  missing=()
  for p in "${AIW_APT_PACKAGES[@]}"; do
    dpkg-query -W -f='${Status}' "${p}" 2>/dev/null | grep -q "install ok installed" || missing+=("${p}")
  done
  if [ "${#missing[@]}" -gt 0 ]; then
    log "installing apt packages: ${missing[*]}"
    ${SUDO} apt-get update
    ${SUDO} apt-get install -y --no-install-recommends "${missing[@]}"
  else
    log "apt packages: all present"
  fi
fi

# --- ruff (no apt package on noble) ----------------------------------------------------------
have_ruff=""
command -v ruff >/dev/null && have_ruff="$(ruff --version | awk '{print $2}')"
if [ "${have_ruff}" != "${AIW_RUFF_VERSION}" ]; then
  log "installing ruff ${AIW_RUFF_VERSION} with pipx (found: '${have_ruff:-none}')"
  if [ "${CI}" = true ]; then
    # Onto PATH for every later CI step without touching the profile.
    PIPX_HOME=/opt/pipx PIPX_BIN_DIR=/usr/local/bin pipx install --force "ruff==${AIW_RUFF_VERSION}"
  else
    pipx install --force "ruff==${AIW_RUFF_VERSION}"
    pipx ensurepath >/dev/null
  fi
else
  log "ruff ${have_ruff}: ok"
fi

# --- rosdep ----------------------------------------------------------------------------------
if [ ! -d /etc/ros/rosdep/sources.list.d ]; then
  log "rosdep init"
  ${SUDO} rosdep init
fi
log "rosdep update"
rosdep update --rosdistro jazzy >/dev/null

# --- upstream sources ------------------------------------------------------------------------
if [ -f "${ROOT}/.gitmodules" ]; then
  log "submodules"
  git -C "${ROOT}" submodule update --init --recursive
fi

if [ -f "${ROOT}/workspace/deps.repos" ]; then
  log "vcs import workspace/deps.repos -> workspace/src/deps"
  mkdir -p "${ROOT}/workspace/src/deps"
  # No --skip-existing: existing checkouts must move when sync-upstream.sh changes a pin.
  vcs import --recursive "${ROOT}/workspace/src/deps" <"${ROOT}/workspace/deps.repos"
fi

if find "${ROOT}/workspace/src" -name package.xml -print -quit | grep -q .; then
  log "rosdep install"
  rosdep install --from-paths "${ROOT}/workspace/src" --ignore-src -y --rosdistro jazzy
else
  log "no packages under workspace/src yet; skipping rosdep install"
fi

log "done"
