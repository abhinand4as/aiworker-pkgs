# shellcheck shell=bash
# Host dependencies, in one place so setup.sh installs exactly what dev.sh doctor checks.
# Sourced, not executed. Architecture section 5 says why each ROS package is here.

# apt packages not (all) declared by upstream's package.xml files.
AIW_APT_PACKAGES=(
  python3-vcstool
  python3-rosdep
  python3-colcon-common-extensions
  pipx
  clang-format
  tmux
  ros-jazzy-xacro
  ros-jazzy-realsense2-description # the follower xacro includes _d405.urdf.xacro
  ros-jazzy-dual-laser-merger
  ros-jazzy-laser-filters # crops Isaac's full-turn scans to 270 deg (ADR-0002)
  ros-jazzy-ros2-control
  ros-jazzy-ros2-controllers
  ros-jazzy-navigation2
  ros-jazzy-nav2-bringup
  ros-jazzy-slam-toolbox
  ros-jazzy-moveit
  ros-jazzy-teleop-twist-keyboard
)

# ruff has no apt package on noble. Pinned so host lint and CI lint agree on every rule.
AIW_RUFF_VERSION="0.17.6"

# The only Isaac Sim release this repository supports (architecture section 10).
AIW_ISAAC_MAJOR_MINOR="6.2"
