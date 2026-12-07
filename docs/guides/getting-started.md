# Getting started

From a clean machine to a built workspace with the SG2 description rendering. Later phases extend
this guide with the simulator, navigation and MoveIt demos.

## Requirements

| | |
|---|---|
| OS | Ubuntu 24.04 |
| ROS 2 | Jazzy, installed from apt at `/opt/ros/jazzy` |
| Isaac Sim | **6.2.0 only**, at `$ISAACSIM_PATH` (default `~/apps/robotics/isaacsim`); not needed to build |
| GPU | NVIDIA RTX, for the simulator only |
| Access | `sudo`, for apt and `rosdep install` |

## 1. Clone

```bash
git clone --recurse-submodules <repo-url> aiworker-pkgs && cd aiworker-pkgs
```

`workspace/src/ai_worker` is ROBOTIS's `ai_worker` (branch `jazzy`) as a submodule pinned to one
commit. Never edit it; see [upstream-sync.md](upstream-sync.md) to move it.

## 2. Set up

```bash
./scripts/setup.sh
```

Idempotent. It:

1. installs the apt packages in `scripts/lib/deps.sh` (things upstream's `package.xml` files do not
   declare, such as `ros-jazzy-realsense2-description` and Nav2);
2. installs `ruff` with `pipx` at the pinned version;
3. initialises the submodule;
4. imports `workspace/deps.repos` (ROBOTIS's `dynamixel_hardware_interface`, `robotis_hand`,
   `robotis_interfaces`, `cyclo_control`, each pinned to a SHA) into `workspace/src/deps/`;
5. runs `rosdep install` over `workspace/src`. At ai_worker `6e9f531` this pulls in
   `ros-jazzy-pinocchio`, `python3-nlopt` and `ros-jazzy-ament-cmake-vendor-package`, which
   `cyclo_control` needs and `ffw_bringup` depends on.

Without `sudo`, run `./scripts/setup.sh --skip-apt` and have someone with `sudo` install the
packages that `rosdep install --from-paths workspace/src --ignore-src -s --rosdistro jazzy` lists.

## 3. Build

```bash
./scripts/dev.sh build
```

Builds our `ffw_isaac_*` packages (once they exist) and the upstream packages they use
(`ffw_description`, `ffw_bringup`, `ffw_swerve_drive_controller`, `ffw_moveit_config`,
`ffw_navigation`) with their dependencies, `--symlink-install`, into `workspace/install`. Upstream
`ffw_swerve_drive_controller` prints `-Wunused-result` warnings; they are upstream's and harmless.

## 4. Source the environment

```bash
source scripts/lib/env.sh
./scripts/dev.sh doctor
```

Do this in every terminal. `env.sh` sources `/opt/ros/jazzy` and the overlay, sets
`ISAACSIM_PATH` and `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, and reports the Isaac version.
`doctor` should end with `0 fail`; warnings about a missing GPU or Isaac are fine until you need
the simulator.

## 5. Check the description

```bash
xacro "$(ros2 pkg prefix ffw_description)/share/ffw_description/urdf/ffw_sg2_rev1_follower/ffw_sg2_follower.urdf.xacro" \
  model:=ffw_sg2_rev1_follower use_sim:=true > /tmp/ffw_sg2.urdf
ros2 launch ffw_description ffw_sg2_rev1.launch.py    # SG2 in RViz with joint sliders
```

The xacro reads `ffw_bringup`'s controller YAML, so `ffw_bringup` must be built for it to render.

The swerve controller plugin, which the simulator's Controller Manager will load, is registered in
the overlay:

```bash
ls "$(ros2 pkg prefix ffw_swerve_drive_controller)/share/ament_index/resource_index/controller_interface__pluginlib__plugin/"
# ffw_swerve_drive_controller
```

(`grep -r` does not find it: `--symlink-install` makes the index entries symlinks. Use `grep -R`.)

## Troubleshooting

| Symptom | Fix |
|---|---|
| `Could not find ... ament_cmake_vendor_package` building `osqp_eigen_vendor` | `rosdep install` did not run; see step 2 |
| `package 'ffw_bringup' not found` from xacro | build `ffw_bringup` (`./scripts/dev.sh build`) and re-source `env.sh` |
| `doctor`: `deps/<name> at X, deps.repos pins Y` | `./scripts/setup.sh --skip-apt` moves the checkout to the pin |
| `doctor`: submodule differs from recorded commit | `git submodule update --init` |
