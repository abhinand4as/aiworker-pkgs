# Getting started

From a clean machine to the SG2 standing in Isaac Sim with its controllers running, then
mapping and navigating the test arena, planning arm motions with MoveIt, and both together.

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
git clone --recurse-submodules https://github.com/abhinand4as/aiworker-pkgs.git && cd aiworker-pkgs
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

Builds our `ffw_isaac_*` packages and the upstream packages they use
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

## 6. Import the robot into USD (needs Isaac Sim 6.2.0)

```bash
ros2 run ffw_isaac_bringup import_robot
# [import_robot] importing into .../workspace/assets/usd/ffw_sg2_rev1_follower/<key12> ...
# [import_robot] done: .../<key12>/ffw_sg2.usd
ros2 run ffw_isaac_bringup import_robot    # again: "cache hit", instant
```

The first run starts Isaac headless (about 20 s) and ends with a drop test of the imported robot.
On failure the last lines name the log, `<key12>/import.log`. Details:
[`ffw_isaac_bringup` README, "Robot USD"](../../workspace/src/ffw_isaac_bringup/README.md#robot-usd).

## 7. Run the SG2 in Isaac Sim

```bash
source scripts/lib/env.sh       # in this terminal: Isaac must inherit system Jazzy + the overlay
ros2 launch ffw_isaac_bringup bringup.launch.py teleop:=true
```

Isaac opens with the SG2 in the test arena (the robot USD is imported first if it is missing or
stale), RViz shows the model and `/scan` outlining the walls, and after about 35 s:

```bash
ros2 control list_controllers   # in another sourced terminal: six controllers, all active
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.2}}'   # base drives forward
```

Drive with the keys in the teleop xterm (`u i o` / `j k l` / `m , .`; Shift for sideways). With
RViz's fixed frame `odom`, the amber `/scan` keeps outlining the arena while the robot moves.
`world:=empty` gives a bare ground plane; `spawn:=table` starts facing the table
([worlds](../../workspace/src/ffw_isaac_bringup/worlds/README.md)). If `/scan` stays empty,
check that `ros-jazzy-laser-filters` is installed (`./scripts/dev.sh doctor`).

`headless:=true` runs without the Isaac window, `teleop:=true` adds a keyboard teleop. Never press
Stop in the Isaac UI: it destroys the Controller Manager; stop the launch with Ctrl-C and start it
again. Arguments: [`ffw_isaac_bringup` README](../../workspace/src/ffw_isaac_bringup/README.md#bringuplaunchpy).

The control-backend gate (ADR-0001) and the driving and tracking suites run as tests:
`./scripts/dev.sh test-sim ffw_isaac_bringup`. What the simulated robot publishes, how well it
drives, tuning and troubleshooting: [isaac-sim.md](isaac-sim.md).

## 8. Map and navigate

```bash
./scripts/demos/mapping.sh        # Isaac + slam_toolbox + RViz + teleop: drive until the map closes
ros2 run ffw_isaac_navigation save_map      # in another sourced terminal: maps/test_arena.*
./scripts/demos/navigation.sh     # Isaac + AMCL on the committed map + Nav2: "Nav2 Goal" in RViz
```

A map of `test_arena` is already committed, so the navigation demo works without mapping first.
The SG2 strafes to goals beside it and passes the 1.2 m doorway. Walkthrough, the world-frame
convention of saved maps, tuning and troubleshooting:
[mapping-and-navigation.md](mapping-and-navigation.md).

## 9. Plan arm motions with MoveIt

```bash
./scripts/demos/moveit.sh                  # Isaac (robot at the table) + move_group + RViz
./scripts/demos/moveit.sh hardware:=mock   # the same without a simulator
```

In RViz's MotionPlanning panel pick a Planning Group (`arm_l`, `gripper_l`, `both_arms`, ...),
choose a Goal State (`ready`, `home`, `open`, `close`) or drag the marker, then Plan & Execute.
move_group starts once the controllers are active, about 35 s after launch. Walkthrough, measured
tracking and troubleshooting: [moveit.md](moveit.md).

## 10. Navigate and manipulate in one stack

```bash
./scripts/demos/nav-and-moveit.sh
```

One Isaac, AMCL + Nav2 and move_group, with one RViz holding the Nav2 panel and MotionPlanning.
Once move_group prints `You can start planning now!` (about 40 s):

1. "Nav2 Goal" in front of the table (x 3.1, y 2.5, facing +x; the `table` spawn pose). From the
   west room the SG2 passes the doorway and arrives in about a minute.
2. In the Views panel, load the saved `Table` view.
3. MotionPlanning: group `arm_l`, Goal State `ready`, Plan & Execute; then `gripper_l` `close` and
   `open`, or `both_arms`.

Plan arm motions while the base stands still: MoveIt plans in `base_link` and RViz draws it in
`map`. Measured on the dev machine (twice): goal reached 0.047-0.059 m and 0.004-0.031 rad from the
table pose by ground truth, then every MoveIt goal above `SUCCESS`.

## Troubleshooting

| Symptom | Fix |
|---|---|
| `Could not find ... ament_cmake_vendor_package` building `osqp_eigen_vendor` | `rosdep install` did not run; see step 2 |
| `package 'ffw_bringup' not found` from xacro | build `ffw_bringup` (`./scripts/dev.sh build`) and re-source `env.sh` |
| `doctor`: `deps/<name> at X, deps.repos pins Y` | `./scripts/setup.sh --skip-apt` moves the checkout to the pin |
| `import_robot`: `no Isaac Sim at ...` | set `ISAACSIM_PATH`, or source `scripts/lib/env.sh` |
| `import_robot`: `Isaac import failed; see .../import.log` | search the log for `Traceback`; `drop test failed` lists what the robot did wrong |
| `doctor`: submodule differs from recorded commit | `git submodule update --init` |
| `sim.launch.py`: `only 6.2.x is supported` | point `ISAACSIM_PATH` at Isaac Sim 6.2.0 |
| no `SIM READY`; `ROS2ControlManager setup failed` in the Isaac log | read the lines above it: `Failed to find root link` means the URDF pruning fix was not installed (`isaacsim.ros2.control` not 0.1.6?); a plugin load error means the terminal was not sourced with `env.sh` |
| spawners time out waiting for `/controller_manager` | Isaac still loading (first start can take a minute), or it was started from an unsourced shell |
| `swerve_drive_controller` fails to load | overlay not sourced in the launching terminal; `./scripts/dev.sh build` and re-source `env.sh` |
| everything stopped after pressing Stop in Isaac | expected; restart the launch |
