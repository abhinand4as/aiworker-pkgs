# aiworker-pkgs: Architecture

Status: design baseline, v0.2 (2026-12-07). Targets **Isaac Sim 6.2.0 only**.
Companion to [`implementation-plan.md`](implementation-plan.md). Decisions that are confirmed or
reversed during implementation are recorded as ADRs in `docs/decisions/`.

A public ROS 2 Jazzy workspace that runs the ROBOTIS AI Worker **FFW-SG2** (swerve base, lift,
two 7-DoF arms with RH-P12-RN-A grippers, 2-DoF head) in Isaac Sim, with mapping, navigation and
MoveIt 2 manipulation from RViz, and room to grow into further robotic applications. The ROBOTIS
packages are consumed unmodified as a git submodule; everything Isaac-specific lives in this
repository's own packages.

| Item | Value |
|---|---|
| OS | Ubuntu 24.04.5 LTS (noble) |
| ROS 2 | Jazzy, `/opt/ros/jazzy`, `ROS_DISTRO=jazzy` |
| Isaac Sim | **6.2.0** (Kit 110.4, Python 3.12), at `~/apps/robotics/isaacsim` (exported as `ISAACSIM_PATH`). No other version is supported. |
| Robot | `ffw_sg2_rev1_follower` from `ROBOTIS-GIT/ai_worker`, branch `jazzy` |
| Dev mode | Host install, no container. Docker/devcontainer is a later, optional addition. |
| Style reference | `Adyansh04/grove-g1` (layout, lint, tests, docs) |
| Related upstream | `ROBOTIS-GIT/cyclo_lab` (ROBOTIS's Isaac Lab project, also on Isaac Sim 6.2.0): reference for SG2 physics values |

---

## 1. Goals, non-goals, names

**Goals (v1)**

1. Isaac Sim bring-up of the SG2 equivalent to upstream's Gazebo bring-up
   (`ffw_bringup/launch/ffw_sg2_follower_ai_gazebo.launch.py`): same robot description, same
   `ros2_control` controllers (including `ffw_swerve_drive_controller`), same topics.
2. SLAM mapping (slam_toolbox), map-based localization (AMCL, omni motion model) and Nav2
   navigation that uses the swerve base holonomically.
3. MoveIt 2 planning and execution for both arms, grippers, head and lift from the RViz
   MotionPlanning panel, through the same `JointTrajectoryController`s the real robot uses.
4. Track ROBOTIS upstream with a submodule bump plus a test run, not a merge.

**Non-goals (v1)**: real-hardware bring-up from this repo (upstream already does it), Isaac Lab
RL/IL (that is `cyclo_lab`), leader-device teleoperation, perception pipelines, Newton physics,
Docker, any Isaac Sim version other than 6.2.0. Section 13 lists the seams left for these.

**Names**

- ROS package names must be lowercase with underscores (REP 144): `ffw_isaac_bringup`,
  `ffw_isaac_moveit_config`, `ffw_isaac_navigation`. The `ffw_` prefix matches upstream;
  `_isaac_` marks them as ours.
- Repository: `aiworker-pkgs` works. Alternatives: `aiworker-apps` (if real-robot use is expected
  later) or `aiworker-isaac` (if it stays simulation-only). This document says `aiworker-pkgs`.

---

## 2. Upstream baseline: what we reuse and what we replace

Facts below were read from `ai_worker` branch `jazzy` @ `6e9f531` (2026-12-01, package version
2.3.6). `main` is ROBOTIS's development branch and is merged into `jazzy` for releases.

### 2.1 SG2 as upstream describes it

| Aspect | Upstream source | Content |
|---|---|---|
| URDF entry | `ffw_description/urdf/ffw_sg2_rev1_follower/ffw_sg2_follower.urdf.xacro` | args `model`, `use_sim`, `use_mock_hardware`, `prefix`, `ros2_control_type` |
| ros2_control: body | `ros2_control/ffw_sg2_rev1_follower/ffw_sg2_follower.ros2_control.xacro` | system `ffw_sg2_follower`, 22 joints, command `position`, state `position/velocity/effort`: `arm_{l,r}_joint1..7`, `gripper_{l,r}_joint1`, `lift_joint`, `head_joint{1,2}`, `{left,right,rear}_wheel_steer` |
| ros2_control: base | `.../ffw_sg2_base.ros2_control.xacro` | system `ffw_sg2_base`, 3 joints, command `velocity`: `{left,right,rear}_wheel_drive`; plus Dynamixel `gpio` blocks (hardware only) |
| ros2_control: sensors | `.../ffw_sg2_sensor.ros2_control.xacro` | system `ffw_sg2_sensor` (IMU, LEDs); no `<hardware>` when `use_sim:=true` |
| Controllers | `ffw_bringup/config/ffw_sg2_rev1_follower/ffw_sg2_follower_ai_hardware_controller.yaml` | `update_rate: 100`; `arm_l/arm_r/head/lift_controller` (JTC: command `position`, state `position, velocity`, `allow_partial_joints_goal: true`), `joint_state_broadcaster`, `swerve_drive_controller`, `ffw_robot_manager`, `swerve_steering_initial_position_controller`. Every section is keyed `/**:` |
| Swerve controller | `ffw_swerve_drive_controller` (C++ pluginlib controller) | steering: command `position`, state `position, velocity`; wheels: command `velocity`, state `position, velocity`; wheel radius 0.0865 m; modules at x = [0.1371, 0.1371, -0.2899], y = [0.2554, -0.2554, 0]; subscribes `/cmd_vel` (`geometry_msgs/Twist`); publishes `/odom` and TF `odom -> base_link` |
| Grippers | `urdf/common/rh_p12_rn_a/` | `gripper_*_joint1` actuated; `joint2..4` are URDF `<mimic>` joints (multiplier 1) |
| Sensors | URDF + `ffw_description/gazebo/.../ffw_sg2_follower.gazebo.xacro` | two 2D lidars (`lidar_l_link`, `lidar_r_link`; 270 deg, 720 samples, 0.05-20 m, 10 Hz; real units are LakiBeam1), `imu_link`, ZED Mini on the head, RealSense D405 on each wrist |
| Gazebo glue | `ffw_bringup/launch/ffw_sg2_follower_ai_gazebo.launch.py` | spawn, `ros_gz_bridge` (`/clock`, `/scan_left`, `/scan_right`), `dual_laser_merger` -> `/scan` in `base_link`, spawner chain |
| MoveIt | `ffw_moveit_config` (`config/sg2/robot.srdf`, `config/common/*`) | groups `arm_l`, `arm_r`, `head`, `lift`; KDL; OMPL/Pilz/CHOMP; wheel joints passive |
| Navigation | `ffw_navigation` | slam_toolbox sync, AMCL, Nav2 (RPP default, an MPPI Omni variant) |
| Build deps | `ai_worker_ci.repos` | `dynamixel_hardware_interface`, `robotis_hand`, `robotis_interfaces`, `cyclo_control` (all `main`) |

Base geometry: the base mesh spans x -0.403..0.225 m, y -0.301..0.301 m, and its lowest vertex is
only **5 mm** above the ground; wheels (r = 0.0865 m) touch z = 0. The base collider is therefore a
ground-contact risk in PhysX (section 12).

### 2.2 What `cyclo_lab` tells us (Isaac Sim 6.2.0, ROBOTIS)

`cyclo_lab` ships a tuned `FFW_SG2.usd` and `assets/robots/FFW_SG2.py`. We do not depend on it at
runtime, but its values seed ours:

- **Gripper mimic under PhysX**: follower joints `gripper_*_joint{2,3,4}` carry
  `physxMimicJoint:rotX:referenceJoint = gripper_*_joint1`, `gearing = -1.0`,
  `naturalFrequency = 1500`, `dampingRatio = 5`. This confirms the PhysX sign convention for a
  URDF multiplier of 1 (gearing = -multiplier).
- **Actuator gains** (Isaac Lab SI, per radian): steering 10000/100, wheel drive 0/40 (velocity),
  lift 10000/100, arm DY-80 600/30, DY-70 600/20, wrist DP-42 200/3, gripper 100/4, head 150/3.
- **Articulation**: 32 position / 1 velocity solver iterations.
- cyclo_lab bridges to ROS through its own Zenoh topic bridge; we do not reuse that, because the
  goal here is the standard ROS 2 / `ros2_control` stack upstream uses.

### 2.3 Gazebo-to-Isaac mapping

| Gazebo piece | Isaac Sim 6.2 replacement | Owner |
|---|---|---|
| `gz_ros2_control` plugin (controller manager inside gz) | **`isaacsim.ros2.control`**: the `ROS2ControlManager` OmniGraph node runs a Controller Manager *inside Isaac*, stepped by physics, loading the same controller YAML | `ffw_isaac_bringup` |
| `ros_gz_sim create` from `/robot_description` | Offline URDF -> USD import (URDF Importer 3.x), cached, referenced into the stage at start | `ffw_isaac_bringup` |
| `.gazebo.xacro` sensors | RTX 2D lidars, IMU, optional cameras authored by the sim app on imported link prims | `ffw_isaac_bringup` |
| `ros_gz_bridge` (`/clock`, scans) | Isaac ROS 2 bridge OmniGraph nodes, built from Python | `ffw_isaac_bringup` |
| `worlds/*.sdf` | `worlds/*.usda` (committed, primitive-only) plus optional NVIDIA asset-server environments | `ffw_isaac_bringup` |
| `dual_laser_merger` | unchanged, same parameters | `ffw_isaac_bringup` launch |
| `ffw_navigation` configs | own copies tuned for the sim (omni MPPI, omni AMCL, `use_sim_time: true`) | `ffw_isaac_navigation` |
| `ffw_moveit_config` | own MoveIt config seeded from upstream SG2 files, extended | `ffw_isaac_moveit_config` |

### 2.4 Why the in-process controller manager

`isaacsim.ros2.control` (new in 6.1, present in 6.2) runs the Controller Manager's
read/update/write cycle from the physics step, at the YAML `update_rate`, capped at the physics
rate. Compared with exchanging `JointState` messages with an external `ros2_control_node`:

- control and physics are **synchronous**: no command latency, no drift when the sim runs slower
  than real time (RTF < 1);
- it reads the **same controller YAML** a real robot's `ros2_control_node` would get;
- the hardware interface is **synthesised from the USD stage**: every joint with a drive offers
  `position`, `velocity` and `effort` commands (the claimed one is selected at activation, with the
  authored gains for that mode), mimic followers offer state only. The gains must suit each
  controller's interface (stiffness > 0 for `position`, damping only for `velocity`), which maps
  onto the SG2 (steering and arms position, wheels velocity). Verified on 6.2.0 (Phase 4, G2);
- PhysX mimic followers are reported in `/joint_states` and are not separately commandable, which
  is exactly the gripper's contract;
- the `ros2 control` CLI works against it (`/controller_manager`).

The documentation did not say whether **third-party pluginlib controllers** from a sourced
workspace load; it only shows `ros2_controllers` types. The Phase 4 gate settled it:
`ffw_swerve_drive_controller` loads and drives the base
([ADR-0001](decisions/0001-control-backend.md)), after two workarounds for Isaac 6.2.0 described
in 7.1.5. Appendix A (topic-based `ros2_control_node`) stays documented as the fallback.

---

## 3. System overview

```mermaid
flowchart LR
  subgraph ISAAC["Isaac Sim 6.2 process  (python.sh sim_app.py, ROS + overlay sourced)"]
    PHYS["PhysX articulation<br/>ffw_sg2 USD"]
    subgraph CMG["ROS2ControlManager (isaacsim.ros2.control)"]
      JSB["joint_state_broadcaster"]
      JTC["arm_l / arm_r / head / lift<br/>JointTrajectoryController"]
      SW["swerve_drive_controller<br/>(ffw_swerve_drive_controller)"]
    end
    G_CLK["clock graph"]
    G_LID["2x RTX 2D lidar"]
    G_IMU["IMU"]
    G_GT["ground-truth odom (debug)"]
    G_CAM["cameras (opt-in)"]
  end

  subgraph ROS["ROS 2 Jazzy processes  (use_sim_time: true)"]
    RSP["robot_state_publisher"]
    SP["spawners"]
    MRG["dual_laser_merger"]
    SLAM["slam_toolbox / AMCL+map_server"]
    NAV["Nav2 (MPPI Omni)"]
    MG["move_group"]
    RVIZ["RViz2"]
  end

  CMG <-- "read/write every Nth physics step" --> PHYS
  G_CLK -- "/clock" --> ROS
  SP -- "load/activate" --> CMG
  JSB -- "/joint_states" --> RSP
  JSB -- "/joint_states" --> MG
  SW -- "/odom, TF odom->base_link" --> NAV
  G_LID -- "/scan_left, /scan_right<br/>(full turn, cropped by laser_filters)" --> MRG
  MRG -- "/scan" --> SLAM & NAV
  G_IMU -- "/imu" --> ROS
  SLAM -- "TF map->odom, /map" --> NAV
  NAV -- "/cmd_vel (Twist)" --> SW
  MG -- "FollowJointTrajectory" --> JTC
  RVIZ --- MG & NAV
```

Everything outside the Isaac box is the same graph the real robot runs. The controllers inside
the box are the same plugins with the same YAML. Anything built on top should move to Gazebo or
the real robot by swapping only the bottom layer.

### 3.1 Ownership rules (invariants)

These hold in every launch configuration and are asserted by tests where possible.

1. **Clock**: only Isaac publishes `/clock`. Every ROS node in this repo, and the in-process
   Controller Manager (`useSimTime: true`), runs on sim time.
2. **Joint commands**: only controllers loaded in the Controller Manager command joints. Isaac
   scripts never set joint targets. (In Appendix A mode the same holds for `ros2_control_node`.)
3. **One controller per joint**: each joint is claimed by exactly one active controller, as
   upstream defines them. `swerve_steering_initial_position_controller` and `ffw_robot_manager`
   are never spawned.
4. **Joint states**: `/joint_states` comes only from `joint_state_broadcaster`.
5. **TF**: `robot_state_publisher` owns all robot-internal links; `swerve_drive_controller` owns
   `odom -> base_link`; exactly one of slam_toolbox or AMCL owns `map -> odom`. Isaac's own graphs
   publish **no** TF; ground truth goes out as `nav_msgs/Odometry` on `/isaac/ground_truth/odom`.
6. **Robot description**: only `robot_state_publisher` publishes `/robot_description` (the
   upstream URDF). The `ROS2ControlManager` runs with `publishRobotDescription: false`.
7. **Velocity commands**: `/cmd_vel` has one writer at a time (Nav2's velocity smoother or teleop).
8. **Upstream is read-only**: no file under `workspace/src/ai_worker` is edited. Differences are
   applied at launch time (section 6.2) or live in our packages.
9. **Isaac process lifetime = controller lifetime**: pressing Stop in the Isaac UI tears the
   Controller Manager down. The supported way to reset is to restart the launch; the README and
   the sim app's startup log say so.

---

## 4. Repository layout

Mirrors grove-g1: a repo root for tooling and docs, a colcon workspace under `workspace/`,
packages under `workspace/src/`, shared CMake under `workspace/cmake/`.

```text
aiworker-pkgs/
├── README.md                     overview, demos, quick start
├── CLAUDE.md                     working rules for Claude Code
├── LICENSE                       Apache-2.0 (same as ai_worker)
├── CHANGELOG.md
├── .gitmodules                   ai_worker submodule
├── .gitignore
├── .clang-format  .clang-tidy  .clangd  ruff.toml      (from grove-g1, prefixes adapted)
├── .github/
│   ├── workflows/ci.yml          build + non-simulator tests + lint in the CI image
│   ├── ci/Dockerfile             CI image: ros:jazzy + setup.sh's dependencies (GHCR)
│   ├── pull_request_template.md
│   └── ISSUE_TEMPLATE/bug_report.yml
├── .vscode/                      settings, tasks (build/test/lint), extensions
├── docs/
│   ├── architecture.md           this file
│   ├── implementation-plan.md
│   ├── decisions/                ADRs: 0001-control-backend.md, ...
│   ├── guides/
│   │   ├── getting-started.md    host setup, build, first launch
│   │   ├── isaac-sim.md          environment, USD import, worlds, troubleshooting
│   │   ├── mapping-and-navigation.md
│   │   ├── moveit.md
│   │   └── upstream-sync.md
│   └── media/                    architecture.{dot,svg} (README diagram; dot source)
├── scripts/
│   ├── README.md
│   ├── setup.sh                  apt + rosdep + vcs import (idempotent)
│   ├── dev.sh                    build | test | test-sim | lint | format | clean | doctor
│   ├── sync-upstream.sh          bump ai_worker, regenerate deps.repos, rebuild, retest
│   ├── lib/env.sh                ISAACSIM_PATH, ROS + overlay sourcing, RMW checks
│   └── demos/{mapping,navigation,moveit,nav-and-moveit}.sh   one ros2 launch each
└── workspace/
    ├── cmake/aiw_common.cmake    aiw_target_defaults(), aiw_add_lint_tests()
    ├── deps.repos                ai_worker's own deps, pinned to SHAs (vcs import)
    ├── assets/                   (gitignored) generated USD, downloaded environments
    └── src/
        ├── ai_worker/            git submodule -> ROBOTIS-GIT/ai_worker (branch jazzy)
        ├── deps/                 (gitignored) vcs import target for deps.repos
        ├── ffw_isaac_bringup/
        ├── ffw_isaac_navigation/
        └── ffw_isaac_moveit_config/
```

Dependency direction between our packages (no cycles):

```mermaid
flowchart BT
  BR["ffw_isaac_bringup"] --> UP["ai_worker: ffw_description, ffw_bringup,<br/>ffw_swerve_drive_controller"]
  NAV["ffw_isaac_navigation"] --> BR
  MOV["ffw_isaac_moveit_config"] --> BR
  MOV --> UP
  APPS["future: ffw_isaac_&lt;app&gt;"] -.-> NAV & MOV
```

`ffw_isaac_bringup` never depends on navigation or MoveIt. Each of those ships a `*_sim.launch.py`
that includes bring-up; combined runs are driven from `scripts/demos/` until a first application
package exists to own them.

---

## 5. Build and runtime environment

- **Underlay**: `/opt/ros/jazzy`. **Overlay**: `workspace/install`.
- **Upstream deps**: `workspace/deps.repos` mirrors `ai_worker/ai_worker_ci.repos` with each entry
  pinned to a SHA, imported into `workspace/src/deps/` (gitignored).
- **apt extras** not declared by upstream's `package.xml` but needed:
  `ros-jazzy-realsense2-description` (the follower xacro includes `_d405.urdf.xacro`),
  `ros-jazzy-dual-laser-merger`, `ros-jazzy-laser-filters` (270 deg crop, ADR-0002), `ros-jazzy-ros2-control`, `ros-jazzy-ros2-controllers`,
  `ros-jazzy-navigation2`, `ros-jazzy-nav2-bringup`, `ros-jazzy-slam-toolbox`, `ros-jazzy-moveit`,
  `ros-jazzy-teleop-twist-keyboard`, `python3-vcstool`, `pipx`, `clang-format`, `tmux`. ruff has no apt
  package on noble: `pipx install` at the version pinned in `scripts/lib/deps.sh`.
- **Build scope**: `colcon build --symlink-install --packages-up-to ffw_isaac_bringup
  ffw_isaac_navigation ffw_isaac_moveit_config`. Upstream packages that fail on this host and are
  not needed go in `scripts/dev.sh`'s skip list with a reason.

**The Isaac process environment matters.** Isaac 6.2's launcher uses its *bundled* ROS 2 Jazzy
libraries when started from a terminal without ROS sourced, and keeps the caller's environment
when ROS is sourced. Because the in-process Controller Manager must load
`ffw_swerve_drive_controller` (built by us against `/opt/ros/jazzy`) through pluginlib, the sim app
is always started with:

```bash
source /opt/ros/jazzy/setup.bash          # system Jazzy, Python 3.12 on noble
source workspace/install/setup.bash       # our overlay: ffw_swerve_drive_controller, ffw_description
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
$ISAACSIM_PATH/python.sh <share>/isaac/sim_app.py ...
```

`sim.launch.py` inherits exactly this environment from the shell that runs `ros2 launch`, so one
sourced terminal runs everything. `scripts/lib/env.sh` and `dev.sh doctor` check it. Whether the
extension's Controller Manager then links cleanly against the system `rclcpp`/`pluginlib` is part of
the Phase 4 gate (risk R2).

- **RMW**: Fast DDS (`rmw_fastrtps_cpp`), single machine. Do not use `rmw_zenoh_cpp` here
  (upstream's robot Docker image uses it; Isaac's Linux docs use Fast DDS throughout).
- **Domain**: default `ROS_DOMAIN_ID=0`, overridable. Optional
  `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` on shared networks.
- **Reference repo for Isaac's ROS 2 examples**: `isaac-sim/IsaacSim-ros_workspaces`, branch
  `IsaacSim-6.2.0` (not the default branch), cloned outside this repo. Its
  `isaac_ros2_control_demo` (`ur10_in_process.launch.py`) and Isaac's
  `standalone_examples/api/isaacsim.ros2.control/` (`ur10_ros2_control_demo.py`,
  `ros2_control_smoke_test.py`) are the templates for our sim app's control setup.

---

## 6. Upstream integration strategy

### 6.1 Submodule

```text
[submodule "workspace/src/ai_worker"]
    path   = workspace/src/ai_worker
    url    = https://github.com/ROBOTIS-GIT/ai_worker.git
    branch = jazzy
```

Pinned to a commit like any submodule. Switching to `main` for a preview is a one-line change in
`.gitmodules` plus a sync.

### 6.2 "Adapt at launch, never fork"

Upstream's xacros know Gazebo and real hardware, not Isaac. Rather than copy the SG2 xacro, we
**render the upstream URDF and transform the XML** in a small, pure-Python, unit-tested module,
producing a variant per consumer:

```text
xacro ffw_sg2_follower.urdf.xacro model:=ffw_sg2_rev1_follower use_sim:=true
        │
        ▼
ffw_isaac_bringup.description
  ├── for_rsp(urdf)     drop <gazebo>, <transmission>; keep everything else
  │                     → robot_state_publisher, MoveIt (identical geometry everywhere)
  ├── for_import(urdf)  also drop all <ros2_control>; resolve package:// to absolute paths
  │                     → Isaac URDF importer (6.1+ resolves package URIs itself; we still
  │                       resolve, so the import does not depend on the Isaac process's env)
  ├── for_mock(urdf)    <hardware> of ffw_sg2_follower / ffw_sg2_base → mock_components/GenericSystem,
  │                     drop gpio and ffw_sg2_sensor  → ros2_control_node in CI (no simulator);
  │                     RSP publishes it in mock mode, since Jazzy's controller manager reads its
  │                     URDF only from /robot_description (links and joints equal for_rsp's)
  └── validate(urdf, variant)   joint set and interfaces equal robot_spec, else raise with a diff
```

Controller parameters follow the same rule. The in-process Controller Manager takes **one** YAML
path (`controllerConfig`), so `ffw_isaac_bringup.controllers.merge()` deep-merges **upstream's
controller YAML first, then our overlay** (`config/controllers_isaac.yaml`) and writes the result
to a per-run file (`$XDG_RUNTIME_DIR/aiw/<launch-id>/controllers.yaml`) that `sim.launch.py` passes
to the sim app. Every value we did not name still comes from ROBOTIS; every value we did name
carries a comment saying why.

### 6.3 Sync procedure and drift detection

`scripts/sync-upstream.sh [<ref>]` (default: tip of `jazzy`):

1. `git -C workspace/src/ai_worker fetch && checkout <ref>`.
2. Rebuild `workspace/deps.repos` from upstream's `ai_worker_ci.repos`, resolving each `version`
   to a SHA with `git ls-remote`.
3. `vcs import`, `rosdep install`, `colcon build`.
4. Run the non-simulator tests. The **contract tests** (section 11) fail loudly when upstream
   renames a joint, changes swerve geometry, adds a controller or changes interfaces.
5. The robot USD regenerates on next launch (cache key = hash of the import URDF).
6. Run simulator suites locally; commit as `build(ai_worker): move to <short-sha> (<version>)`.

---

## 7. Package designs

### 7.1 `ffw_isaac_bringup`

`ament_cmake` + `ament_cmake_python`. Owns the description variants, controller YAML merge, the
USD pipeline, the Isaac Sim application, the ROS-side launch and the test worlds.

```text
ffw_isaac_bringup/
├── CMakeLists.txt  package.xml  README.md
├── ffw_isaac_bringup/            pure Python (importable by ROS python AND Isaac python)
│   ├── __init__.py
│   ├── robot_spec.py             SG2 joint groups, mimic joints, frames, expected interfaces
│   ├── description.py            render_xacro, for_rsp, for_import, for_mock, validate
│   ├── controllers.py            merge(upstream, overlay) -> per-run YAML; spawn list
│   ├── gains.py                  YAML -> per-joint USD drive params; rad<->deg; interface class
│   ├── sensors_spec.py           lidar/IMU/camera specs, validated against URDF links
│   ├── usd_cache.py              cache key (sha256 of import URDF + meshes + importer version +
│   │                             import script + physics.yaml asset section), layout, manifest
│   ├── robot_usd.py              ROS side of the import: cache lookup, runs isaac/import_robot.py
│   ├── spawn.py                  spawn.yaml: base pose and initial joints per world, validated
│   └── urdf_tree.py              corrected URDF pruning installed into isaacsim.ros2.control
├── isaac/                        runs ONLY inside $ISAACSIM_PATH/python.sh
│   ├── sim_app.py                entry point: SimulationApp, stage, robot, graphs, loop
│   ├── import_robot.py           URDF -> USD, post-import fixes (mimic, colliders, materials)
│   ├── isaac_api.py              every Isaac API touch-point in one module
│   ├── node_types.py             OmniGraph node type ids, verified against the registry at start
│   ├── control.py                ROS2ControlManager setup (targetPrim, controllerConfig, ...)
│   ├── graphs.py                 clock / imu / ground-truth graphs (og.Controller.edit)
│   └── sensors.py                RTX 2D lidars, IMU, cameras
├── launch/
│   ├── sim.launch.py             Isaac Sim process (+ controllers YAML merge, USD cache check)
│   ├── robot.launch.py           RSP, spawner chain, laser merger, (teleop);
│   │                             hardware:=mock adds ros2_control_node + mock components
│   ├── bringup.launch.py         sim + robot + optional rviz  (the entry point)
│   └── rviz.launch.py
├── config/
│   ├── controllers_isaac.yaml    overlay on upstream controller YAML
│   ├── isaac/
│   │   ├── physics.yaml          dt, solver iterations, gravity, ground material, mimic params
│   │   ├── drive_gains.yaml      per-joint-group stiffness/damping/max force/max velocity
│   │   ├── sensors.yaml          lidar (fov, samples, range, rate, noise), imu, cameras
│   │   └── spawn.yaml            base pose and initial joint positions per world
│   └── rviz/bringup.rviz
├── worlds/
│   ├── empty.usda                ground plane + light (smoke tests)
│   ├── test_arena.usda           ~12 x 10 m, walls, doorway, obstacles, table with objects
│   └── README.md
├── tools/build_test_arena.py     generates test_arena.usda as text (CI regenerates and compares)
├── scripts/
│   ├── import_robot              wrapper -> python.sh isaac/import_robot.py
│   └── wait_for_sim.py           exits 0 once /clock advances and /controller_manager answers
└── test/                         see section 11
```

#### 7.1.1 Robot USD pipeline (offline, cached)

- Input: `description.for_import()` output.
- Importer: URDF Importer 3.11.12 Python API (`isaacsim.asset.importer.urdf`, `URDFImporter` +
  `URDFImporterConfig`), loaded from the extension's `pip_prebundle` on the installed 6.2.0 (only
  the asset transformer moved to the `isaacsim-asset` wheel). `fix_base=False` (mobile robot),
  `merge_fixed_joints=False` (sensor and end-effector frames must survive as prims), explicit
  `usd_path` (`<entry>/import/`). The output is a layered package whose physics sits in a
  `Physics` variant set with no default selection; our `ffw_sg2.usd` references it, selects
  `physx`, and holds every fix as an override, so the importer's files are never edited.
  The importer does **not** write `isaac:sourceUrdf`, and the Controller Manager reads that key
  from the stage's root layer only (as a sensor/hardware overlay): we write it on `ffw_sg2.usd`
  for when that file is opened as the stage. The sim app leaves `urdfPath` empty: the overlay
  only splices `<sensor>` blocks, which the SG2 does not use (7.1.5).
- Post-import fixes, each checked after authoring and recorded in `manifest.json`
  (plan Phase 3; `isaac/import_robot.py` has the exploration notes):
  1. **Mimic joints**: 6.x imports author `NewtonMimicAPI` only. For PhysX, author
     `PhysxMimicJointAPI` (`rotX`) on `gripper_{l,r}_joint{2,3,4}` with reference `joint1`,
     `gearing = -multiplier` (= -1), `naturalFrequency = 1500`, `dampingRatio = 5` (cyclo_lab's
     values). Leave `NewtonMimicAPI` in place; it is harmless under PhysX.
  2. **Base collider**: the importer collides `base_link` as one convex hull of the base
     assembly, whose floor is the mesh's 5 mm vertex. If that floor is below
     `physics.yaml` `min_clearance_m` (0.03 m) or the drop test finds a base contact, the
     collision-only instance is deactivated and one box over the same footprint, floor at 0.03 m,
     replaces it (measured at ai_worker 6e9f531: always replaced).
  3. **Wheel colliders and material**: each wheel's flat 5 cm collision cylinder is replaced by a
     sphere of the same radius on the axle (`physics.yaml` `wheel_collider`; the cylinder scrubbed
     and turned the base ~11 % short in place, Phase 5), with a high-friction material.
  4. **Articulation**: root on `base_link`, self-collision off, solver iterations 32/1, sleep
     threshold 0 (`PhysxArticulationAPI`, which importer 3.10+ no longer authors).
  5. **Drop test** (a check, not a fix): on a throwaway stage the robot stands on a ground plane,
     held by `drive_gains.yaml`, with each gripper leader sent to 0.5 rad; it must end on three
     wheels with base_link clear and the followers within 0.05 rad of their leader. A wrong mimic
     sign fails it (leaders stall at 0.22 rad).
- Output: `workspace/assets/usd/ffw_sg2_rev1_follower/<cache-key>/ffw_sg2.usd` + `current` symlink.
  `sim.launch.py` recomputes the key; `regenerate_usd:=auto` (default) re-imports when stale.
  `robot_usd:=<path>` loads another USD instead (e.g. cyclo_lab's `FFW_SG2.usd`), for diagnosis
  only, never in tests or demos (plan Phase 3 [DECIDE], 2026-12-07: yes).
- **Drive gains are applied by the sim app before Play** from `drive_gains.yaml`, never baked into
  the USD. They do double duty: physics tuning *and* interface selection for the Controller
  Manager (stiffness > 0 -> position; stiffness = 0 and damping > 0 -> velocity). `gains.py`
  converts the YAML's per-radian SI values to USD's per-degree angular units; a unit test pins it.

#### 7.1.2 Isaac Sim application (`isaac/sim_app.py`)

Standalone `SimulationApp`, launched by `sim.launch.py` via `ExecuteProcess`
(`$ISAACSIM_PATH/python.sh <share>/isaac/sim_app.py --world ... --robot-usd ... --controllers ...`).

1. Create `SimulationApp` (headless or GUI). Pass
   `--/persistent/app/viewport/Viewport0/scene/cameras/visible=false` (6.2 known issue: camera
   gizmos can block RTX sensor rendering). Enable `isaacsim.ros2.{core,bridge,nodes,control}`,
   check node type ids, load the Controller Manager backend and move Isaac's bundled ROS
   prefixes behind the sourced ones; install the URDF pruning fix (7.1.5).
2. Open the world; set the physics scene from `physics.yaml` (start: 200 Hz, 32/1 iterations).
3. Reference the robot USD at `/World/ffw_sg2`; set spawn pose and initial joint positions;
   apply drive gains.
4. Author sensors (7.1.3); build the clock / IMU / ground-truth graphs (7.1.4).
5. Set up the `ROS2ControlManager` (7.1.5) with the merged controller YAML.
6. Play; step with `simulation_app.update()`; log `SIM READY` once the manager node reports
   itself configured (an in-process rclpy client cannot reach the manager with system rclpy;
   external clients can); write `sim_status.json` (sim time, loaded controller libraries; ground
   truth goes out on `/isaac/ground_truth/odom` instead); exit cleanly on SIGINT/SIGTERM. `python.sh` does not `exec`, so the app also asks
   for SIGTERM when its bash parent dies, and never outlives its launch.

All Isaac calls go through `isaac_api.py`; OmniGraph node type ids live in `node_types.py` and are
checked against the registry at start-up (unknown id -> fail with near matches). Isaac moves nodes
between extensions across releases, and the documentation does not give every type id.

#### 7.1.3 Sensors

| Sensor | Isaac implementation | ROS topic / frame | Notes |
|---|---|---|---|
| Left/right 2D lidar | RTX Lidar, single-beam rotary profile scanning a full turn (`sensors_spec.py`), prims under `lidar_l_link` / `lidar_r_link`; *ROS2 RTX Lidar Helper* `type=laser_scan` on `/isaac/scan_{left,right}_full`; a `laser_filters` chain per lidar crops to 270 deg | `/scan_left` `lidar_l_link`, `/scan_right` `lidar_r_link` | 270 deg (721 beams at 0.375 deg), 0.05-20 m, 10 Hz (`omni:sensor:tickRate`), 0.01 m noise. Full turn + ROS crop because Isaac 6.2.0 publishes nothing from a partial rotary window ([ADR-0002](decisions/0002-lidar-fov-crop.md)) |
| Merged scan | `dual_laser_merger` (ROS) | `/scan` in `base_link` | upstream Gazebo parameters |
| IMU | Isaac IMU sensor (`IsaacImuSensor`) under `imu_link` + *Isaac Read IMU* -> *ROS2 Publish Imu* graph | `/imu` `imu_link` | 200 Hz, gravity included; `imu_link` is massless, so it measures `base_link` at that offset |
| Ground truth | *Isaac Compute Odometry* + *ROS2 Publish Odometry*, no TF | `/isaac/ground_truth/odom` | tests only |
| Head RGB-D (opt-in) | camera on ZED Mini left optical frame + *ROS2 Camera Helper* | mirror real-robot topic names | `cameras:=true` |
| Wrist RGB-D (opt-in) | cameras on D405 optical frames | mirror real-robot topic names | `cameras:=true` |

The IMU is published by a graph rather than through the Controller Manager's sensor interface:
upstream spawns no IMU broadcaster in simulation, and keeping it outside `ros2_control` means the
overlay URDF needs no `<sensor>` blocks.

#### 7.1.4 OmniGraphs

| Graph | Tick | Nodes (display names) | Output |
|---|---|---|---|
| `clock` | physics step | Isaac Read Simulation Time -> ROS2 Publish Clock | `/clock` (200 Hz, so controller stamps are not quantised to app frames) |
| `ros2_control` | playback tick | On Playback Tick -> ROS2ControlManager | controllers, `/joint_states`, `/odom`, TF `odom->base_link` |
| `imu` | physics step | Isaac Read IMU -> ROS2 Publish Imu | `/imu` |
| `gt_odom` | physics step | Isaac Compute Odometry -> ROS2 Publish Odometry | `/isaac/ground_truth/odom` |
| `lidar_left`, `lidar_right` | render (playback tick) | On Playback Tick -> Isaac Run One Simulation Frame -> Isaac Create Render Product -> ROS2 RTX Lidar Helper (as Isaac's own ROS 2 lidar menu builds it) | `/isaac/scan_{left,right}_full` |

All graphs are built in Python with `og.Controller.edit`, so they are reviewable in diffs. Graphs
ticked by *On Physics Step* must use the on-demand pipeline stage, or the node never fires
(verified on Isaac Sim 6.2.0). `gt_odom` reports the pose relative to the spawn pose, where
`swerve_drive_controller` also starts `/odom`, so its frame is labelled `odom` and RViz overlays
the two; it is still not TF.

#### 7.1.5 Controller Manager setup (`isaac/control.py`)

| `ROS2ControlManager` input | Value | Why |
|---|---|---|
| `targetPrim` | articulation root of `/World/ffw_sg2` | one manager per articulation |
| `controllerConfig` | merged per-run YAML (6.2) | upstream controllers + our overlay |
| `urdfPath` | `""` (the fallback, `isaac:sourceUrdf` on the stage's root layer, is the world's: unset) | overlay only contributes `<sensor>` blocks and extra hardware params; we need neither |
| `namespace` | `""` | upstream topics are global |
| `publishRobotDescription` | `false` | invariant 6: RSP owns `/robot_description` |
| `useSimTime` | `true` | invariant 1 |

The manager is created on the first physics tick after Play. Controllers are loaded and activated
from ROS by spawners (7.1.6), as on the real robot. A setup error is latched until Stop/Play, which
in our launch means restarting.

Upstream YAML keys every section with `/**:`; the manager gets the file as `--params-file`, and
the wildcard applies (gate G3), so `controllers.merge()` keeps the keys as upstream wrote them.

Two workarounds for Isaac 6.2.0 (`isaacsim.ros2.control` 0.1.6), both measured in the Phase 4
spike and both in `isaac/` ([ADR-0001](decisions/0001-control-backend.md)):

- **Prefix order.** Loading the backend prepends Isaac's bundled `isaacsim.ros2.{control,core}/jazzy`
  to `AMENT_PREFIX_PATH`. pluginlib then loads Isaac's builds of the broadcaster and JTC next to
  the system manager, and its sdformat URDF plugin, which cannot load (`libtinyxml2.so.9`), so no
  URDF parses. `isaac_api.prefer_sourced_ros()` moves those prefixes last after loading the
  backend; the `IsaacSimSystem` plugin, only in Isaac's prefix, is still found.
- **URDF pruning.** `urdf_synth._prune_to_control_tree` drops the fixed joints mounting the
  grippers, leaving three roots. `control.install_urdf_prune_fix()` swaps in
  `ffw_isaac_bringup/urdf_tree.py` for exactly version 0.1.6.

Mimic followers carry `PhysxMimicJointAPI` and the importer's zero-gain drive; `IsaacSimSystem`
warns that they have no position drive, and they track their leader through PhysX anyway (G7).

#### 7.1.6 Launch sequence

```mermaid
sequenceDiagram
  participant L as bringup.launch.py
  participant I as Isaac (sim.launch.py)
  participant W as wait_for_sim
  participant R as robot_state_publisher
  participant S as spawners
  L->>L: merge controller YAML, check USD cache
  L->>I: start (world, robot USD, controllers YAML, headless)
  L->>R: start with description.for_rsp()
  L->>W: start
  I-->>W: /clock advancing, /controller_manager services up
  W->>L: exit 0
  L->>S: joint_state_broadcaster
  S->>S: on success: arm_l, arm_r, head, lift, swerve_drive_controller
  L->>L: dual_laser_merger, (rviz), (teleop)
```

Because the Controller Manager reads joint states from physics before any controller activates,
the JTCs hold the robot's actual pose on activation; no "snap to zero" ordering problem exists.
Spawner steps use upstream's `start_after_success` helper from `ffw_bringup.launch_utils`.

Launch arguments (entry point `bringup.launch.py`):

| Arg | Default | Meaning |
|---|---|---|
| `world` | `test_arena` | name in `worlds/` (`test_arena`, `empty`), a USD path, or a URL (asset-server environments) |
| `spawn` | `default` | preset in `spawn.yaml` for the world (`test_arena`: `default`, `table`) |
| `headless` | `false` | Isaac without UI (RTX sensors still render) |
| `rviz` | `true` | RViz with `bringup.rviz` |
| `cameras` | `false` | camera sensors and publishers (accepted; not simulated until backlog 1) |
| `hardware` | `isaac` | `isaac` (in-process control) or `mock` (no simulator; CI and quick checks) |
| `regenerate_usd` | `auto` | `auto`, `always`, `never` |
| `teleop` | `false` | `teleop_twist_keyboard` in an xterm for `/cmd_vel` |
| `spawn_x/y/yaw` | from `spawn.yaml` | base pose override |
| `robot_usd` | `""` | another robot USD, diagnosis only |
| `allow_untested_isaac` | `false` | start an Isaac other than 6.2.x |
| `run_dir` | `""` | per-run directory (controllers YAML, `sim_status.json`) |

### 7.2 `ffw_isaac_navigation`

`ament_cmake`: configuration and launch, plus a small Python package that prepares parameter
files and builds the nodes, so every launch file starts the stack the same way.

```text
ffw_isaac_navigation/
├── ffw_isaac_navigation/
│   ├── nav_params.py             overrides, sim-time check, map lookup, world-frame map origin
│   ├── stack.py                  the nodes: slam, localization, nav2, wait_for_robot, rviz
│   └── launching.py              launch-argument parsing, spawn pose (via ffw_isaac_bringup)
├── launch/
│   ├── slam.launch.py            slam_toolbox online async, mapping mode
│   ├── localization.launch.py    map_server + AMCL against maps/<world>.yaml or map:=
│   ├── nav2.launch.py            planner, controller, smoother, velocity_smoother, behaviors,
│   │                             bt_navigator, waypoint_follower, lifecycle
│   ├── nav_stack.launch.py       mode:=mapping|localization [+ nav:=true]  (no simulator)
│   └── nav_sim.launch.py         ffw_isaac_bringup bringup + nav_stack + rviz   (entry point)
├── config/
│   ├── slam_mapping.yaml
│   ├── localization.yaml         AMCL robot_model_type: nav2_amcl::OmniMotionModel
│   ├── nav2_params.yaml          MPPI motion_model: Omni, footprint polygon, costmaps on /scan
│   └── rviz/navigation.rviz
├── maps/                         one map per committed world (test_arena.{pgm,yaml}) + README
├── scripts/save_map, scripts/wait_for_robot.py
└── test/
```

- **Holonomic control**: one MPPI controller with `motion_model: "Omni"` (upstream's
  `OmniController` critic set plus `CurveController`'s `PathAngleCritic` and
  `PreferForwardCritic`, off within 1.5 m of the goal; `vy_max` 0.12) for every path,
  SmacPlanner2D, and Nav2's default behaviour trees: the robot faces its path on the way and
  strafes only for corrections and short goals. Upstream's tree instead hands paths over 2 m to
  `CurveController`; that switch and its Reeds-Shepp hybrid planner are left out. Velocity smoother
  `max_velocity: [0.5, 0.5, 1.0]`, inside the swerve controller's own limits; it is the stack's
  only `/cmd_vel` writer (controller and behaviors publish `cmd_vel_nav`; no collision_monitor).
- **Footprint** polygon from the base mesh bounds (x -0.40..0.23, y -0.30..0.30, padded;
  `robot_spec.BASE_FOOTPRINT`) instead of upstream's `robot_radius: 0.44`, so the robot fits
  through doorways sideways.
- **Startup**: the stack waits for `wait_for_robot.py` (`/clock`, TF `odom -> base_link`, `/scan`).
  slam_toolbox, map_server + AMCL and Nav2 each run under a Nav2 lifecycle manager (upstream's
  launch-event activation of slam_toolbox lost a discovery race here).
- **Mapping**: slam_toolbox async; `scan_topic: /scan`, `base_frame: base_link`,
  `max_laser_range: 20.0`, resolution 0.05.
- **Maps are in the world frame**: `save_map` shifts slam_toolbox's origin (the pose mapping
  started from) by the spawn pose, so map coordinates are Isaac world coordinates.
- **Localization**: AMCL omni model, `likelihood_field`, `set_initial_pose: true` with the spawn
  pose from `spawn.yaml` (shared with `sim.launch.py` through `ffw_isaac_bringup.spawn.resolve`).
- `use_sim_time: true` everywhere, enforced by a test; `params_overrides` JSON launch argument.

### 7.3 `ffw_isaac_moveit_config`

A full MoveIt configuration of our own for experiments, seeded from upstream's SG2 files and
expected to diverge from them.

```text
ffw_isaac_moveit_config/
├── .setup_assistant
├── config/
│   ├── ffw_sg2.srdf              upstream groups + additions below; collision block generated
│   ├── joint_limits.yaml         seeded from upstream sg2; + grippers; resting bounds widened
│   ├── kinematics.yaml           KDL; TRAC-IK / pick_ik as later experiments
│   ├── moveit_controllers.yaml   arm/head/lift JTCs; arm controllers list the gripper joint too
│   ├── ompl_planning.yaml  pilz_industrial_motion_planner_planning.yaml  chomp_planning.yaml
│   ├── pilz_cartesian_limits.yaml
│   ├── sensors_3d.yaml           (empty in v1)
│   └── moveit.rviz
├── ffw_isaac_moveit_config/
│   ├── launching.py              MoveItConfigsBuilder + nodes, shared by launch files and tests
│   └── srdf.py                   SRDF as data; adjacency / gripper collision rules
├── launch/
│   ├── move_group.launch.py
│   ├── moveit_rviz.launch.py
│   └── moveit_sim.launch.py      bringup + move_group + RViz   (entry point)
├── scripts/wait_for_controllers.py   gates move_group on the JTCs being active
├── tools/update_collision_matrix.py  regenerates the SRDF's <disable_collisions> block
└── test/
```

| Group | Definition | Why |
|---|---|---|
| `arm_l`, `arm_r` | chain `arm_base_link` -> `end_effector_{l,r}_link` (upstream) | single-arm planning |
| `both_arms` | subgroups `arm_l` + `arm_r` | bimanual planning |
| `gripper_l`, `gripper_r` | joint `gripper_{l,r}_joint1` (mimics passive) | open/close from RViz |
| `arm_l_lift`, `arm_r_lift` | chain `base_link` -> `end_effector_{l,r}_link` | reach experiments |
| `head`, `lift` | upstream | |

End effectors `eef_l`/`eef_r`; named states `home`, `ready`, `open`, `close`. Wheel joints stay
passive. No virtual joint in v1 (planning frame `base_link`). Execution: MoveIt
`MoveItSimpleControllerManager` -> `/<name>_controller/follow_joint_trajectory` -> JTC in Isaac's
Controller Manager. `arm_l_controller` is declared with 8 joints so MoveIt can route arm and
gripper trajectories through it (`allow_partial_joints_goal: true` upstream). MoveIt's
`robot_description` comes from `description.for_rsp()`, identical to what RSP publishes.

- **Startup**: move_group waits for `wait_for_controllers.py` (the four JTCs `active`):
  MoveIt's simple controller manager connects to each action server once, at startup.
- **Collision matrix**: generated by `tools/update_collision_matrix.py` with Setup Assistant's
  rules (adjacent, default, always) plus upstream's gripper-linkage rule; "never in collision"
  pairs stay checked, as upstream keeps cross-arm checks. It reproduces upstream's 68 pairs plus
  one default-state pair.
- **Joint limits at rest**: Jazzy's `CheckStartStateBounds` has no tolerance, and Isaac holds a
  joint on its hard stop a hair outside the URDF bound. `joint_limits.yaml` widens the bounds that
  named states sit on by 0.001 rad (m), and nothing else (`test_srdf_contract`).

---

## 8. Interfaces reference

### 8.1 Topics

| Topic | Type | Publisher | Subscribers |
|---|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | Isaac | all |
| `/joint_states` | `sensor_msgs/JointState` | `joint_state_broadcaster` (in Isaac) | RSP, MoveIt |
| `/robot_description` | `std_msgs/String` | RSP | RViz, MoveIt |
| `/isaac/scan_left_full`, `/isaac/scan_right_full` | `sensor_msgs/LaserScan` | Isaac (full turn) | the crop filters only |
| `/scan_left`, `/scan_right` | `sensor_msgs/LaserScan` | `laser_filters` crop (270 deg) | `dual_laser_merger` |
| `/scan` | `sensor_msgs/LaserScan` | `dual_laser_merger` | slam_toolbox, AMCL, costmaps |
| `/imu` | `sensor_msgs/Imu` | Isaac | (future EKF) |
| `/cmd_vel` | `geometry_msgs/Twist` | Nav2 velocity smoother / teleop | `swerve_drive_controller` |
| `/odom` | `nav_msgs/Odometry` | `swerve_drive_controller` (in Isaac) | Nav2 |
| `/isaac/ground_truth/odom` | `nav_msgs/Odometry` | Isaac | tests |
| `/map` | `nav_msgs/OccupancyGrid` | slam_toolbox or map_server | Nav2, RViz |
| `/<ctrl>/follow_joint_trajectory` | action | JTCs (in Isaac) | MoveIt |

### 8.2 TF tree

```text
map ──(slam_toolbox | AMCL)──► odom ──(swerve_drive_controller)──► base_link
base_link ──(RSP)──► lift_link, lidar_{l,r}_link, imu_link, wheels, arm_base_link, head_*, zed_*, arm_*, gripper_*, end_effector_*
```

### 8.3 Control

| Joint set | USD drive (from `drive_gains.yaml`) | Claimed command (Isaac offers all three) | Controller |
|---|---|---|---|
| `arm_{l,r}_joint1..7`, `gripper_{l,r}_joint1` | stiffness > 0 | position | `arm_{l,r}_controller` |
| `head_joint{1,2}` | stiffness > 0 | position | `head_controller` |
| `lift_joint` (prismatic) | stiffness > 0 | position | `lift_controller` |
| `{left,right,rear}_wheel_steer` | stiffness > 0 | position | `swerve_drive_controller` |
| `{left,right,rear}_wheel_drive` | stiffness = 0, damping > 0 | velocity | `swerve_drive_controller` |
| `gripper_{l,r}_joint{2,3,4}` | PhysX mimic follower | none (state only) | — |

`update_rate` 100 Hz (upstream) with 200 Hz physics: the manager runs every second physics step.

---

## 9. Time and synchronisation

- Physics 200 Hz; `/clock` 200 Hz (every physics step); Controller Manager 100 Hz stepped by
  physics; RTX lidars 10 Hz.
- Control is synchronous with physics, so trajectory tracking and odometry do not depend on the
  real-time factor. ROS nodes outside Isaac (Nav2, MoveIt) still run on wall-clock executors with
  sim-time stamps; at low RTF they simply see slower sim time.
- If `update_rate` exceeds the physics rate it is clamped (one warning). To run controllers faster,
  raise the physics rate, never the other way round.
- The bring-up README records measured RTF on the dev machine for `empty` and `test_arena`, with
  and without cameras.

---

## 10. Isaac version policy

- **Only Isaac Sim 6.2.0 is supported.** `sim.launch.py` reads `$ISAACSIM_PATH/VERSION` and refuses
  any other major.minor unless `allow_untested_isaac:=true`; `dev.sh doctor` reports it.
- Isaac API calls exist only in `isaac/`; version-sensitive names (extension ids, node type ids,
  importer module path) are kept in `isaac_api.py` / `node_types.py` with a comment giving the Isaac
  version they were verified on. A future upgrade is a change to those two files plus a re-run of
  the simulator suites.
- The control backend is chosen once, by ADR-0001 (Phase 4 gate): in-process
  `isaacsim.ros2.control` (default) or Appendix A.

---

## 11. Testing architecture

| Tier | Needs | Label | Examples |
|---|---|---|---|
| 1. Static / unit | Python, xacro | (none) | `test_description_variants`, `test_controller_contract`, `test_controllers_merge`, `test_gains_units`, `test_gains_interfaces`, `test_sensors_spec`, `test_worlds`, `test_sim_time_everywhere`, `test_srdf_contract`, `test_launch_args` |
| 2. ROS graph, mock hardware | ROS 2, no GPU | `mock` | `test_robot_mock_bringup`, `test_swerve_mock`, `test_moveit_mock_execute` |
| 3. Simulator | Isaac Sim 6.2 + GPU | `simulator` | `test_control_gate`, `test_sim_topics`, `test_gripper_mimic`, `test_swerve_drive`, `test_odom_drift`, `test_scan_pipeline`, `test_slam_map`, `test_navigate_to_pose`, `test_holonomic_goal`, `test_moveit_execute` |

CI runs tiers 1 and 2; tier 3 runs locally (`RESOURCE_LOCK isaac_sim`, headless, long timeouts).
Tier 2 uses an external `ros2_control_node` with mock components: it checks controller wiring and
MoveIt/Nav2 integration, not Isaac.

Contract tests are the upstream-drift alarm:

- **description**: each variant contains the expected 22 + 3 controllable joints and 6 mimic
  joints; `for_import` has no `ros2_control`, `gazebo` or `package://`; `for_mock` uses
  `mock_components/GenericSystem` on both components.
- **controller contract**: every joint claimed by a spawned controller exists in the URDF; swerve
  `module_x/y_offsets` equal the steering joints' origins; `wheel_radius` equals the wheel collision
  cylinder radius; after merging, `use_sim_time` is true.
- **gains ↔ interfaces**: for every controller command interface, `drive_gains.yaml` yields the
  matching drive class (position -> stiffness > 0; velocity -> stiffness = 0 and damping > 0); every
  simulated joint is covered exactly once; mimic followers have no controller.
- **MoveIt**: SRDF group joints and collision-pair links exist; MoveIt controller joints are a
  subset of the merged controller YAML's.
- **Navigation**: `use_sim_time: true` everywhere; frames match the swerve controller's
  `base_frame_id`/`odom_frame_id`; MPPI `Omni`; AMCL omni model.

---

## 12. Risks and open questions

| # | Risk | Mitigation / decision point |
|---|---|---|
| R1 | `ffw_swerve_drive_controller` (third-party pluginlib controller) does not load in the in-process Controller Manager | Phase 4 gate; fallback Appendix A |
| R2 | ABI/library mixing between Isaac's ROS libraries and the system Jazzy our plugin is built against | always start Isaac with system Jazzy + overlay sourced (section 5); gate checks it |
| R3 | Upstream `/**:` YAML keys not applied to the in-process manager | gate checks parameters with `ros2 param get`; `controllers.merge()` can rewrite keys |
| R4 | Gripper mimic: importer authors Newton mimic only | `PhysxMimicJointAPI` post-import with cyclo_lab values; `test_gripper_mimic` |
| R5 | Base collider 5 mm above ground drags | collider replacement; `test_swerve_drive` |
| R6 | Steering joints revolute with +/-6 pi limits; continuous wheel joints | verify import limits and interface inference; swerve tests |
| R7 | Angular gains per degree in USD vs per radian in sources | `gains.py` conversion + unit test |
| R8 | 270 deg RTX 2D lidar profile authoring | happened: no partial rotary window publishes on 6.2.0; full turn + `laser_filters` crop ([ADR-0002](decisions/0002-lidar-fov-crop.md)) |
| R9 | Stop/Play in the UI destroys the Controller Manager | documented; launch restart is the reset |
| R10 | Node type ids / extension ids undocumented or moving | `node_types.py` registry check at start |
| R11 | Upstream changes joints/geometry/controllers | contract tests + `sync-upstream.sh` |
| Q1 | Mirror real-robot camera topic names, or a sim namespace? | proposal: mirror |
| Q2 | Use cyclo_lab's `FFW_SG2.usd` (same Isaac version) instead of importing? | v1: import (tracks `ai_worker`); use cyclo_lab's asset as an A/B reference in the Phase 4 gate to separate asset problems from control problems |

---

## 13. Extension points (after v1)

- **Applications**: one package per application (e.g. `ffw_isaac_pick_place`,
  `ffw_isaac_mobile_manipulation`) depending on navigation and MoveIt.
- **Perception**: head RGB-D -> MoveIt octomap; object poses from Isaac ground truth first.
- **Real robot**: the ROS side matches upstream, so the Nav2/MoveIt configs can run against
  `ffw_bringup ffw_sg2_follower_ai.launch.py` with `use_sim_time: false` overlays.
- **Newton physics**: 6.2 ships Newton 1.6 and the Controller Manager supports it; a `physics:=newton`
  experiment once PhysX is stable (would use the Newton mimic already authored by the importer).
- **Containers**, **Isaac Lab / cyclo_lab** policies served over ROS 2.

---

## Appendix A - Fallback control backend (only if the Phase 4 gate fails)

If ADR-0001 records "no-go" for the in-process manager, the controllers run in an external
`ros2_control_node` and exchange joint data with Isaac over topics:

- `description.for_topic()` replaces the `<hardware>` of `ffw_sg2_follower` and `ffw_sg2_base` with
  `joint_state_topic_hardware_interface/JointStateTopicSystem` (apt:
  `ros-jazzy-joint-state-topic-hardware-interface`), commands on
  `/isaac/follower/joint_commands` (position) and `/isaac/base/joint_commands` (velocity), states
  from `/isaac/joint_states`, `sum_wrapped_joint_states: true` on the base; drops `gpio` and
  `ffw_sg2_sensor`.
- Isaac graphs: *Isaac Read Joint State* -> *ROS2 Publish Joint State* on `/isaac/joint_states`;
  two *ROS2 Subscribe Joint State* -> *Articulation Controller* pairs.
- `robot.launch.py` runs `ros2_control_node` with `[upstream_yaml, overlay_yaml]` and gates it on
  `wait_for_sim` (all joints present on `/isaac/joint_states`), so JTCs never activate against
  zero states.
- Known cost: commands and states cross an asynchronous topic boundary on a wall-clock loop, so
  tracking degrades at RTF < 1. Gripper mimic still relies on `PhysxMimicJointAPI`.
- Everything else in this document is unchanged.
