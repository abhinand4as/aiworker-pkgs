# aiworker-pkgs: Implementation plan

Status: v0.2 (2026-12-07). Targets **Isaac Sim 6.2.0 only**. Read
[`architecture.md`](architecture.md) first; "A-7.1" means architecture section 7.1.

Written for Claude Code on the developer's machine: Ubuntu 24.04, ROS 2 Jazzy at `/opt/ros/jazzy`,
Isaac Sim 6.2.0 at `~/apps/robotics/isaacsim`. No container.

---

## How to work through this plan

- **One phase per branch and pull request**, branch `feat/pN-<slug>`. Do not start a phase until
  the previous phase's "Done when" list passes.
- **Commits**: Conventional Commits with the package as scope (grove-g1 style):
  `feat(ffw_isaac_bringup): ...`, `test(ffw_isaac_navigation): ...`,
  `build(ai_worker): move to 6e9f531`, `docs(guides): ...`, `ci: ...`. Imperative, lower case.
- **Never edit `workspace/src/ai_worker` or `workspace/src/deps`.** Adapt at launch (A-6.2).
- **Every phase leaves the repo green**: `./scripts/dev.sh build && ./scripts/dev.sh test && ./scripts/dev.sh lint`.
  From Phase 4 on, also `./scripts/dev.sh test-sim`, with results listed in the PR.
- **Verify Isaac names on the installed 6.2.0** before using them: extension ids, OmniGraph node
  type ids and attributes, importer module paths, `ROS2ControlManager` inputs. Sources of truth, in
  order: the running install (Node Library, `og` registry, `help()`), Isaac's
  `standalone_examples/`, the 6.2.0 docs. Record what you found in a comment with "verified on
  Isaac Sim 6.2.0".
- Items marked **[DECIDE]** need the developer's answer: ask, don't choose silently.
- Keep each package `README.md` current in the same PR (launch table, args, topics, mermaid).
- Record lasting decisions as ADRs in `docs/decisions/NNNN-title.md` (context, options, decision,
  consequences). ADR-0001 (control backend) is produced by Phase 4.

---

## Phase 0 - Repository scaffold and tooling

**Goal**: an empty but fully tooled repo that passes lint.

- [ ] `git init`, default branch `main`, `LICENSE` (Apache-2.0, as ai_worker), `CHANGELOG.md`.
- [ ] Root files adapted from grove-g1 (`Adyansh04/grove-g1@main`):
  - `ruff.toml`: line length 100, double quotes, `select = ["E","W","F","I","B","C4"]`,
    `ignore = ["E501"]`, `[lint.isort] combine-as-imports = true`,
    `known-first-party = ["ffw_isaac_bringup"]`, `src = ["workspace/src"]`,
    `extend-exclude = ["workspace/src/ai_worker", "workspace/src/deps"]`.
  - `.clang-format`, `.clang-tidy`, `.clangd` copied as-is (no C++ planned for v1).
  - `.gitignore`: `workspace/{build,install,log}/`, `workspace/assets/`, `workspace/src/deps/`,
    Python caches, `.env`, editor/OS files.
  - `workspace/.clang-format`, `workspace/.clang-tidy`, `workspace/ruff.toml` as relative symlinks.
- [ ] `workspace/cmake/aiw_common.cmake`: port grove-g1's `g1_common.cmake` with prefix `aiw_`
  (`aiw_target_defaults()`, `aiw_add_lint_tests()`: clang-format, clang-tidy (label `clang_tidy`),
  ruff; missing tool warns and skips). `AIW_PYTHON_DIRS` = `ffw_isaac_bringup test launch scripts isaac tools`.
- [ ] `scripts/lib/env.sh`: source `/opt/ros/jazzy/setup.bash` and the overlay if built; export
  `ISAACSIM_PATH` (default `$HOME/apps/robotics/isaacsim`) and `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`;
  print the Isaac version from `$ISAACSIM_PATH/VERSION`; warn if it is not 6.2.x.
- [ ] `scripts/dev.sh`: `build [pkgs]`, `test` (`-LE simulator`), `test-sim [pkgs]`, `lint`,
  `format`, `clean`, `doctor` (ROS sourced; overlay sourced; Isaac 6.2.x found; `nvidia-smi`;
  apt packages present; submodule at recorded commit; RMW is Fast DDS).
- [ ] `scripts/setup.sh` (idempotent): apt packages (A-5), `rosdep update`, submodule init,
  `vcs import`, `rosdep install --from-paths workspace/src --ignore-src -y --rosdistro jazzy`.
- [ ] `.github/workflows/ci.yml`: `ubuntu-24.04`, container `ros:jazzy`, checkout with submodules,
  `scripts/setup.sh --ci`, build, `colcon test --ctest-args -LE simulator`, `colcon test-result
  --verbose`, ruff + clang-format check. No Isaac in CI.
- [ ] `.github/pull_request_template.md` (summary; "simulator suites run locally on Isaac 6.2.0"
  checkbox; "upstream untouched" checkbox), `ISSUE_TEMPLATE/bug_report.yml` (asks for Isaac version,
  GPU, driver).
- [ ] `.vscode/` settings, tasks, extensions (ms-python, charliermarsh.ruff, clangd, ms-iot.vscode-ros).
- [ ] `README.md` skeleton, `CLAUDE.md`, `docs/architecture.md`, `docs/implementation-plan.md`,
  `docs/decisions/README.md` (ADR template).

**Done when**: `./scripts/dev.sh lint` passes; CI is green on a PR.

---

## Phase 1 - Upstream integration and baseline build

**Goal**: ai_worker builds in our workspace from a pinned commit, deps pinned too.

- [ ] `git submodule add -b jazzy https://github.com/ROBOTIS-GIT/ai_worker.git workspace/src/ai_worker`;
  check out the current `jazzy` tip (at planning time `6e9f531`, ffw 2.3.6); record it in
  `CHANGELOG.md`.
- [ ] `workspace/deps.repos` from `ai_worker_ci.repos` (`dynamixel_hardware_interface`,
  `robotis_hand`, `robotis_interfaces`, `cyclo_control`), each `version:` replaced by its SHA.
- [ ] `scripts/sync-upstream.sh [ref]` implementing A-6.3 steps 1-4; prints old -> new SHA and
  CHANGELOG excerpts for `ffw_description`, `ffw_bringup`, `ffw_swerve_drive_controller`,
  `ffw_moveit_config`, `ffw_navigation`.
- [ ] Build the whole workspace once; put unavoidable failures in `dev.sh`'s skip list with reasons.
- [ ] Smoke: `ros2 launch ffw_description ffw_sg2_rev1.launch.py` shows the SG2 in RViz.
- [ ] Confirm the swerve plugin is discoverable:
  `ros2 pkg prefix ffw_swerve_drive_controller` and its pluginlib XML is exported
  (`grep -r swerve $(ros2 pkg prefix ffw_swerve_drive_controller)/share/ament_index`).
- [ ] `docs/guides/getting-started.md`, `docs/guides/upstream-sync.md` (first versions).

**Done when**: clean clone -> `./scripts/setup.sh && ./scripts/dev.sh build` succeeds, and
`xacro .../ffw_sg2_follower.urdf.xacro model:=ffw_sg2_rev1_follower use_sim:=true` renders.

---

## Phase 2 - Description variants, controller merge, mock-hardware robot (no Isaac)

**Goal**: the ROS-side robot (RSP, all upstream controllers) running against `mock_components`,
proving description handling and controller wiring before any simulator work.

Create `workspace/src/ffw_isaac_bringup` (`ament_cmake` + `ament_cmake_python`; format-3
`package.xml`, Apache-2.0; `exec_depend`: `ffw_description`, `ffw_bringup`,
`ffw_swerve_drive_controller`, `controller_manager`, `joint_state_broadcaster`,
`joint_trajectory_controller`, `robot_state_publisher`, `xacro`, `dual_laser_merger`, `rviz2`,
`teleop_twist_keyboard`; `test_depend`: `ament_cmake_pytest`, `launch_testing_ament_cmake`,
`python3-pytest`, `python3-yaml`).

- [ ] `ffw_isaac_bringup/robot_spec.py`: the 22 follower joints, 3 wheel joints, 6 mimic joints
  with leader and multiplier, lidar/imu/camera links, controller names, spawn order.
- [ ] `ffw_isaac_bringup/description.py` (A-6.2): `render_xacro()`, `for_rsp()`, `for_import()`,
  `for_mock()`, `validate()`. Pure `xml.etree`; `ament_index_python` imported lazily inside
  `for_import()` so Isaac's Python can import the module.
- [ ] `ffw_isaac_bringup/controllers.py`: `merge(upstream_path, overlay_path) -> dict` (deep merge,
  overlay wins), `write(dict, run_dir) -> Path`, `spawn_list()`. Keeps `/**:` keys as-is for now.
- [ ] `config/controllers_isaac.yaml`:
  ```yaml
  # Merged after ffw_bringup's ffw_sg2_follower_ai_hardware_controller.yaml; values here win.
  /**:
    controller_manager:
      ros__parameters:
        use_sim_time: true   # upstream ships False for the real robot; Isaac owns /clock here
  ```
- [ ] `launch/robot.launch.py` (A-7.1.6), args `hardware:=isaac|mock`, `rviz`, `teleop`:
  - RSP with `description.for_rsp()`; `use_sim_time` true for isaac, false for mock.
  - `hardware:=mock`: `controller_manager/ros2_control_node` with `description.for_mock()` and the
    merged YAML (with `use_sim_time: false` patched in for mock).
  - `hardware:=isaac`: no `ros2_control_node`; gate on `scripts/wait_for_sim.py` (written now,
    exercised in Phase 4).
  - Spawners via upstream's `start_after_success`: `joint_state_broadcaster`, then
    `arm_l_controller arm_r_controller head_controller lift_controller swerve_drive_controller`
    (one spawner call, `--controller-manager /controller_manager`, generous timeout).
  - `dual_laser_merger` with the parameters from upstream's Gazebo launch.
- [ ] `launch/rviz.launch.py`, `config/rviz/bringup.rviz` (RobotModel, TF, `/scan`, `/odom`).
- [ ] Tier-1 tests: `test_description_variants.py`, `test_controller_contract.py` (A-11),
  `test_controllers_merge.py` (overlay wins, untouched keys preserved, output loads as ROS params),
  `test_launch_args.py` (every launch file parses; declared args match the README table).
- [ ] Tier-2 tests (label `mock`): `test_robot_mock_bringup.launch.py` (all six controllers active
  within 30 s); `test_swerve_mock.launch.py` (`linear.x=0.2` for 3 s -> `/odom` x > 0.3 m;
  `linear.y=0.2` -> y increases; set `calculate_dynamics: true` on the mock hardware if velocity
  must integrate into position).

**Done when**: `ros2 launch ffw_isaac_bringup robot.launch.py hardware:=mock` shows the robot in
RViz and `teleop_twist_keyboard` moves `odom -> base_link`; tiers 1-2 pass locally and in CI.

---

## Phase 3 - Robot USD import pipeline

**Goal**: reproducible URDF -> USD with SG2-specific fixes, cached by content hash.

- [ ] Explore first (no commit): in `$ISAACSIM_PATH/python.sh`, import `description.for_import()`
  with the URDF Importer 3.x API (`fix_base=False`, `merge_fixed_joints=False`, explicit
  `usd_path`). Note in `isaac/import_robot.py`: the module path on 6.2.0 (importer now ships in the
  `isaacsim-asset` wheel), prim layout, articulation root path, joint names preserved, mimic
  authoring (expect `NewtonMimicAPI` only), collision approximations, whether `isaac:sourceUrdf`
  is written and what it points to.
- [ ] `ffw_isaac_bringup/usd_cache.py`: key = sha256(import URDF + importer version + hash of
  `import_robot.py` + `physics.yaml` mimic section); layout
  `workspace/assets/usd/ffw_sg2_rev1_follower/<key12>/ffw_sg2.usd`, `current` symlink,
  `manifest.json` (ai_worker SHA, Isaac version, date, fixes). `AIW_ASSET_DIR` overrides the root.
- [ ] `isaac/import_robot.py` (`--urdf`, `--out`, `--force`) with post-import fixes (A-7.1.1):
  1. `PhysxMimicJointAPI` `rotX` on `gripper_{l,r}_joint{2,3,4}`: reference `gripper_*_joint1`,
     gearing = -multiplier, naturalFrequency 1500, dampingRatio 5 (from `physics.yaml`; cyclo_lab
     values). Assert after authoring that each follower has exactly one reference.
  2. Ground-contact check (drop on a plane, list contacts on `base_link`); if any, replace the
     base collider with boxes above z = 0.03 m.
  3. Wheel friction material (static 1.0, dynamic 0.9 to start).
  4. Articulation root on `base_link`, self-collision off, 32/1 solver iterations.
  5. Point `isaac:sourceUrdf` at the import URDF copy stored next to the USD (so the Controller
     Manager's fallback never reads a temp file).
- [ ] `scripts/import_robot` wrapper (`ros2 run ffw_isaac_bringup import_robot`), runs with the
  sourced environment.
- [ ] `ffw_isaac_bringup/gains.py` + `config/isaac/drive_gains.yaml` (regex groups, seeded from
  cyclo_lab, A-2.2): YAML in SI per radian (per metre for `lift_joint`); angular values converted to
  USD per-degree (x pi/180); wheel drives stiffness 0, damping 40; mimic followers listed with
  `follower: true` (no drive targets from us).
- [ ] Tier-1 tests: `test_gains_units.py`, `test_gains_interfaces.py` (gain class matches each
  controller command interface, A-11), `test_usd_cache.py`.
- [ ] **[DECIDE]** optional A/B asset: support `robot_usd:=<path>` to load cyclo_lab's
  `FFW_SG2.usd` from a local clone, for diagnosis only (not for tests or demos). Recommended: yes.

**Done when**: `ros2 run ffw_isaac_bringup import_robot` produces a USD that opens in Isaac 6.2.0
with URDF joint names, sensor link prims and PhysX mimic on the gripper; re-running is a cache hit.

---

## Phase 4 - Isaac app and the control-backend gate (go / no-go)

**Goal**: the robot standing in Isaac with `/clock`, and a recorded decision (ADR-0001) on whether
the in-process `isaacsim.ros2.control` can run the SG2's controllers.

Spike preparation (outside the repo):

- [ ] Clone `isaac-sim/IsaacSim-ros_workspaces` branch `IsaacSim-6.2.0` to `~/ref/`; build
  `isaac_ros2_control_demo` in `jazzy_ws`; run Isaac's
  `standalone_examples/api/isaacsim.ros2.control/ros2_control_smoke_test.py --headless` (expects
  `DEMO SMOKE TEST: PASS`) and `ur10_in_process.launch.py` with `ur10_ros2_control_demo.py`. This
  proves the extension works on this machine before our robot is involved.

Repository work:

- [ ] `isaac/node_types.py` and `isaac/isaac_api.py`: extension ids (ROS 2 bridge, ROS 2 nodes,
  `isaacsim.ros2.control`), node type ids (playback tick, physics step, read sim time, publish
  clock, `ROS2ControlManager`, read IMU, publish IMU, compute odometry, publish odometry, render
  product, RTX lidar helper, camera helper). `verify()` checks the registry at start.
- [ ] `config/isaac/physics.yaml` (200 Hz, 32/1, gravity, ground material, mimic params) and
  `config/isaac/spawn.yaml` (per world: base pose; initial joints = upstream home; lift raised if
  zero causes contact).
- [ ] `worlds/empty.usda` (ground plane + lights), committed as text.
- [ ] `isaac/graphs.py`: `clock` graph. `isaac/control.py`: `ROS2ControlManager` setup per A-7.1.5,
  mirroring `ur10_ros2_control_demo.py`.
- [ ] `isaac/sim_app.py` per A-7.1.2 (CLI: `--world`, `--robot-usd`, `--controllers`, `--headless`,
  `--cameras`, `--spawn-x/y/yaw`, `--config-dir`); gains applied before Play; `SIM READY` log line.
- [ ] `launch/sim.launch.py`: merge controllers into a run dir, resolve world and robot USD (import
  if stale), refuse Isaac != 6.2.x unless `allow_untested_isaac:=true`, `ExecuteProcess` on
  `python.sh` inheriting the sourced environment; Isaac exit shuts the launch down.
- [ ] `scripts/wait_for_sim.py`: exit 0 when `/clock` advanced >= 0.5 s and
  `/controller_manager/list_controllers` answers; exit 1 after `--timeout` with what was missing.
- [ ] `launch/bringup.launch.py` (sim + robot `hardware:=isaac` + rviz).

**The gate** - `test/test_control_gate.launch.py` (label `simulator`), run in `world:=empty`. Each
check prints PASS/FAIL with evidence:

| # | Check | Pass criterion |
|---|---|---|
| G1 | Manager up with system Jazzy + overlay sourced | `ros2 control list_hardware_interfaces` answers; no library/ABI errors in the Isaac log |
| G2 | Interfaces match drives | each controller claims one interface per joint, equal to `gains.JointGains.interface` (steering, arm, gripper_joint1, head, lift: `position`; wheel drives: `velocity`); mimic followers: state only. (Restated in Phase 4: Isaac 6.2.0 offers all three command interfaces on every driven joint.) |
| G3 | Upstream YAML applied | `ros2 param get /controller_manager update_rate` = 100; `swerve_drive_controller` params equal upstream (`wheel_radius` 0.0865) |
| G4 | Third-party plugin loads | `swerve_drive_controller` (type `ffw_swerve_drive_controller/SwerveDriveController`) reaches `active` |
| G5 | Base drives | `/cmd_vel` `linear.x=0.3` for 3 s: ground truth x > 0.6 m; `/odom` published; TF `odom->base_link` present |
| G6 | Arms track | JTC goal on `arm_l_controller` succeeds; final error < 0.02 rad |
| G7 | Gripper mimic | `gripper_l_joint1` -> 0.8 via `arm_l_controller`; joints 2-4 within 0.05 rad of targets in 2 s |

Outcome handling:

- **All pass** -> write `docs/decisions/0001-control-backend.md` ("in-process
  `isaacsim.ros2.control`"), with the evidence. Continue to Phase 5.
- **G3 fails only** -> make `controllers.merge()` rewrite `/**:` keys to the manager's node names;
  re-run.
- **G1 or G4 fails** -> try in order: (a) confirm `AMENT_PREFIX_PATH`/`LD_LIBRARY_PATH` in the Isaac
  process include the overlay (print them from `sim_app.py`); (b) check whether the extension's
  controller manager is linked against Isaac's bundled libs (`ldd` on its libraries) and report the
  mismatch. Time-box: one day. **[DECIDE]** with the developer: file an issue with NVIDIA and adopt
  Appendix A (topic-based) for now. Record "no-go" in ADR-0001 and implement Appendix A tasks
  below before Phase 5.
- **G5-G7 fail with G1-G4 passing** -> physics/asset problem, not a backend problem: A/B with
  cyclo_lab's USD (if Phase 3 [DECIDE] was yes), tune in Phase 5.

**Appendix A tasks (only on "no-go")**: `description.for_topic()` (A-Appendix A); Isaac joint graph
(*Isaac Read Joint State* -> *ROS2 Publish Joint State* `/isaac/joint_states`; two *ROS2 Subscribe
Joint State* -> *Articulation Controller* pairs); `robot.launch.py hardware:=isaac` runs
`ros2_control_node` gated on `wait_for_sim` (all joints on `/isaac/joint_states`); apt
`ros-jazzy-joint-state-topic-hardware-interface`; re-run the gate with G1-G4 rephrased for the
external manager.

**Done when**: ADR-0001 merged; `ros2 launch ffw_isaac_bringup bringup.launch.py world:=empty`
shows the SG2 standing with all six controllers active.

---

## Phase 5 - Swerve driving and arm tracking quality

**Goal**: driving and arm motion accurate enough for Nav2 and MoveIt.

- [ ] `gt_odom` graph -> `/isaac/ground_truth/odom`.
- [ ] Tune only through `drive_gains.yaml`, `physics.yaml` and `controllers_isaac.yaml`, each change
  with a comment saying what it fixed and the measured effect: steering stiffness/damping and the
  swerve controller's steering-alignment thresholds; wheel damping and max force; wheel friction;
  arm gains if JTC tolerances are violated.
- [ ] Tier-3 tests:
  - `test_sim_topics.launch.py`: `/clock` monotonic; `/joint_states` >= 50 Hz with every joint
    (incl. mimic followers); TF `odom->base_link` and `base_link->end_effector_l_link` resolvable;
    base z stable within 1 cm over 10 s.
  - `test_swerve_drive.launch.py`: from rest, each of `vx=0.3`, `vy=0.2`, `wz=0.5` for 5 s; ground
    truth within 15 % of 1.5 m / 1.0 m / 2.5 rad; cross-axis drift < 0.10 m / 0.10 rad.
  - `test_odom_drift.launch.py`: 2 x 2 m square at 0.3 m/s; final `/odom` vs ground truth < 5 % of
    path length.
  - `test_arm_tracking.launch.py`: 3 s JTC goals on both arms, head and lift; each succeeds; final
    error < 0.02 rad (0.005 m for lift).
  - `test_gripper_mimic.launch.py` (promoted from G7).
  Start thresholds loose, tighten to measured + margin, keep the measured value in a comment.
- [ ] `docs/guides/isaac-sim.md`: environment (why ROS + overlay must be sourced before Isaac),
  import, worlds, "never press Stop" note, measured RTF, troubleshooting (Appendix D).

**Done when**: `bringup.launch.py world:=empty teleop:=true` drives forward, sideways and in
rotation, with `/odom` tracking ground truth in RViz; tier-3 suites above pass.

---

## Phase 6 - Sensors and the test arena

**Goal**: `/scan` good enough for SLAM, in a world worth mapping.

- [ ] `config/isaac/sensors.yaml`: two lidars (parent link, 270 deg, 720 samples, 0.05-20 m,
  10 Hz, gaussian noise 0.01 m), IMU (`imu_link`, physics rate), cameras (disabled).
  `sensors_spec.py` validates against URDF links (`test_sensors_spec.py`, tier 1).
- [ ] `isaac/sensors.py`: RTX 2D lidar prims under the lidar link prims; `omni:sensor:tickRate`;
  render product + *ROS2 RTX Lidar Helper* `type=laser_scan`, `frameId=lidar_{l,r}_link`, topics
  `scan_left`/`scan_right`. Author a 270 deg 2D profile; time-box it, and if blocked use the stock
  2D rotary profile plus a `laser_filters` angular-bounds filter in `robot.launch.py`; record the
  choice in `sensors.py`.
- [ ] IMU graph -> `/imu` (`imu_link`).
- [ ] `tools/build_test_arena.py` -> `worlds/test_arena.usda`: ~12 x 10 m, 2.5 m walls, an inner
  wall with a 1.2 m doorway, four box/cylinder obstacles, a 0.75 m table with three graspable
  primitives (5 cm cube, 6 cm cylinder, 4 x 4 x 10 cm box); colliders on everything; text USD.
  Spawn presets in `spawn.yaml`: `default` (open floor) and `table` (robot 0.6 m from the table).
- [ ] `worlds/README.md`: using NVIDIA asset-server environments via `world:=<path or URL>`
  (6.2 asset root; not used by tests).
- [ ] Tier-3 `test_scan_pipeline.launch.py`: `/scan_left`, `/scan_right` at 10 +/- 1 Hz; `/scan`
  >= 9 Hz in `base_link`; in `test_arena` the wall facing spawn is at the expected range
  +/- 0.05 m; no returns within 0.25 m of the base.

**Done when**: RViz (fixed frame `odom`) shows `/scan` outlining the arena while teleoperating.

---

## Phase 7 - `ffw_isaac_navigation`: mapping, localization, Nav2

**Goal**: map `test_arena`, then navigate on it holonomically.

Package: `ament_cmake`; `exec_depend` on `ffw_isaac_bringup`, `slam_toolbox`, `nav2_bringup`,
the Nav2 packages used, `nav2_mppi_controller`, `nav2_rviz_plugins`, `rviz2`.

- [ ] `config/slam_mapping.yaml` from upstream `mapper_params_online_sync.yaml`, async node,
  `use_sim_time: true`, `scan_topic: /scan`, `max_laser_range: 20.0`.
- [ ] `launch/slam.launch.py` (slam_toolbox + delayed lifecycle activation; `params_overrides`).
- [ ] `scripts/save_map` (`nav2_map_server map_saver_cli` into `maps/`); commit
  `maps/test_arena.{pgm,yaml}`.
- [ ] `config/localization.yaml`: map_server + AMCL (`nav2_amcl::OmniMotionModel`,
  `likelihood_field`, `set_initial_pose: true` from `spawn.yaml`).
- [ ] `config/nav2_params.yaml` from upstream `navigation_mppi.yaml`: `use_sim_time: true`
  everywhere; MPPI `motion_model: "Omni"`, `vx_max 0.5`, `vy_max 0.5`, `wz_max 1.0`; footprint
  `[[0.25, 0.32], [0.25, -0.32], [-0.42, -0.32], [-0.42, 0.32]]` in both costmaps; obstacle layer on
  `/scan`; velocity smoother `max_velocity [0.5, 0.5, 1.0]`, `max_accel [0.5, 0.5, 1.5]`;
  `odom_topic: /odom`; `robot_base_frame: base_link`.
- [ ] `launch/nav2.launch.py`, `nav_stack.launch.py` (`mode:=mapping|localization`, `nav:=`,
  `map:=`, `params_overrides`), `nav_sim.launch.py` (bringup + stack + rviz).
- [ ] `config/rviz/navigation.rviz`.
- [ ] Tests: tier 1 `test_sim_time_everywhere.py`, `test_frames_contract.py`, `test_launch_args.py`;
  tier 3 `test_slam_map.launch.py` (scripted drive; map has > N known cells; doorway free),
  `test_navigate_to_pose.launch.py` (localization on the committed map; goal past the doorway
  reached within 120 s sim time; < 0.25 m / 0.25 rad vs ground truth),
  `test_holonomic_goal.launch.py` (goal 1 m to the left, same yaw: success, yaw change < 0.2 rad).
- [ ] `docs/guides/mapping-and-navigation.md`; `scripts/demos/mapping.sh`, `navigation.sh`.

**Done when**: `nav_sim.launch.py mode:=mapping` + teleop builds and saves a map;
`nav_sim.launch.py mode:=localization nav:=true` drives to RViz goals, sideways when useful.

---

## Phase 8 - `ffw_isaac_moveit_config`: manipulation from RViz

**Goal**: plan and execute arm, gripper, head and lift motions from the MotionPlanning panel.

- [ ] Generate the package with MoveIt Setup Assistant from `description.for_rsp()` written to a
  temp file; replace generated configs with upstream SG2 seeds (`config/sg2/robot.srdf`,
  `joint_limits.yaml`, `config/common/*.yaml`); extend per A-7.3 (groups, end effectors, named
  states `home`, `ready`, `open`, `close`). Recompute disabled collision pairs; commit.
- [ ] `config/moveit_controllers.yaml`: `arm_{l,r}_controller` with 8 joints each, `head_controller`,
  `lift_controller`; `moveit_manage_controllers: false`.
- [ ] `launch/move_group.launch.py` (`MoveItConfigsBuilder`; description from
  `ffw_isaac_bringup.description`; `use_sim_time: true`; OMPL default, Pilz, CHOMP; note upstream's
  Jazzy workaround that pipeline files are looked up only under `config/`).
- [ ] `launch/moveit_rviz.launch.py`, `launch/moveit_sim.launch.py` (bringup in `test_arena` with
  spawn preset `table`, move_group, RViz with MotionPlanning); `config/moveit.rviz`.
- [ ] Tests: tier 1 `test_srdf_contract.py`, `test_launch_args.py`; tier 2
  `test_moveit_mock_execute.launch.py` (mock hardware; `arm_l` to `ready` via `MoveGroup`);
  tier 3 `test_moveit_execute.launch.py` (same in Isaac; final error < 0.02 rad; `gripper_l`
  close then open; `both_arms` to `ready`).
- [ ] `docs/guides/moveit.md`; `scripts/demos/moveit.sh`.

**Done when**: in `moveit_sim.launch.py`, interactive-marker Plan + Execute moves `arm_l` in Isaac;
gripper open/close and `both_arms` to `ready` work.

---

## Phase 9 - Integration, demos, docs, release v0.1.0

- [ ] `scripts/demos/nav-and-moveit.sh`: one stack (bringup + localization + Nav2 + move_group + one
  RViz with both panels); drive to the table, then plan an arm motion.
- [ ] Root `README.md`: what works, demo GIFs, architecture diagram (`docs/media/architecture.svg`
  from the A-3 mermaid), packages table, quick start, requirements (Isaac Sim 6.2.0 exactly),
  known limitations.
- [ ] All package READMEs complete.
- [ ] Full simulator suite twice from a clean clone; fix flakes by cause, not by timeouts.
- [ ] Tag `v0.1.0`; `CHANGELOG.md` lists the ai_worker SHA and Isaac Sim 6.2.0.

**Done when**: a new user with Ubuntu 24.04, Jazzy and Isaac Sim 6.2.0 reaches the mapping,
navigation and MoveIt demos by following `docs/guides/getting-started.md` alone.

---

## Backlog (post v0.1.0)

1. Cameras on by preset, topic names mirroring the real robot (A-12 Q1).
2. MoveIt octomap from head depth; collision-aware picking of table objects.
3. First application package `ffw_isaac_pick_place` (Nav2 to table + MoveIt pick, behaviour tree).
4. EKF (`robot_localization`) fusing `/odom` and `/imu`.
5. Self-collision on in Isaac with SRDF-derived filters.
6. `physics:=newton` experiment (A-13).
7. Devcontainer mirroring grove-g1's.
8. Scheduled CI job running `sync-upstream.sh` against `jazzy` and opening a PR when contract tests pass.
9. Rounded wheel colliders in `import_robot.py` (Phase 5 finding): rotation in place slips ~7 %
   on the URDF's flat 5 cm wheel cylinders; wheel damping and friction did not change it
   (`docs/guides/isaac-sim.md`, "Known limitations").

---

## Appendix A - Host setup

```bash
# ROS 2 Jazzy already at /opt/ros/jazzy; Isaac Sim 6.2.0 at ~/apps/robotics/isaacsim
sudo apt update && sudo apt install -y \
  python3-vcstool python3-rosdep python3-colcon-common-extensions pipx clang-format tmux \
  ros-jazzy-realsense2-description ros-jazzy-dual-laser-merger \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-moveit \
  ros-jazzy-teleop-twist-keyboard ros-jazzy-xacro
pipx install ruff==0.17.6   # no apt package on noble; version pinned in scripts/lib/deps.sh
# Check each with `apt-cache policy <pkg>`; build any missing one from source via deps.repos
# and note it in docs/guides/getting-started.md.

git clone --recurse-submodules <repo-url> aiworker-pkgs && cd aiworker-pkgs
./scripts/setup.sh
./scripts/dev.sh build
source scripts/lib/env.sh            # /opt/ros/jazzy + overlay + ISAACSIM_PATH + Fast DDS
./scripts/dev.sh doctor
ros2 run ffw_isaac_bringup import_robot
ros2 launch ffw_isaac_bringup bringup.launch.py world:=test_arena teleop:=true
```

Run everything, Isaac included, from a terminal where `scripts/lib/env.sh` was sourced. Isaac then
uses the system Jazzy libraries, which is required for the in-process Controller Manager to load
`ffw_swerve_drive_controller` from our overlay.

## Appendix B - Coding standards (summary)

- Python: root ruff config; double quotes; type hints on public functions; module docstrings say
  why the module exists and what it deliberately does not do (grove-g1 tone).
- Launch files compute in `OpaqueFunction`s and fail on bad input with a clear message.
- Tunable numbers live in YAML under `config/`, with units in the key or a comment.
- Comments give reasons and measured values, not a restatement of the code.
- C++ (if ever needed): root clang-format/clang-tidy, C++20, `aiw_target_defaults()`.
- XML/YAML: 2-space indent; `ament_cmake_xmllint` on package.xml, SRDF and URDF snippets.
- Tests: pytest for logic, `launch_testing` for graphs; labels `mock` / `simulator`; simulator suites
  take `RESOURCE_LOCK isaac_sim`; thresholds carry the measured value in a comment.
- Package READMEs follow grove-g1: purpose, mermaid data flow, launch table, args, running, tests.

## Appendix C - Starter skeletons

`workspace/src/ffw_isaac_bringup/CMakeLists.txt`

```cmake
cmake_minimum_required(VERSION 3.16)
project(ffw_isaac_bringup)

include(${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/aiw_common.cmake)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY launch config worlds isaac DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/import_robot scripts/wait_for_sim.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)

  set(_env "FFW_ISAAC_BRINGUP_SRC=${CMAKE_CURRENT_SOURCE_DIR}")
  foreach(_t description_variants controller_contract controllers_merge gains_units gains_interfaces)
    ament_add_pytest_test(test_${_t} test/test_${_t}.py ENV ${_env})
  endforeach()

  add_launch_test(test/test_robot_mock_bringup.launch.py TARGET test_robot_mock_bringup TIMEOUT 120)
  set_tests_properties(test_robot_mock_bringup PROPERTIES LABELS mock)

  add_launch_test(test/test_control_gate.launch.py TARGET test_control_gate TIMEOUT 400)
  set_tests_properties(test_control_gate PROPERTIES
    LABELS simulator RESOURCE_LOCK isaac_sim COST 50)

  aiw_add_lint_tests()
endif()

ament_package()
```

`workspace/deps.repos` (SHAs filled by `sync-upstream.sh`)

```yaml
repositories:
  utils/dynamixel_hardware_interface:
    type: git
    url: https://github.com/ROBOTIS-GIT/dynamixel_hardware_interface.git
    version: <sha>
  robotis_hand:
    type: git
    url: https://github.com/ROBOTIS-GIT/robotis_hand.git
    version: <sha>
  robotis_interfaces:
    type: git
    url: https://github.com/ROBOTIS-GIT/robotis_interfaces.git
    version: <sha>
  cyclo_control:
    type: git
    url: https://github.com/ROBOTIS-GIT/cyclo_control.git
    version: <sha>
```

`isaac/control.py` (sketch; confirm names against `ur10_ros2_control_demo.py` on 6.2.0)

```python
"""Hosts the SG2's ros2_control Controller Manager inside Isaac Sim.

The manager is stepped by physics, so controllers see the same time the simulation does. Command
interfaces come from the USD drives that gains.py authored before Play; nothing here chooses them.
"""

import omni.graph.core as og

from . import node_types as nt


def build_control_graph(articulation_root: str, controllers_yaml: str) -> None:
    og.Controller.edit(
        {"graph_path": "/World/Graphs/ros2_control", "evaluator_name": "execution"},
        {
            og.Controller.Keys.CREATE_NODES: [
                ("tick", nt.ON_PLAYBACK_TICK),
                ("manager", nt.ROS2_CONTROL_MANAGER),
            ],
            og.Controller.Keys.CONNECT: [("tick.outputs:tick", "manager.inputs:execIn")],
            og.Controller.Keys.SET_VALUES: [
                ("manager.inputs:targetPrim", articulation_root),
                ("manager.inputs:controllerConfig", controllers_yaml),
                ("manager.inputs:urdfPath", ""),  # falls back to isaac:sourceUrdf
                ("manager.inputs:namespace", ""),
                ("manager.inputs:publishRobotDescription", False),  # RSP owns /robot_description
                ("manager.inputs:useSimTime", True),
            ],
        },
    )
```

## Appendix D - Troubleshooting checklist (seed for `docs/guides/isaac-sim.md`)

| Symptom | First checks |
|---|---|
| No `/clock` in ROS | Isaac started from a terminal with `scripts/lib/env.sh` sourced? same `ROS_DOMAIN_ID`? timeline playing? |
| `/controller_manager` missing | `ROS2ControlManager` setup error is latched: read the Isaac log, fix YAML/USD, restart (not Stop/Play) |
| `swerve_drive_controller` fails to load | overlay sourced in the Isaac process? (`sim_app.py` prints `AMENT_PREFIX_PATH`); ADR-0001 |
| A controller rejects its interfaces | wrong drive class in `drive_gains.yaml` (position needs stiffness > 0; velocity needs stiffness 0) |
| Robot sinks or jitters | solver iterations, base collider, gain units (per degree in USD) |
| Base drifts or spins | steering alignment thresholds, wheel friction, steering gains |
| Only one gripper finger moves | `PhysxMimicJointAPI` missing on followers: re-import with `--force` |
| No `/scan_left` | RTX lidar needs rendering even headless; tickRate; camera gizmo known issue (cameras-visible flag) |
| Everything stopped after pressing Stop | expected: the Controller Manager is torn down; restart the launch |
| Nav2 TF timeouts | a node without `use_sim_time: true`; run `test_sim_time_everywhere` |
