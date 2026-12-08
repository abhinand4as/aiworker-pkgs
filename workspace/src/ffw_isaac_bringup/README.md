# ffw_isaac_bringup

Brings up the ROBOTIS AI Worker FFW-SG2 for Isaac Sim 6.2.0, or against `mock_components`
without a simulator. It adapts upstream `ai_worker` at launch time and never edits it
(architecture 6.2):

- `ffw_isaac_bringup.description` renders upstream's SG2 xacro (`use_sim:=true`) and derives one
  URDF per consumer: `for_rsp` (robot_state_publisher, MoveIt), `for_import` (Isaac's URDF
  importer, Phase 3) and `for_mock` (`ros2_control_node` with `mock_components/GenericSystem`).
  `validate` compares each variant with `robot_spec`.
- `ffw_isaac_bringup.controllers` deep-merges upstream's controller YAML with
  [`config/controllers_isaac.yaml`](config/controllers_isaac.yaml) into one per-run file. Upstream
  repeats the top-level `/**:` key; the loader merges repeats as ROS does.
- `ffw_isaac_bringup.robot_usd` + `isaac/import_robot.py` import the SG2 into USD for Isaac Sim
  6.2.0 with the fixes PhysX needs, cached by content (`usd_cache`). `gains` resolves
  [`config/isaac/drive_gains.yaml`](config/isaac/drive_gains.yaml) per joint and converts it to
  USD units.
- `isaac/sim_app.py` runs the SG2 in Isaac Sim 6.2.0: world, robot, `/clock` and Isaac's
  in-process Controller Manager (`isaacsim.ros2.control`), which runs upstream's controllers,
  `ffw_swerve_drive_controller` included ([ADR-0001](../../../docs/decisions/0001-control-backend.md)).

Status: Phase 5. `bringup.launch.py world:=empty` stands the SG2 up in Isaac with all six
controllers active; it drives forward, sideways and in rotation, the arms, head, lift and grippers
track JointTrajectoryController goals, and `/odom` is checked against Isaac's ground truth
(measured numbers: [docs/guides/isaac-sim.md](../../../docs/guides/isaac-sim.md)).
`hardware:=mock` runs the same controllers without a simulator. Sensors (Phase 6) and the test
arena are not there yet.

## Data flow

```mermaid
flowchart LR
  XACRO["ffw_description<br/>SG2 xacro"] --> DESC["description.py<br/>for_rsp / for_mock"]
  UPY["ffw_bringup<br/>controller YAML"] --> MERGE["controllers.merge()"]
  OVL["controllers_isaac.yaml"] --> MERGE
  DESC -- "/robot_description" --> RSP["robot_state_publisher"]
  RSP -- "/robot_description" --> CM
  MERGE -- "run-dir controllers.yaml" --> CM["controller_manager<br/>(mock: ros2_control_node,<br/>isaac: inside Isaac)"]
  USD["robot USD + drive_gains.yaml"] --> PHYS["PhysX articulation<br/>(sim_app.py)"]
  CM <-- "read/write every 2nd physics step" --> PHYS
  PHYS -- "/clock" --> SP
  SP["spawners"] -- "load/activate" --> CM
  CM -- "/joint_states" --> RSP
  TEL["teleop / Nav2"] -- "/cmd_vel" --> CM
  CM -- "/odom, TF odom->base_link" --> RVIZ["RViz"]
  PHYS -- "/isaac/ground_truth/odom<br/>(gt_odom graph, no TF)" --> RVIZ
  SCANS["/scan_left, /scan_right"] --> MRG["dual_laser_merger"] -- "/scan" --> RVIZ
```

Robot USD (offline, cached):

```mermaid
flowchart LR
  XACRO["ffw_description<br/>SG2 xacro"] --> IMP["description.for_import()"]
  IMP --> KEY["usd_cache.cache_key()<br/>URDF + meshes + importer version<br/>+ import_robot.py + physics.yaml asset"]
  KEY -- "hit" --> CUR["assets/usd/ffw_sg2_rev1_follower/current"]
  KEY -- "miss" --> ISAAC["python.sh isaac/import_robot.py<br/>URDF Importer 3.11.12 + fixes + drop test"]
  PHY["physics.yaml (asset)"] --> ISAAC
  GAINS["drive_gains.yaml"] -- "holds the pose in the drop test" --> ISAAC
  ISAAC --> ENTRY["&lt;key12&gt;/ffw_sg2.usd<br/>manifest.json"] --> CUR
```

## Launch files

| File | Starts |
|---|---|
| `bringup.launch.py` | the entry point: `sim.launch.py` + `robot.launch.py` (`hardware:=mock`: robot only) |
| `sim.launch.py` | Isaac Sim with the SG2, `/clock` and the in-process Controller Manager |
| `robot.launch.py` | robot_state_publisher, spawners, `dual_laser_merger`, RViz, teleop; `ros2_control_node` with `hardware:=mock` |
| `rviz.launch.py` | RViz with `config/rviz/bringup.rviz` (fixed frame `odom`; `/odom` red, Isaac ground truth green) |

### `bringup.launch.py`

| Arg | Default | Meaning |
|---|---|---|
| `world` | `empty` | name in `worlds/` or a USD path (`test_arena` arrives in Phase 6) |
| `headless` | `false` | Isaac without UI |
| `rviz` | `true` | start RViz |
| `cameras` | `false` | camera sensors; accepted, no effect until Phase 6 |
| `hardware` | `isaac` | `isaac`: Isaac hosts the controllers; `mock`: no simulator (`robot.launch.py hardware:=mock`) |
| `regenerate_usd` | `auto` | `auto`: re-import the robot USD when stale; `always`; `never`: use the cached one |
| `teleop` | `false` | `teleop_twist_keyboard` in an xterm, publishing `/cmd_vel` |
| `robot_usd` | `` | another robot USD (e.g. cyclo_lab's `FFW_SG2.usd`), for diagnosis only, never tests or demos |
| `spawn_x` | `` | base x in m; empty: `config/isaac/spawn.yaml` |
| `spawn_y` | `` | base y in m; empty: `spawn.yaml` |
| `spawn_yaw` | `` | base yaw in rad; empty: `spawn.yaml` |
| `allow_untested_isaac` | `false` | start an Isaac other than 6.2.x |
| `run_dir` | `` | where this run's `controllers.yaml` and `sim_status.json` go; empty: a new dir under `$XDG_RUNTIME_DIR/aiw` |

### `sim.launch.py`

| Arg | Default | Meaning |
|---|---|---|
| `world` | `empty` | as above |
| `headless` | `false` | as above |
| `cameras` | `false` | as above |
| `regenerate_usd` | `auto` | as above |
| `robot_usd` | `` | as above |
| `spawn_x` | `` | as above |
| `spawn_y` | `` | as above |
| `spawn_yaw` | `` | as above |
| `allow_untested_isaac` | `false` | as above |
| `run_dir` | `` | as above |

Everything is resolved before Isaac starts, and bad input fails the launch with a message: world,
`spawn.yaml`, Isaac version, robot USD (imported if stale). When Isaac exits, the launch shuts down.

### `robot.launch.py`

| Arg | Default | Meaning |
|---|---|---|
| `hardware` | `isaac` | `isaac`: controllers run in Isaac's Controller Manager; spawners wait for `wait_for_sim.py`. `mock`: `ros2_control_node` + `mock_components`, wall time |
| `rviz` | `true` | start RViz |
| `teleop` | `false` | `teleop_twist_keyboard` in an xterm, publishing `/cmd_vel` |

Spawn order: `joint_state_broadcaster`, then `arm_l_controller arm_r_controller head_controller
lift_controller swerve_drive_controller` in one spawner. `ffw_robot_manager` and
`swerve_steering_initial_position_controller` are defined upstream and never spawned.

In mock mode robot_state_publisher publishes the `for_mock()` URDF, because Jazzy's
`ros2_control_node` reads its URDF only from `/robot_description`. Links and joints are identical
to `for_rsp()` (`test_rsp_and_mock_share_geometry`).

### `rviz.launch.py`

| Arg | Default | Meaning |
|---|---|---|
| `rviz_config` | `` | RViz config file; empty for `config/rviz/bringup.rviz` |
| `use_sim_time` | `true` | `false` only without a simulator (`hardware:=mock`) |

## Topics

| Topic | Type | Publisher |
|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | Isaac (`clock` graph, every physics step, 200 Hz); nothing else |
| `/robot_description` | `std_msgs/String` | robot_state_publisher (the in-process manager publishes none) |
| `/joint_states` | `sensor_msgs/JointState` | `joint_state_broadcaster` |
| `/cmd_vel` | `geometry_msgs/Twist` | teleop (subscriber: `swerve_drive_controller`) |
| `/odom` | `nav_msgs/Odometry` | `swerve_drive_controller` (also TF `odom -> base_link`) |
| `/isaac/ground_truth/odom` | `nav_msgs/Odometry` | Isaac (`gt_odom` graph, 200 Hz): true base pose relative to the spawn pose, frame `odom`, twist in `base_link`; tests and RViz only, never TF |
| `/scan` | `sensor_msgs/LaserScan` | `dual_laser_merger` from `/scan_left`, `/scan_right` |
| `/<arm_l,arm_r,head,lift>_controller/follow_joint_trajectory` | action | JTCs |

## Running

```bash
source scripts/lib/env.sh             # system Jazzy + overlay: Isaac must inherit both
ros2 launch ffw_isaac_bringup bringup.launch.py world:=empty
ros2 control list_controllers         # six controllers, all active (about 35 s after start)
ros2 launch ffw_isaac_bringup bringup.launch.py hardware:=mock teleop:=true   # no simulator
```

Never press Stop in the Isaac UI: it destroys the Controller Manager. Restart the launch instead.

## Isaac Sim app

`sim.launch.py` runs `$ISAACSIM_PATH/python.sh isaac/sim_app.py`, which:

1. enables `isaacsim.ros2.{core,bridge,nodes,control}` and checks every OmniGraph node type id in
   `isaac/node_types.py` against Isaac's registry (unknown id -> fail with near matches);
2. loads the Controller Manager backend and moves Isaac's bundled ROS prefixes
   (`isaacsim.ros2.{control,core}/jazzy`) behind the sourced ones. Isaac prepends them, which made
   pluginlib load Isaac's own builds of `joint_state_broadcaster` and the JTC next to the system
   `controller_manager`, and its sdformat URDF plugin, whose `libtinyxml2.so.9` is not loadable,
   so the manager could not parse any URDF. Behind ours, the prefix still provides the
   `IsaacSimSystem` hardware plugin, and every controller is the system or overlay build;
3. replaces `isaacsim.ros2.control` 0.1.6's URDF pruning with
   [`urdf_tree.py`](ffw_isaac_bringup/urdf_tree.py): Isaac's drops the fixed joints that mount the
   grippers on the wrists, and controller_manager then refuses a URDF with three roots;
4. opens the world, authors the physics scene from `physics.yaml` `scene` (200 Hz), references the
   robot USD at `/World/ffw_sg2`, applies the spawn pose and `drive_gains.yaml`;
5. builds the `clock` and `gt_odom` graphs (both on every physics step, so in on-demand graphs:
   Isaac fires *On Physics Step* only there) and the `ros2_control` graph (`ROS2ControlManager`,
   merged controller YAML, `publishRobotDescription: false`, `urdfPath` empty: it only adds
   `<sensor>` blocks, which the SG2 does not use), presses Play and logs `SIM READY` once the
   manager is configured;
6. writes `<run_dir>/sim_status.json` as it runs: sim time and the controller libraries it has
   loaded.

`/clock` ticks per physics step rather than per app frame because the Controller Manager stamps
`/joint_states`, `/odom` and TF with its ROS clock: per frame (~60 Hz) those stamps were quantised
to 15-20 ms and repeated across its 100 Hz updates.

`python.sh` starts Python as a child of bash without `exec`, so a signal from launch reaches bash
only. sim_app.py asks the kernel for SIGTERM when bash dies; launch's "failed to terminate ...
escalating to SIGTERM" on shutdown is that path, and Isaac then stops cleanly.

All Isaac API names live in `isaac/isaac_api.py` and `isaac/node_types.py`, each verified on
Isaac Sim 6.2.0.

## Robot USD

```bash
source scripts/lib/env.sh
ros2 run ffw_isaac_bringup import_robot            # ~20 s on a miss, instant on a hit
ros2 run ffw_isaac_bringup import_robot --force    # re-import even on a hit
```

Writes `workspace/assets/usd/ffw_sg2_rev1_follower/<key12>/` (root overridable with
`AIW_ASSET_DIR`) and points `current` at it:

| File | Content |
|---|---|
| `ffw_sg2.usd` | entry point (text USD): references `import/`, selects its `physx` variant, holds every fix |
| `import/` | URDF Importer output, never edited |
| `ffw_sg2_rev1_follower.urdf` | the import URDF (`isaac:sourceUrdf` points here) |
| `manifest.json` | key, ai_worker SHA, Isaac and importer versions, fixes, drop-test result; written last |
| `import.log` | full Isaac output |

The key covers the import URDF, every mesh it references, the importer version, `isaac/import_robot.py`
and the `asset` section of [`config/isaac/physics.yaml`](config/isaac/physics.yaml); changing any of
them re-imports. Fixes (architecture 7.1.1): PhysX mimic on the gripper followers, base collider
replaced by a box 3 cm above the ground, wheel colliders as spheres with a friction material, articulation solver and sleep settings,
then a drop test that must leave the robot on three wheels with the gripper followers tracking.

`robot_usd:=<path>` loads another USD instead (e.g. cyclo_lab's `FFW_SG2.usd`), for diagnosis
only.

Drive gains ([`config/isaac/drive_gains.yaml`](config/isaac/drive_gains.yaml)) are per radian (per
metre for `lift_joint`); `gains.py` converts to USD's per-degree units. The sim app applies them
before Play; they are never baked into the USD. Isaac's Controller Manager offers `position`,
`velocity` and `effort` on every driven joint and none on mimic followers (state only); the gains
must suit the interface each controller claims: stiffness > 0 for `position`, stiffness 0 with
damping for `velocity` (`test_gains_interfaces`; checked live by gate G2).

## Waiting for the simulator

`scripts/wait_for_sim.py [--timeout 180] [--controller-manager /controller_manager]` exits 0 once
`/clock` has advanced 0.5 s and `list_controllers` answers, 1 otherwise. It gates the spawners in
`hardware:=isaac`.

## Tests

| Test | Tier / label | Checks |
|---|---|---|
| `test_description_variants` | 1 | each variant validates; import meshes exist; mock hardware; rsp and mock share geometry |
| `test_controller_contract` | 1 | controller joints and interfaces vs URDF; one controller per joint; swerve offsets and wheel radius vs URDF; sim time after merge |
| `test_controllers_merge` | 1 | repeated keys merged; overlay wins; other keys untouched; output loads as ROS params |
| `test_launch_args` | 1 | every launch file loads; declared args match the tables above |
| `test_gains_units` | 1 | per-radian -> per-degree conversion pinned; lift unconverted; malformed YAML rejected; each joint in exactly one group |
| `test_gains_interfaces` | 1 | gain class of every joint matches its controller's command interface and upstream's ros2_control; followers only for mimic joints |
| `test_usd_cache` | 1 | key changes with URDF, mesh bytes, importer version, import script, physics asset section, and nothing else; layout; manifest and `current` |
| `test_robot_mock_bringup` | 2, `mock` | all six controllers active within 30 s; never-spawned controllers absent |
| `test_spawn` | 1 | shipped `spawn.yaml` loads for every world; overrides; malformed entries and non-controllable joints rejected |
| `test_urdf_tree` | 1 | the replacement URDF pruning keeps fixed-mounted grippers (minimal tree and the SG2), drops stray components, otherwise leaves the URDF alone |
| `test_swerve_mock` | 2, `mock` | `/cmd_vel` x and y move `/odom` and TF `odom -> base_link` |
| `test_control_gate` | 3, `simulator` | the Phase 4 gate G1-G7 on `world:=empty`; prints and writes `gate_results.json` with the evidence |
| `test_sim_topics` | 3, `simulator` | `/clock` monotonic (reports RTF); `/joint_states` >= 50 Hz sim with all 31 movable joints; TF `odom -> base_link`, `base_link -> end_effector_l_link`; base z steady within 1 cm over 10 s |
| `test_swerve_drive` | 3, `simulator` | from rest, `vx` 0.3, `vy` 0.2, `wz` 0.5 for 5 s each: ground truth within 15 % of command, cross-axis drift < 0.10 m / 0.10 rad |
| `test_odom_drift` | 3, `simulator` | 2 x 2 m holonomic square at 0.3 m/s: `/odom` vs ground truth < 5 % of the path |
| `test_arm_tracking` | 3, `simulator` | 3 s JTC goals on both arms, head and lift succeed; final error < 0.02 rad (lift 0.005 m) |
| `test_gripper_mimic` | 3, `simulator` | both grippers close and open; followers within 0.05 rad of their targets in 2 s |

Tier-3 suites share `test/sim_harness.py`: each starts its own `bringup.launch.py world:=empty`
headless, spins its node in a background executor, and writes `<run_dir>/results.json` with the
measured values; thresholds carry the values measured on the dev machine.

```bash
./scripts/dev.sh test ffw_isaac_bringup        # tiers 1-2
./scripts/dev.sh test-sim ffw_isaac_bringup    # tier 3: Isaac Sim 6.2.0 + GPU, about 4 min
```
