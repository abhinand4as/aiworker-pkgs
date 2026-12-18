# ffw_isaac_navigation

Mapping, localization and holonomic Nav2 navigation for the ROBOTIS AI Worker FFW-SG2 in Isaac Sim
6.2.0, on top of [`ffw_isaac_bringup`](../ffw_isaac_bringup/README.md) (architecture 7.2).

- **Mapping**: slam_toolbox (online async) on `/scan`, from upstream's
  `mapper_params_online_sync.yaml` ([`config/slam_mapping.yaml`](config/slam_mapping.yaml)).
- **Localization**: map_server + AMCL with `nav2_amcl::OmniMotionModel` on a committed map
  ([`config/localization.yaml`](config/localization.yaml)); AMCL starts at the robot's spawn pose.
- **Navigation**: Nav2 with SmacPlanner2D and one MPPI controller, `motion_model: "Omni"`, seeded
  from upstream's `navigation_mppi.yaml` ([`config/nav2_params.yaml`](config/nav2_params.yaml)),
  with the SG2's footprint polygon instead of upstream's 0.44 m radius, so it can pass a 1.2 m
  doorway in any heading. On the way the SG2 faces its direction of travel (`PathAngleCritic`,
  `PreferForwardCritic`, `vy_max` 0.12); within 1.5 m of the goal those critics are off, so a goal
  beside the robot is reached by strafing.

Each config file says, key by key, where it differs from upstream and why. Every node runs on sim
time (`test_sim_time_everywhere`).

Status: v0.1.0. slam_toolbox maps `test_arena` (a committed map, in the world frame), AMCL
localizes on it from any spawn preset, and Nav2 drives through the 1.2 m doorway and strafes to
goals beside the robot. Measured (tier 3, 2026-12-09): doorway goal in 32.5 s sim, 0.058 m /
0.006 rad from it by ground truth; a goal 1 m to the left reached with 0.001 rad of heading change.
With the heading critics (2026-12-18) the SG2 drives the doorway goal facing its path (6 deg mean
heading error, was 40 deg) in 32.6 s; the sideways goal takes 7.5 s and still turns < 0.01 rad.
Numbers and walkthrough: [docs/guides/mapping-and-navigation.md](../../../docs/guides/mapping-and-navigation.md).
With MoveIt in the same stack and one RViz:
[`scripts/demos/nav-and-moveit.sh`](../../../scripts/demos/nav-and-moveit.sh).

## Data flow

```mermaid
flowchart LR
  subgraph BR["ffw_isaac_bringup (Isaac + controllers)"]
    SW["swerve_drive_controller"]
    MRG["dual_laser_merger"]
  end
  MRG -- "/scan" --> SLAM["slam_toolbox<br/>(mode:=mapping)"]
  MRG -- "/scan" --> AMCL["map_server + AMCL<br/>(mode:=localization)"]
  MRG -- "/scan" --> CM["costmaps"]
  SW -- "/odom, TF odom->base_link" --> NAV
  SLAM -- "/map, TF map->odom" --> NAV
  AMCL -- "/map, TF map->odom" --> NAV
  subgraph NAV["Nav2 (nav:=true)"]
    CM --> PL["planner_server<br/>SmacPlanner2D"]
    CM --> CT["controller_server<br/>MPPI Omni"]
    BT["bt_navigator"] --> PL & CT
    CT -- "cmd_vel_nav" --> VS["velocity_smoother"]
  end
  VS -- "/cmd_vel" --> SW
  RVIZ["RViz<br/>Nav2 Goal, 2D Pose Estimate"] -- "/goal_pose, /initialpose" --> BT & AMCL
```

`/cmd_vel` has one writer at a time (architecture 3.1): the velocity smoother when `nav:=true`,
teleop otherwise; `nav_sim.launch.py` refuses `nav:=true teleop:=true`. Nav2's controller and
behavior servers publish `cmd_vel_nav`. nav2_bringup's collision_monitor, route and docking
servers are not started (`ffw_isaac_navigation/stack.py` says why).

Startup: the navigation nodes wait for `wait_for_robot.py` (`/clock`, TF `odom -> base_link`,
`/scan`), so they come up once the controllers are active instead of logging timeouts while Isaac
loads.

## Launch files

| File | Starts |
|---|---|
| `nav_sim.launch.py` | the entry point: `ffw_isaac_bringup` `bringup.launch.py` + `nav_stack.launch.py` + RViz (`config/rviz/navigation.rviz`) |
| `nav_stack.launch.py` | `mode:=mapping` slam_toolbox or `mode:=localization` map_server + AMCL, `nav:=true` adds Nav2; after `wait_for_robot.py` |
| `slam.launch.py` | slam_toolbox only |
| `localization.launch.py` | map_server + AMCL only |
| `nav2.launch.py` | Nav2 servers + lifecycle manager only |

### `nav_sim.launch.py`

| Arg | Default | Meaning |
|---|---|---|
| `mode` | `mapping` | `mapping`: slam_toolbox; `localization`: map_server + AMCL on a committed map |
| `nav` | `false` | also start Nav2 (not with `teleop`) |
| `map` | `` | localization map `.yaml`; empty: `maps/<world>.yaml` |
| `world` | `test_arena` | `ffw_isaac_bringup` world: a name in its `worlds/`, a USD path or a URL |
| `spawn` | `default` | spawn preset in `ffw_isaac_bringup`'s `spawn.yaml` (`test_arena`: `default`, `table`) |
| `spawn_x` | `` | base x in m; empty: `spawn.yaml` |
| `spawn_y` | `` | base y in m; empty: `spawn.yaml` |
| `spawn_yaw` | `` | base yaw in rad; empty: `spawn.yaml` |
| `params_overrides` | `` | JSON shaped like `config/*.yaml`, merged over them (below) |
| `headless` | `false` | Isaac without UI |
| `rviz` | `true` | RViz with `config/rviz/navigation.rviz` |
| `teleop` | `false` | `teleop_twist_keyboard` in an xterm, publishing `/cmd_vel` (not with `nav`) |
| `regenerate_usd` | `auto` | `auto`: re-import the robot USD when stale; `always`; `never` |
| `run_dir` | `` | bring-up run directory (controllers YAML, `sim_status.json`); empty: new |

Navigation arguments are checked before Isaac starts: an unknown mode, a missing map or a bad
override fails the launch with a message.

### `nav_stack.launch.py`

| Arg | Default | Meaning |
|---|---|---|
| `mode` | `mapping` | as above |
| `nav` | `false` | also start Nav2 |
| `map` | `` | as above; only with `mode:=localization` |
| `world` | `test_arena` | names the map and the spawn pose AMCL starts from |
| `spawn` | `default` | as above |
| `spawn_x` | `` | as above |
| `spawn_y` | `` | as above |
| `spawn_yaw` | `` | as above |
| `params_overrides` | `` | as above |

### `slam.launch.py`

| Arg | Default | Meaning |
|---|---|---|
| `params_overrides` | `` | as above |

### `localization.launch.py`

| Arg | Default | Meaning |
|---|---|---|
| `world` | `test_arena` | as in `nav_stack.launch.py` |
| `spawn` | `default` | as above |
| `spawn_x` | `` | as above |
| `spawn_y` | `` | as above |
| `spawn_yaw` | `` | as above |
| `map` | `` | as above |
| `params_overrides` | `` | as above |

### `nav2.launch.py`

| Arg | Default | Meaning |
|---|---|---|
| `params_overrides` | `` | as above |

### `params_overrides`

JSON shaped like the YAML files, deep-merged over them into a per-run copy
(`$XDG_RUNTIME_DIR/aiw/<id>/nav/`). Each top-level key goes to the file that has it; an unknown key
or one that sets `use_sim_time` false fails the launch.

```bash
ros2 launch ffw_isaac_navigation nav_sim.launch.py mode:=localization nav:=true \
  params_overrides:='{"controller_server": {"ros__parameters": {"FollowPath": {"vx_max": 0.3}}}}'
```

## Maps

[`maps/`](maps/README.md) holds one map per committed world, **in the world frame**:
`scripts/save_map` shifts slam_toolbox's origin (the pose mapping started from) by the spawn pose.
So in `mode:=localization` the spawn pose from `spawn.yaml` is AMCL's initial pose, and map
coordinates are Isaac world coordinates.

## Running

```bash
source scripts/lib/env.sh
# Map: drive with teleop, then save (writes maps/<world>.{pgm,yaml} in the source tree).
ros2 launch ffw_isaac_navigation nav_sim.launch.py mode:=mapping teleop:=true
ros2 run ffw_isaac_navigation save_map                  # --world, --spawn, --name, --out-dir
# Navigate on the committed map: "Nav2 Goal" in RViz.
ros2 launch ffw_isaac_navigation nav_sim.launch.py mode:=localization nav:=true
# Or start the stack against a bringup that is already running:
ros2 launch ffw_isaac_navigation nav_stack.launch.py mode:=localization nav:=true
```

`scripts/demos/mapping.sh` and `scripts/demos/navigation.sh` (repository root) wrap the first and
third. Guide: [docs/guides/mapping-and-navigation.md](../../../docs/guides/mapping-and-navigation.md).

## Topics

| Topic | Type | Publisher |
|---|---|---|
| `/map` | `nav_msgs/OccupancyGrid` | slam_toolbox (mapping) or map_server (localization); transient local |
| TF `map -> odom` | | slam_toolbox (mapping) or AMCL (localization), never both |
| `/amcl_pose`, `/particle_cloud` | | AMCL |
| `/plan`, `/local_plan` | `nav_msgs/Path` | planner, controller |
| `/global_costmap/costmap`, `/local_costmap/costmap` | `nav_msgs/OccupancyGrid` | costmaps |
| `cmd_vel_nav` | `geometry_msgs/Twist` | controller_server, behavior_server (to the velocity smoother) |
| `/cmd_vel` | `geometry_msgs/Twist` | velocity_smoother (subscriber: `swerve_drive_controller`) |
| `/navigate_to_pose`, `/navigate_through_poses` | action | bt_navigator |

Subscribed: `/scan` (best effort), `/odom`, `/clock`, `/goal_pose`, `/initialpose`.

## Tests

| Test | Tier / label | Checks |
|---|---|---|
| `test_sim_time_everywhere` | 1 | every node block in `config/*.yaml` sets `use_sim_time: true`; no config file escapes the check; every launch file sets the global `use_sim_time` before starting anything |
| `test_frames_contract` | 1 | SLAM, AMCL, costmaps, BT navigator and behaviors use `swerve_drive_controller`'s `base_link`/`odom` and `/odom`; `/scan` everywhere; MPPI `Omni`, AMCL omni model; footprint equals `robot_spec.BASE_FOOTPRINT`, no `robot_radius`; inflation covers it; MPPI <= velocity smoother <= swerve limits; heading critics present and off for a 1 m sideways goal, `vy_max` < `vx_max`; lifecycle node lists match the files |
| `test_nav_params` | 1 | overrides go to their file, unknown nodes and wall time rejected, computed values then overrides; maps resolve; `world_origin` shift and its yaw refusal |
| `test_launch_args` | 1 | every launch file loads; declared args match the tables above |
| `test_slam_map` | 3, `simulator` | scripted drive through both rooms (ground-truth feedback): known area, doorway free, occupied cells on the arena's solids; `save_map` origin = map origin + spawn |
| `test_navigate_to_pose` | 3, `simulator` | AMCL on `maps/test_arena.yaml`; goal past the doorway succeeds within 120 s sim, < 0.25 m / 0.25 rad from it by ground truth |
| `test_holonomic_goal` | 3, `simulator` | goal 1 m to the left, same yaw: succeeds, heading never changes by 0.2 rad or more |

Tier-3 suites share `test/nav_harness.py`, built on `ffw_isaac_bringup`'s `test/sim_harness.py`
(read from the sibling source package; CMake passes `FFW_ISAAC_BRINGUP_SRC`). Each starts its own
`nav_sim.launch.py` headless in `test_arena` and writes `<run_dir>/results.json`.

```bash
./scripts/dev.sh test ffw_isaac_navigation        # tier 1
./scripts/dev.sh test-sim ffw_isaac_navigation    # tier 3: Isaac Sim 6.2.0 + GPU
```
