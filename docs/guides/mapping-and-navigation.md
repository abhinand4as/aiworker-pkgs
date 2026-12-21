# Mapping and navigation

How to build a map of a world with slam_toolbox, save it, and navigate on it with AMCL and Nav2
in Isaac Sim 6.2.0. Design background: [architecture 7.2](../architecture.md#72-ffw_isaac_navigation);
package reference: [`ffw_isaac_navigation` README](../../workspace/src/ffw_isaac_navigation/README.md);
simulator basics: [isaac-sim.md](isaac-sim.md). For a larger world (8 rooms, 10 doors, 44
obstacles) with a ready map and a 9-goal check, see [nav-rooms.md](nav-rooms.md).

Every command below runs in a terminal where `source scripts/lib/env.sh` was run first (Isaac must
inherit the sourced ROS and overlay, [isaac-sim.md](isaac-sim.md#environment-why-the-shell-matters)).

## 1. Build a map

```bash
./scripts/demos/mapping.sh                       # = nav_sim.launch.py mode:=mapping teleop:=true
```

Isaac opens the test arena, RViz opens with the `map` fixed frame, and a teleop xterm takes
keyboard input (`i`/`,` forward/back, `J`/`L` sideways with shift, `j`/`l` turn). The navigation
nodes start about 35 s after launch, once the controllers are active and `/scan` flows
(`wait_for_robot.py`); until then RViz reports no `map` frame.

Drive slowly (the default 0.5 m/s is fine), let the map in RViz close around each room, and turn
on the spot once per room so the lidars see every wall. slam_toolbox redraws `/map` every 2 s.

The map frame is where the robot stood when mapping started, not the world origin.

## 2. Save it

In a second sourced terminal, while mapping still runs:

```bash
ros2 run ffw_isaac_navigation save_map           # world test_arena, spawn default
ros2 run ffw_isaac_navigation save_map --world empty --spawn-x 1.0   # other start poses
```

`save_map` calls `map_saver_cli` and then moves the map's origin by the pose mapping started from
(the spawn preset in `ffw_isaac_bringup`'s `spawn.yaml`, or `--spawn-x/--spawn-y`), so the saved
map is in **world coordinates**. With a `--symlink-install` build (what `dev.sh build` does) it
writes straight into the package's source `maps/`, ready to commit; otherwise pass `--out-dir`.

Why world coordinates: in localization mode AMCL then starts at the spawn pose from `spawn.yaml`
for any preset (`spawn:=table` too), without a manual "2D Pose Estimate", and map coordinates in
RViz are the same numbers as positions in Isaac and `tools/build_test_arena.py`. Nav2 map files
cannot rotate, so start mapping at yaw 0 (`save_map` refuses otherwise).

## 3. Navigate

```bash
./scripts/demos/navigation.sh                    # = nav_sim.launch.py mode:=localization nav:=true
./scripts/demos/navigation.sh spawn:=table       # AMCL follows the spawn preset
```

AMCL loads `maps/<world>.yaml` (or `map:=<file>`) and starts at the spawn pose. Click **Nav2
Goal** in RViz and drag to set a heading. The SG2 is holonomic, but on the way it drives facing
its path: MPPI's `Omni` model with `PathAngleCritic` and `PreferForwardCritic` (from upstream's
`CurveController`) and sideways speed capped at 0.12 m/s for corrections. Within 1.5 m of the goal
those critics switch off, so a goal beside the robot is reached by strafing, without turning. Goals behind the inner wall go through
the 1.2 m doorway (the costmaps use the SG2's 0.67 x 0.64 m footprint, not a 0.88 m circle).

Teleop and Nav2 both write `/cmd_vel`, so `nav:=true teleop:=true` is refused (one writer at a
time, architecture 3.1).

## What was measured

Numbers from the tier-3 suites (`./scripts/dev.sh test-sim ffw_isaac_navigation`), dev machine
(RTX 5070 Ti Laptop), 2026-12-09:

| What | Measured | Test threshold |
|---|---|---|
| Mapping `test_arena` (scripted drive through both rooms, 81 s sim, RTF 0.92) | 113.7-114.7 m^2 of 120 m^2 known; 96-97 % of occupied cells within 0.1 m of a wall or obstacle; doorway 100 % free | > 90 m^2; >= 95 %; >= 80 % free, none occupied (`test_slam_map`) |
| `save_map` origin | equals slam_toolbox's origin + spawn pose, to `map_saver_cli`'s 1 mm rounding | 1.5 mm |
| Goal past the doorway, (-3, 0) -> (2.8, 0.5) | 32.5 s sim; 0.058 m, 0.006 rad from the goal by ground truth; AMCL within 0.09 m; no recovery behaviour | 120 s; 0.25 m, 0.25 rad (`test_navigate_to_pose`) |
| Goal 1 m to the left, same yaw | reached in 3.8 s by strafing; heading change 0.001 rad; stops 0.17-0.20 m short (inside the 0.2 m goal tolerance). With `vy_max` 0.12 (2026-12-18): 7.4-7.5 s, heading change 0.006-0.010 rad, final error 0.223-0.236 m | < 0.2 rad; < 0.25 m (`test_holonomic_goal`) |
| Heading vs direction of travel (2026-12-18, `|atan2(vy, vx)|` of `/odom` while moving) | doorway goal: 6 deg mean, 29 deg worst (40 deg mean before the heading critics); 32.6 s sim, 0.047 m / 0.010 rad from the goal | — |
| MPPI control loop | 20 Hz held (Nav2 1.3's solver budget; upstream's ran at 6.7 Hz next to Isaac) | — |

**The swerve deadband.** `ffw_swerve_drive_controller` zeroes each `/cmd_vel` axis below
`linear_vel_deadband` / `angular_vel_deadband`, 0.1 by default, and upstream does not set them.
Nav2 commands less than that near obstacles and goals, so the robot first stood still in front of
the doorway for 27 s (MPPI asked for (0.077, 0.056) m/s; the base received zero) and cut the door
frame (a (0.2, 0.09) command became (0.2, 0)). `ffw_isaac_bringup`'s `controllers_isaac.yaml`
sets both to 0.01; `test_frames_contract` keeps them below Nav2's slowest useful command. The real
robot on upstream's values would behave as the simulator did before the change.

## Tuning

Change values in `workspace/src/ffw_isaac_navigation/config/*.yaml` (each changed key carries a
comment saying why and what it measured), or for one run with `params_overrides`:

```bash
./scripts/demos/navigation.sh \
  params_overrides:='{"controller_server": {"ros__parameters": {"FollowPath": {"vx_max": 0.3}}}}'
```

The override is JSON shaped like the YAML files; unknown node names, and anything that sets
`use_sim_time` false, fail the launch before Isaac starts. Contract tests
(`test_frames_contract`) keep frames, topics, footprint and velocity limits consistent with
`swerve_drive_controller`: MPPI limits must stay within the velocity smoother's
(`[0.5, 0.5, 1.0]`), which stay within the controller's.

## Troubleshooting

| Symptom | First checks |
|---|---|
| RViz: "Frame [map] does not exist" for a minute | expected while Isaac loads; `wait_for_robot` logs what it still waits for |
| `wait_for_robot`: robot not ready | the bring-up failed: read the Isaac log (`ffw_isaac_bringup` README); `ros2 control list_controllers` |
| Map smeared or doubled | driving too fast while turning; odometry is checked against ground truth by `ffw_isaac_bringup`'s `test_odom_drift` |
| AMCL particles far from the robot | map not in world coordinates (saved without `save_map`, or with the wrong `--spawn`); or the robot was moved in Isaac: use "2D Pose Estimate" |
| Goal aborted at the doorway | inflation or footprint changed: `test_frames_contract`; costmaps in RViz |
| Robot does not move, plan shown | another `/cmd_vel` writer? `ros2 topic info /cmd_vel` should list one publisher (`velocity_smoother`); commands below the swerve deadband (`ros2 param get /swerve_drive_controller linear_vel_deadband`, 0.01 expected) |
| Nav2 TF timeouts | a node without sim time: `test_sim_time_everywhere`; `ros2 param get <node> use_sim_time` |
