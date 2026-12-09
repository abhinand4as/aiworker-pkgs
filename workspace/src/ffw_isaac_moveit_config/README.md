# ffw_isaac_moveit_config

MoveIt 2 configuration and launch for the ROBOTIS AI Worker FFW-SG2 in Isaac Sim 6.2.0, on top of
[`ffw_isaac_bringup`](../ffw_isaac_bringup/README.md) (architecture 7.3). Plan and execute arm,
gripper, head and lift motions from RViz's MotionPlanning panel; the trajectories run on the same
JointTrajectoryControllers that Isaac's in-process Controller Manager hosts.

Our own configuration, seeded from upstream `ffw_moveit_config`'s SG2 files and expected to diverge
from them. Each config file says where it differs from upstream and why.

| File | Seeded from (upstream `ffw_moveit_config`) | Ours |
|---|---|---|
| [`config/ffw_sg2.srdf`](config/ffw_sg2.srdf) | `config/sg2/robot.srdf` | + `both_arms`, `gripper_{l,r}`, `arm_{l,r}_lift`; end effectors; named states; collision block generated |
| [`config/joint_limits.yaml`](config/joint_limits.yaml) | `config/sg2/joint_limits.yaml` | + gripper joints |
| [`config/kinematics.yaml`](config/kinematics.yaml) | `config/common/kinematics.yaml` | KDL; + `arm_{l,r}_lift`; − `lift` (not a chain) |
| [`config/moveit_controllers.yaml`](config/moveit_controllers.yaml) | `config/common/moveit_controllers.yaml` | arm controllers list their gripper joint (8 joints, as the JTCs) |
| `config/{ompl,chomp,pilz_industrial_motion_planner}_planning.yaml`, `pilz_cartesian_limits.yaml` | `config/common/` | unchanged copies |
| [`config/sensors_3d.yaml`](config/sensors_3d.yaml) | — | empty: no octomap in v1 |
| [`config/moveit.rviz`](config/moveit.rviz) | `config/common/moveit.rviz` | MotionPlanning on `arm_l`, `/scan` |

Status: v0.1.0. See [docs/guides/moveit.md](../../../docs/guides/moveit.md) for the walkthrough
and measured numbers. With Nav2 in the same stack and one RViz:
[`scripts/demos/nav-and-moveit.sh`](../../../scripts/demos/nav-and-moveit.sh).

## Planning groups

| Group | Definition | Named states |
|---|---|---|
| `arm_l`, `arm_r` | chain `arm_base_link` -> `end_effector_{l,r}_link` (7 joints) | `home`, `ready` |
| `both_arms` | subgroups `arm_l` + `arm_r` | `home`, `ready` |
| `gripper_l`, `gripper_r` | `gripper_{l,r}_joint1` + its three mimic followers | `open`, `close` |
| `arm_l_lift`, `arm_r_lift` | chain `base_link` -> `end_effector_{l,r}_link` (lift + 7) | — |
| `head` | chain `arm_base_link` -> `head_link2` | `home` |
| `lift` | `lift_joint` | `home` |

- `home`: every joint at 0, where Isaac spawns the robot (arms hanging, lift at the top).
- `ready`: elbows at 90°, grippers pointing forward about 1.11 m above the floor and 0.58 m ahead
  of `base_link`.
- `open` = 0 rad; `close` = 1.0 rad, short of the 1.1 rad hard stop.
- End effectors `eef_l` / `eef_r` on `end_effector_{l,r}_link` (RViz's interactive markers).
- Planning frame `base_link`, no virtual joint; the six swerve joints are passive.

## Data flow

```mermaid
flowchart LR
  RVIZ["RViz<br/>MotionPlanning"] -- "/move_action" --> MG["move_group<br/>OMPL / Pilz / CHOMP"]
  RSP["robot_state_publisher"] -. "TF" .-> MG
  subgraph BR["ffw_isaac_bringup (Isaac or mock hardware)"]
    JSB["joint_state_broadcaster"]
    JTC["arm_l / arm_r / head / lift<br/>JointTrajectoryControllers"]
  end
  JSB -- "/joint_states" --> MG
  MG -- "/&lt;ctrl&gt;/follow_joint_trajectory" --> JTC
  W["wait_for_controllers.py"] -. "gates" .-> MG
```

`arm_l_controller` carries `arm_l_joint1..7` and `gripper_l_joint1` (upstream's JTC layout), so an
arm plan and a gripper plan both execute through it as partial goals
(`allow_partial_joints_goal: true` upstream). `both_arms` plans split across both arm controllers.

move_group starts only after `wait_for_controllers.py` sees the four trajectory controllers
active: MoveIt's simple controller manager looks for each action server once, at startup, and
Isaac takes 35-60 s to come up.

## Launch files

### `moveit_sim.launch.py`

The entry point: `ffw_isaac_bringup` bringup + move_group + RViz.

| Arg | Default | Meaning |
|---|---|---|
| `hardware` | `isaac` | `isaac`: Isaac Sim hosts the controllers; `mock`: `ros2_control_node` + mock components, wall time, no GPU |
| `world` | `test_arena` | `ffw_isaac_bringup` world: a name in its `worlds/`, a USD path or a URL |
| `spawn` | `table` | spawn preset in `ffw_isaac_bringup`'s `spawn.yaml` (`test_arena`: `default`, `table`) |
| `headless` | `false` | Isaac without UI |
| `rviz` | `true` | RViz with `config/moveit.rviz` |
| `teleop` | `false` | `teleop_twist_keyboard` in an xterm, publishing `/cmd_vel` |
| `pipeline` | `ompl` | default planning pipeline: `ompl`, `pilz_industrial_motion_planner` or `chomp` (all three are loaded) |
| `regenerate_usd` | `auto` | `auto`: re-import the robot USD when stale; `always`; `never` |
| `run_dir` | `` | bring-up run directory (controllers YAML, `sim_status.json`); empty: new |

MoveIt's configuration is built (and the URDF validated) before Isaac starts.

### `move_group.launch.py`

move_group alone, for a bring-up that is already running.

| Arg | Default | Meaning |
|---|---|---|
| `use_sim_time` | `true` | `false` only with `ffw_isaac_bringup` `hardware:=mock` (wall time) |
| `pipeline` | `ompl` | default planning pipeline |

### `moveit_rviz.launch.py`

RViz with the MotionPlanning display, for a running move_group.

| Arg | Default | Meaning |
|---|---|---|
| `use_sim_time` | `true` | `false` only with `ffw_isaac_bringup` `hardware:=mock` (wall time) |

## Running

```bash
source scripts/lib/env.sh
./scripts/demos/moveit.sh                     # Isaac, test arena, robot at the table
ros2 launch ffw_isaac_moveit_config moveit_sim.launch.py hardware:=mock   # no simulator

# Or add MoveIt to a bring-up that is already running:
ros2 launch ffw_isaac_moveit_config move_group.launch.py
ros2 launch ffw_isaac_moveit_config moveit_rviz.launch.py
```

In RViz: pick a Planning Group (`arm_l`, `gripper_l`, `both_arms`, ...), drag the interactive
marker or choose a named Goal State, then Plan & Execute. Planning and execution start at 10 %
speed (`joint_limits.yaml`); raise the scaling sliders in the panel for faster motion.

## Collision matrix

The `<disable_collisions>` block of the SRDF is generated; everything else in the SRDF is written
by hand. After a URDF change (an upstream bump), regenerate it with the overlay sourced:

```bash
python3 workspace/src/ffw_isaac_moveit_config/tools/update_collision_matrix.py           # rewrite
python3 workspace/src/ffw_isaac_moveit_config/tools/update_collision_matrix.py --check   # exit 1 if stale
```

The rules (the Setup Assistant's, written down): `Adjacent` (one rigid body, or joined by one
movable joint), `Gripper linkage` (every pair within one gripper: the fingers touch when it
closes), `Default` (in collision with every joint at 0) and `Always` (in collision in all of 2000
random states). Pairs that merely never collided in sampling stay enabled, as upstream keeps them:
the cross-arm and arm-body checks matter most for a two-armed robot. The current matrix equals
upstream's 68 pairs plus one `Default` pair (`arm_base_link` / `head_link2`).

`.setup_assistant` lets MoveIt Setup Assistant open the package, but saving from it rewrites the
SRDF without these comments and with its own matrix; prefer editing by hand.

## Topics and actions

| Name | Type | Direction |
|---|---|---|
| `/joint_states` | `sensor_msgs/JointState` | in (from `joint_state_broadcaster`) |
| `/robot_description_semantic` | `std_msgs/String` | out (move_group; `/robot_description` stays RSP's) |
| `/monitored_planning_scene`, `/display_planned_path` | MoveIt | out (RViz) |
| `/move_action` | `moveit_msgs/action/MoveGroup` | server (move_group) |
| `/{arm_l,arm_r,head,lift}_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | client (move_group) |

## Tests

| Test | Tier | Checks |
|---|---|---|
| `test_srdf_contract` | 1 | groups and their joints against `robot_spec`; named states inside limits and free of self-collision; collision pairs name real links and include every adjacent / gripper pair; MoveIt controllers = the merged controller YAML's joints; every planned joint has one controller, limits and (for chains) IK |
| `test_launch_args` | 1 | launch files documented here with matching args; `use_sim_time` default; built parameters (RSP URDF, our SRDF, no `/robot_description` publishing, controllers not managed, three pipelines) |
| `test_moveit_mock_execute` | 2 (`mock`) | mock hardware + move_group: `arm_l` to `ready`, `gripper_l` to `close` via MoveGroup |
| `test_moveit_execute` | 3 (`simulator`) | Isaac, `test_arena` at the table: `arm_l` to `ready` (< 0.02 rad), `gripper_l` close then open (followers < 0.05 rad), `both_arms` to `ready` |

```bash
./scripts/dev.sh test ffw_isaac_moveit_config       # tiers 1-2
./scripts/dev.sh test-sim ffw_isaac_moveit_config   # tier 3, Isaac Sim 6.2.0 + GPU
```
