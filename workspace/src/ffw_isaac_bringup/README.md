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

Status: Phase 2. `hardware:=mock` works end to end. `hardware:=isaac` waits for a simulator that
Phase 4 adds (`sim.launch.py`).

## Data flow

```mermaid
flowchart LR
  XACRO["ffw_description<br/>SG2 xacro"] --> DESC["description.py<br/>for_rsp / for_mock"]
  UPY["ffw_bringup<br/>controller YAML"] --> MERGE["controllers.merge()"]
  OVL["controllers_isaac.yaml"] --> MERGE
  DESC -- "/robot_description" --> RSP["robot_state_publisher"]
  RSP -- "/robot_description" --> CM
  MERGE -- "run-dir controllers.yaml" --> CM["controller_manager<br/>(mock: ros2_control_node,<br/>isaac: inside Isaac)"]
  SP["spawners"] -- "load/activate" --> CM
  CM -- "/joint_states" --> RSP
  TEL["teleop / Nav2"] -- "/cmd_vel" --> CM
  CM -- "/odom, TF odom->base_link" --> RVIZ["RViz"]
  SCANS["/scan_left, /scan_right"] --> MRG["dual_laser_merger"] -- "/scan" --> RVIZ
```

## Launch files

| File | Starts |
|---|---|
| `robot.launch.py` | robot_state_publisher, spawners, `dual_laser_merger`, RViz, teleop; `ros2_control_node` with `hardware:=mock` |
| `rviz.launch.py` | RViz with `config/rviz/bringup.rviz` (fixed frame `odom`) |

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
| `/robot_description` | `std_msgs/String` | robot_state_publisher |
| `/joint_states` | `sensor_msgs/JointState` | `joint_state_broadcaster` |
| `/cmd_vel` | `geometry_msgs/Twist` | teleop (subscriber: `swerve_drive_controller`) |
| `/odom` | `nav_msgs/Odometry` | `swerve_drive_controller` (also TF `odom -> base_link`) |
| `/scan` | `sensor_msgs/LaserScan` | `dual_laser_merger` from `/scan_left`, `/scan_right` |
| `/<arm_l,arm_r,head,lift>_controller/follow_joint_trajectory` | action | JTCs |

## Running

```bash
source scripts/lib/env.sh
ros2 launch ffw_isaac_bringup robot.launch.py hardware:=mock teleop:=true
ros2 control list_controllers      # six controllers, all active
```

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
| `test_robot_mock_bringup` | 2, `mock` | all six controllers active within 30 s; never-spawned controllers absent |
| `test_swerve_mock` | 2, `mock` | `/cmd_vel` x and y move `/odom` and TF `odom -> base_link` |

```bash
./scripts/dev.sh test ffw_isaac_bringup
```
