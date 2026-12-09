# Manipulation with MoveIt

How to plan and execute arm, gripper, head and lift motions for the SG2 in Isaac Sim 6.2.0 from
RViz's MotionPlanning panel. Design background:
[architecture 7.3](../architecture.md#73-ffw_isaac_moveit_config); package reference:
[`ffw_isaac_moveit_config` README](../../workspace/src/ffw_isaac_moveit_config/README.md);
simulator basics: [isaac-sim.md](isaac-sim.md).

Every command below runs in a terminal where `source scripts/lib/env.sh` was run first (Isaac must
inherit the sourced ROS and overlay, [isaac-sim.md](isaac-sim.md#environment-why-the-shell-matters)).

## 1. Start it

```bash
./scripts/demos/moveit.sh                  # = moveit_sim.launch.py: Isaac + move_group + RViz
./scripts/demos/moveit.sh hardware:=mock   # same, against mock hardware: no simulator, no GPU
```

Isaac opens the test arena with the SG2 0.6 m from the table (`spawn:=table`), arms hanging
(`home`). RViz opens with the MotionPlanning display on `arm_l` and the `base_link` fixed frame.
move_group starts once `wait_for_controllers.py` sees the four trajectory controllers active,
about 35 s after launch (a minute when the robot USD is re-imported). Until then the
MotionPlanning panel says it is waiting for the robot model or the `move_group` action.

## 2. Plan and execute

In the MotionPlanning panel, **Planning** tab:

1. **Planning Group**: `arm_l`, `arm_r`, `both_arms`, `gripper_l`, `gripper_r`, `head`, `lift`,
   or `arm_l_lift` / `arm_r_lift` (an arm with the lift as an eighth joint).
2. **Goal State**: a named state (`ready`, `home` for arms, head and lift; `open`, `close` for the
   grippers) or `<current>`, then drag the interactive marker at `end_effector_l_link` (arms) to
   set a pose goal. The goal robot turns red where it would collide.
3. **Plan & Execute**. The planned path animates in RViz; Isaac then moves the arm.

Start with `arm_l` -> `ready` (elbow at 90°, gripper forward), then `gripper_l` -> `close` and
`open`, then `both_arms` -> `ready`. Each of these is also a tier-3 test (`test_moveit_execute`).

Speed: plans start at 10 % of the joint limits (`joint_limits.yaml`, as upstream). Raise
**Velocity Scaling** / **Accel. Scaling** in the panel for faster motion; the arm tracks less
tightly when it moves faster.

Planners: OMPL (RRTConnect by default) is the default pipeline. The **Context** tab switches to
Pilz (`PTP`, `LIN`, `CIRC`: deterministic, good for straight-line moves) or CHOMP. All three are
loaded; `pipeline:=` picks the default.

## 3. Add MoveIt to a running bring-up

```bash
ros2 launch ffw_isaac_bringup bringup.launch.py spawn:=table     # terminal 1
ros2 launch ffw_isaac_moveit_config move_group.launch.py         # terminal 2
ros2 launch ffw_isaac_moveit_config moveit_rviz.launch.py        # terminal 3
```

With `hardware:=mock` in terminal 1, add `use_sim_time:=false` to the other two (mock hardware runs
on wall time; nothing publishes `/clock`).

## 4. How a plan reaches Isaac

```text
RViz "Plan & Execute" -> /move_action -> move_group (OMPL) -> MoveItSimpleControllerManager
  -> /arm_l_controller/follow_joint_trajectory -> JTC in Isaac's Controller Manager -> USD drives
```

- `arm_l_controller` owns `arm_l_joint1..7` and `gripper_l_joint1`, as upstream's controller YAML
  has it. MoveIt sends an arm plan or a gripper plan to it as a partial goal (the JTC allows
  partial goals upstream), and a `both_arms` plan to both arm controllers at once.
- The gripper's other three joints follow joint1 through PhysX mimic joints in Isaac; MoveIt
  plans only joint1 and computes the followers from the URDF `<mimic>` tags.
- MoveIt uses the same URDF robot_state_publisher publishes (`description.for_rsp()`), and never
  publishes `/robot_description` itself.

## 5. Measured

Dev machine (see [isaac-sim.md](isaac-sim.md#measured-behaviour)), `test_arena` at the `table`
spawn, RTF about 0.97, 10 % scaling. Numbers come from `./scripts/dev.sh test-sim
ffw_isaac_moveit_config`, which prints each value and writes it to `<run_dir>/results.json`.

| Goal | Measured | Criterion |
|---|---|---|
| `arm_l` `home` -> `ready` | SUCCESS, 4.4 s sim; worst error 0.0116-0.0117 rad (`arm_l_joint1`) | success, < 0.02 rad |
| `gripper_l` -> `close` -> `open` | SUCCESS, 2.9 s sim each; joint1 0.0008-0.0009 rad, followers 0.0008-0.0009 rad | success, < 0.02 rad; followers < 0.05 rad |
| `both_arms` `home` -> `ready` | SUCCESS, 4.4 s sim; worst error 0.0121-0.0127 rad (`arm_r_joint1`) | success, < 0.02 rad |
| Mock hardware (tier 2): move_group up / `arm_l` -> `ready` / `gripper_l` -> `close` | 6.7-7.0 s / 4.4 s / 2.9-3.0 s wall | success |

## 6. What Phase 8 found

- **Joints resting on a limit fail every plan.** The arms hang with `arm_l_joint2` on its 0 rad
  limit, and Isaac reports it a hair outside (−2.0e-8 rad). Jazzy's `CheckStartStateBounds`
  adapter rejects any excursion, so every plan from `home` failed with `START_STATE_INVALID`.
  `joint_limits.yaml` widens exactly the bounds a named state sits on (arm joint2, lift, gripper
  joint1) by 0.001 rad or m; `test_srdf_contract` pins that rule.
- **The elbow sagged at `ready`.** With the forearm horizontal, `arm_*_joint4` rested 0.027 rad
  below target on cyclo_lab's 600 N·m/rad. The DY-70 joints now use 1500 N·m/rad (damping 32), as
  the DY-80 shoulders since Phase 4; the worst error moved to the shoulder at 0.012 rad
  (`ffw_isaac_bringup` `drive_gains.yaml`).
- **move_group runs a MoveGroup goal with scaling 0 at full speed.** RViz and MoveGroupInterface
  apply `joint_limits.yaml`'s 0.1 defaults on the client side; a raw action goal must set the
  scaling itself (the tests do).

## 7. Troubleshooting

| Symptom | Fix |
|---|---|
| `START_STATE_INVALID`; move_group logs `Joint '...' from the starting state is outside bounds` | a joint rests outside its bound; if it is a named state's bound, `joint_limits.yaml` should widen it (section 6); otherwise move the joint off the limit |
| `START_STATE_IN_COLLISION` at `home` | the collision matrix is stale after a URDF change: `tools/update_collision_matrix.py` (package README) |
| move_group never starts; `wait_for_controllers` logs `not active after 300 s` | the bring-up failed: check its spawners and the Isaac log ([getting-started](getting-started.md#troubleshooting)) |
| `Unable to identify any set of controllers that can actuate the specified joints` | a controller was not active when move_group started (it connects once): restart `move_group.launch.py` |
| `Controller is taking too long to execute trajectory` | Isaac is running far below real time (MoveIt's execution monitor uses wall time, with 20 % + 0.5 s slack); check the RTF in [isaac-sim.md](isaac-sim.md#measured-behaviour) |
| `No 3D sensor plugin(s) defined for octomap updates` (ERROR) at startup | expected: no octomap in v1 (`sensors_3d.yaml` is empty) |
| the arm moves too slowly | 10 % scaling by default; raise the sliders in the panel |
| only one gripper finger moves in Isaac | Isaac's mimic joints are missing: re-import the robot USD (`regenerate_usd:=always`) |
