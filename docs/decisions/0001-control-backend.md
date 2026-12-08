# 0001. Control backend: in-process `isaacsim.ros2.control`

- Status: accepted
- Date: 2026-12-08
- Phase: 4

## Context

The SG2's six controllers must run against the simulated robot with the YAML that ROBOTIS ships.
Five are stock `ros2_controllers` (a broadcaster and four JointTrajectoryControllers). The sixth,
`swerve_drive_controller`, is a third-party plugin, `ffw_swerve_drive_controller`, which we build
in our overlay against system Jazzy. Isaac Sim 6.2.0's documentation only shows its in-process
Controller Manager running stock controllers, so the plan made that plugin a go/no-go gate.

The gate is `test/test_control_gate.launch.py`. It runs `bringup.launch.py world:=empty` headless
on Isaac Sim 6.2.0-rc.14 (`isaacsim.ros2.control` 0.1.6), with system Jazzy and our overlay
sourced, on the development machine (RTX 5070 Ti Laptop). Result, two consecutive runs on
2026-12-08:

| # | Check | Result | Evidence |
|---|---|---|---|
| G1 | Manager up with system Jazzy + overlay | PASS | `list_hardware_interfaces` answers. Libraries loaded: controller_manager, controller_interface, JSB and JTC from `/opt/ros/jazzy/lib`; `libffw_swerve_drive_controller.so` from `workspace/install`; none from Isaac's bundled ROS |
| G2 | Interfaces | PASS | 25 joints claimed one interface each (`position` for steering, arms, `gripper_*_joint1`, head, lift; `velocity` for wheel drives), matching `drive_gains.yaml`; the 6 mimic followers are state-only |
| G3 | Upstream YAML applied | PASS | `update_rate` 100; `swerve_drive_controller.wheel_radius` 0.0865, both equal to the merged YAML. Upstream's `/**:` keys work unchanged |
| G4 | Third-party plugin | PASS | `swerve_drive_controller` (`ffw_swerve_drive_controller/SwerveDriveController`) `active`, with the other five |
| G5 | Base drives | PASS | `/cmd_vel` x 0.3 m/s for 3 s: ground truth dx 0.877-0.886 m, dy < 0.005 m; `/odom` 400 messages, last x 0.92-0.94 m; TF `odom -> base_link` present |
| G6 | Arms track | PASS (after a gain change) | `arm_l_controller` goal succeeds; worst final error `arm_l_joint2` 0.0110 rad (< 0.02). With cyclo_lab's arm_dy80 stiffness 600 it was 0.0263 rad (FAIL): gravity sag of a drive with no integral term. Stiffness raised to 1500 in `drive_gains.yaml` |
| G7 | Gripper mimic | PASS | `gripper_l_joint1` -> 0.799 rad; joints 2-4 at 0.799 rad (need within 0.05 in 2 s) |

To get there, two problems in the installed Isaac had to be worked around. Neither touches
Isaac's files:

1. **Bundled ROS ahead of the sourced one.** When `isaacsim.ros2.control` loads its backend, it
   prepends `isaacsim.ros2.{control,core}/jazzy` to `AMENT_PREFIX_PATH`, using `setenv`.
   pluginlib then found Isaac's own builds of `joint_state_broadcaster` and the JTC, and loaded
   them next to the system `controller_manager`. It also found Isaac's sdformat URDF plugin. That
   plugin needs `libtinyxml2.so.9`, which is not on the loader path, because glibc reads
   `LD_LIBRARY_PATH` once, at start. With that plugin in the way, the manager could not parse any
   URDF, even in Isaac's own `ros2_control_smoke_test.py`. `sim_app.py` loads the backend first
   and then moves those prefixes behind the sourced ones (`isaac_api.prefer_sourced_ros`).
2. **URDF pruning drops fixed-mounted grippers.** `urdf_synth._prune_to_control_tree` removes
   the fixed joints `gripper_{l,r}_joint` (wrist to gripper base). The synthesised URDF then has
   three roots, and controller_manager refuses it. `isaac/control.py` replaces that one function
   with a corrected copy, `ffw_isaac_bringup/urdf_tree.py` (unit-tested), and only for extension
   version 0.1.6.

Also observed:
- `IsaacSimSystem` warns that the mimic followers have no position drive. The followers track
  anyway, through `PhysxMimicJointAPI` (G7), so no follower gains were added.
- Isaac's smoke test still fails at its in-process rclpy client when system rclpy is used.
  External clients, such as spawners and the CLI, are answered normally. Nothing in this repo
  uses an in-process client.

## Options

1. **In-process `isaacsim.ros2.control`.** The Controller Manager steps with physics: no command
   latency and no drift at RTF < 1. It reads the same YAML as the real robot. It costs two small,
   version-pinned workarounds (above).
2. **Topic-based `ros2_control_node`** (architecture Appendix A). Joint states and commands go over
   topics between Isaac and an external manager. It uses no Isaac-side C++, but control runs
   asynchronously with physics, latency depends on RTF, and it adds an Isaac joint graph and an
   extra apt package.

## Decision

Option 1. All seven gate checks pass. The plugin question (G1, G4) has a clear yes. Both
workarounds are small, live in `isaac/`, and are covered by tests.

## Consequences

- Appendix A is not implemented. `robot.launch.py hardware:=isaac` keeps relying on Isaac to host
  the manager.
- Isaac must start from a shell with system Jazzy and the overlay sourced (`scripts/lib/env.sh`),
  as before.
- Each workaround is tied to what was measured on 6.2.0:
  - `control.PRUNE_BUG_VERSION` is `0.1.6`; any other version logs a warning and keeps Isaac's
    pruning;
  - `prefer_sourced_ros` reorders only the two Isaac prefixes.
  An Isaac update means re-running `test_control_gate`, then dropping a workaround if the gate
  passes without it.
- `drive_gains.yaml` must suit each joint's controller. Isaac offers all three command interfaces
  on every driven joint, and none on mimic followers. `test_gains_interfaces` checks this statically
  and G2 live.
- Revisit this ADR if a future Isaac drops `isaacsim.ros2.control`, if it breaks third-party
  controllers, or if the controllers need a ROS distribution Isaac does not support (only Humble
  and Jazzy are accepted).
