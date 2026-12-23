# Standard ROS configuration parameters

Robot application nodes expose the standard `rcl_interfaces` get, describe, list,
set and atomic-set parameter services at `<namespace>/robot_interface`. The values
come from the controller. Runtime writes do not enable or move the robot.

```bash
ros2 param list /piper/robot_interface
ros2 param get /piper/robot_interface tcp.pose
ros2 param set /piper/robot_interface tcp.pose '[0.0, 0.0, 0.15, 0.0, 0.0, 0.0, 1.0]'
```

`tcp.pose` and `tcp.definitions.NAME.pose` use flange-relative metres and xyzw;
`reference.pose` uses the same seven-value representation relative to the base.
`tcp.active` selects a tool and `tcp.names` specifies the full retained list,
including the immutable `flange`. Updating the active flange pose creates `custom`.
`tcp.mount_frame`, `frames.revision` and `settings.revision` are read-only.

All supported runtime settings retain their existing dotted names. Descriptors
explain units and existing idle/disabled/live conditions. Optional positive values
use zero for disabled/unlimited, also for nullable vector elements. Unsupported
settings are rejected, not silently stored. Named definitions can be created with
an atomic request containing their pose and the new active name.

Use `set_parameters_atomically` for related values. Standard non-atomic sets may
partially succeed. Infrastructure and robot configuration must be separate atomic
requests. Existing controller validation, locks, lease and hardware restrictions
still apply. Hardware write failures require readback; ROS atomic parameter
semantics cannot promise rollback of an unknown hardware outcome.

Tokenless CLI edits require an unowned, unlatched controller. An existing owner
uses `RosRobotClient.set_parameters(mapping, frames_revision=..., settings_revision=...)`.
The client sends request-only `transaction.control_token`, `server_instance`,
`frames_revision`, `settings_revision` and `deadline_unix` parameters in the same
atomic request. These are never retained, dumped or published as events. The
service checks ownership and server/coordinate identity without acquiring a lease
implicitly. Parameters are not an authentication replacement for ROS network access.

The `configure_frames`, `configure_settings`, and `restore_settings` Python helpers
now convert to standard parameter requests. Their former JSON `/control` operations
are retired. The standalone ROS Dashboard retains browser HTTP routes and forwards
configuration through parameters. Direct controller HTTP configuration writes are
rejected with migration guidance. Saving/exporting a profile remains an explicit
storage operation; restoring it freezes its values and uses an atomic parameter set.

Timeouts never trigger retries; read actual configuration and feedback to resolve
an unknown result. Parameter services do not offer the control transaction result
cache. Motion, enabling, stopping, leases, calibration execution and supervised
ramped gain experiments remain control operations.

ROS startup overrides use the same validation without enabling motors. No runtime
configuration is automatically persisted. Station tooling owns persistent TCPs and
calibration provenance; a parameter dump is only a snapshot, not calibration evidence.
