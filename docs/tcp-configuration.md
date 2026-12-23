# Named TCP configuration

`TcpConfiguration` stores a bounded table of named, flange-relative tool poses.
It is independent of robot descriptions and performs no IO. Controller adapters
supply a stable mounting frame (`link6` for Piper, `link7` for Nero); this mounting
reference must not be confused with downstream tool adapter links. `flange` is the
reserved identity transform and is selected when no TCP is configured.

Robot launch configuration accepts a `tcp` block:

```yaml
tcp:
  mount_frame: link6
  active: flange
  definitions:
    tip:
      position: [0.0, 0.0, 0.15]
      orientation: [0.0, 0.0, 0.0, 1.0]
      source: design_example
```

The example is not calibrated data. Positions are metres, quaternions xyzw;
non-finite values, non-unit quaternions, translation lengths above 1 m, unknown
active names or wrong mounting frames are rejected. The URDF is unchanged by TCP
editing. Physical geometry, collision bodies and payload dynamics remain separate.

`frames.tcp` returns `mount_frame`, `active`, and `definitions`. `frames.tool`
remains the active mounting-frame-to-TCP transform. Clients use the existing leased
`configure_frames` operation; new named updates require the current `revision`:

```python
frames = robot.frames()
robot.configure_frames(tcp={"active": "tip"}, revision=frames["revision"])
```

Only `active` updates preserve the table. Supplying `definitions` replaces the table
atomically after full validation; reserved `flange` is always present. Legacy
`tool=pose` edits remain compatible and select `custom`, preserving other entries.
A request cannot combine `tool` and `tcp`. Each accepted update increments the
coordinate revision and planning epoch, invalidating concurrently prepared plans.

Configuration transactions require valid control ownership and fresh, healthy,
stationary feedback; active motion, streaming, teaching or armed/claimed standard
controllers reject changes. No joint hold target is changed, and configuration
never automatically stops, enables or resumes hardware. Changing a TCP does not
move the robot to keep the former work point fixed in space.

The ROS standard-control adapter publishes the active transform dynamically from
`<namespace>/<mount_frame>` to `<namespace>/tcp`, rather than adding a tool joint
to the URDF. FK, IK, Jacobian, Cartesian plans and browser axes use the same active
configuration. Snapshots used for calibration/teaching include coordinate identity.

Dashboard editing and export use the same transaction. Runtime edits are volatile;
operators explicitly export/update their robot startup YAML/JSON. Piper workspace
profiles also retain the named table. Loading any saved definition must preserve its
mounting reference and provenance; `source` is descriptive and never an accuracy
acceptance flag. Concurrent writers must re-read after revision rejection.

Continuous TCP changes while moving are unsupported: moving mechanisms require
synchronized mechanism feedback, a suitable kinematic/Jacobian model and explicit
fault/stop semantics, not hot edits of this static table.
# Station startup and path preview

Controllers accept a common `--tcp-config-json` argument containing
`{"tcp": <TcpConfiguration mapping>, "model_bindings": {<name>: <identity>}}`.
It replaces controller-local tool defaults and cannot be combined with legacy TCP CLI offsets.
The owning station resolves robot identity, mode, catalog paths and default selection; those
policies and calibration records do not belong in this library or robot URDFs.
Bindings are checked against the instantiated model before a hardware backend is created.
`model_binding(info)` uses `model_geometry_sha256`, `joint_names`, `tcp_mount_frame`, and
`angle_offsets`; geometry hashes describe the loaded model, not a later file on disk.

The optional `cartesian_path_preview` capability exposes the read-only ROS transaction
`preview_cartesian_path(poses, speed=0.005, angular_speed=0.05)` and the corresponding
`RosRobotClient` method. It evaluates 1–74 base-frame TCP poses with the controller's own
planner, with fresh stationary feedback, at most 0.01 m/s and 0.08 rad/s, and a one-second
minimum segment time. It returns frozen frames/model identity, start joints, segment durations
and end joints. Large local joint branch changes are rejected. No lease, enable, target change,
trajectory submission or collision certification is implied. Station applications must recheck
the frozen context, obtain control, supervise execution and confirm stop independently.

