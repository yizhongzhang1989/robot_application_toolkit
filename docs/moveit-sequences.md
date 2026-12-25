# Standard ROS Cartesian sequences

The TCP feature verification migration uses the existing MoveIt/Pilz ROS types:

| Endpoint | ROS type | Purpose |
| --- | --- | --- |
| `plan_sequence_path` | `moveit_msgs/srv/GetMotionSequence` | Read-only whole-path planning |
| `sequence_move_group` | `moveit_msgs/action/MoveGroupSequence` | Plan/execute the frozen sequence, feedback, result and cancellation |

Endpoint names are configurable absolute ROS names. These are ecosystem interfaces,
not a new JSON operation in the project's `Control.srv`. A robot may expose them
through MoveIt or an explicit driver-side provider. The task must not import a
robot SDK, solve robot-specific IK, or translate Cartesian commands into vendor
payloads. Driver capability and execution checks still apply.

## Implemented building blocks

`robot_application_toolkit.motion_sequence` builds actual `MotionSequenceRequest`
messages using `LIN`/`CIRC` requests, a constrained link point, complete xyzw
orientation, a fixed initial joint state, and separate per-item velocity and
acceleration scaling factors. CIRC uses Pilz's `interim` position constraint.
The caller supplies the robot group, base frame, link and pipeline. There is no
fixed joint count or robot name in the shared request.

Factors are in `(0, 1]`; UI percentages must be divided by 100 explicitly.
MoveIt normally treats invalid factors, including zero, as a default of 1.0.
The driver-side subset parser rejects them instead. It also rejects unsupported
fields, inconsistent frames/groups, additional constraints, malformed states and
unhandled planning options rather than silently discarding requested behavior.
Providers must additionally check model, calibration, reachable path, collision
policy, actual start state, controller identity, capabilities and command rights.

`MoveItSequenceClient` sends a preview service request or exactly one action goal.
It sets `replan=false`, `look_around=false`, and retains the goal UUID before
admission completes. Timeout means unknown, not rejected and not safe to retry.
The original receipt can be observed again and cancelled using the standard
action cancellation endpoint; late admission after cancellation is cancelled too.
Transport closure refuses to discard unresolved motion receipts.

The action's textual feedback is diagnostic, not measured arrival. Cancellation
acknowledgement is not a confirmed hold. The executor must verify action outcome,
actual endpoint measurements, camera observations, stop/release and persistent
recovery state before marking a verification run complete. Starting a node,
constructing a request or previewing must never enable or move a robot.

## Driver providers

Both providers expose the same service/action messages. Installation-specific
hardware acceptance belongs to the station; simulator results alone do not
establish physical operation on a replacement robot.

Neither existing provider runs the MoveIt 2 planning pipeline or Pilz planner.
The M1 provider performs driver geometry checks and delegates interpolation to
the firmware; Piper currently uses the driver's own joint spline planner.
Using MoveIt messages does not make either implementation a full MoveIt system.
A real MoveIt 2/Pilz installation can provide the declared endpoints and a
`FollowJointTrajectory` execution backend, with the observation/lifecycle adapter
below. This integration contract is tested with synthetic declarations; a stock
Pilz deployment and replacement-robot hardware are not validated by those tests.

### Discoverable execution contract

The existing read-only `info.moveit_sequence` profile declares:

| Field | Meaning |
| --- | --- |
| `planning_service`, `sequence_action` | Relative to the bound robot namespace, or explicit absolute ROS endpoints |
| `min_items`, `max_items`, `planners`, `blending` | Sequence capacity, path primitives and transition semantics |
| `single_item_planners` | Optional subset of primitives supported for exactly one item; absent means the declared planner set |
| `velocity_scale`, `acceleration_scale`, `scale_resolution` | Admissible scaling intervals and optional quantization; requests are rejected, never rounded or clamped |
| `rate_basis` | Explicit reference source and units; not measured maximum performance |
| `execution.planner` | `driver_native_geometry`, `driver_joint_spline`, or `moveit2_pilz` |
| `execution.controller` | `native_command_queue` or `follow_joint_trajectory` |
| `planned_trajectory_timing` | `untimed_geometry`, `timed_joint_spline`, or `timed_joint_trajectory`, consistent with the backend |
| `execution.cancel/completion/producer_loss` | `goal_uuid` / `hold_and_release` / `hold_and_release` |
| `producer_heartbeat`, `producer_heartbeat_timeout_s` | Required UUID-bound producer liveness and deadline |
| `observation` | Position evidence `measured_joints_fk`, actual source, and a list of observed rate field descriptions |

The task validates this contract before acquisition/planning. Missing or
contradictory declarations require a driver update, not a silent legacy fallback.
M1 declares 1–1024 items, LIN/CIRC, tangent-only transitions and 1–100% integer
rates. Its `single_item_planners: [LIN]` declaration distinguishes native single
MovL execution from the unchanged 2–1024-item native curve queue; no duplicate
item is added. Single LIN accepts axial tool offsets and supported yaw motion;
an eccentric offset combined with yaw change is rejected because a flange line
does not produce a straight constrained-point path. Piper declares 1–1024 items,
LIN/CIRC and tangent-only transitions.
Both explicitly declare no collision checking. These facts appear in the
dashboard's expandable capability display and are frozen with every preview.
Changing a declaration invalidates the reviewed execution binding.

The M1 controller dashboard uses `single_tcp_request` to express its selected
tool and reference frame with the same standard service/action as verification.
This shared helper performs rigid transforms only; the provider owns IK and
path checks. The dashboard gateway retains the original action UUID under the
consumed preview ID and supervises browser liveness. Reopening a page or querying
an old result never renews that producer or resubmits the goal.

M1 simulation has a separate, simulation-only single LIN/CIRC provider using
the shared joint-spline planner and JTC. Its reference rates are explicit
simulation settings and its observations are actual simulated controller state;
it declares no firmware rate observations. It cannot be constructed for hardware.

Driver-normalized `observed_rates` records contain `source`, positive integer
`samples`, and `values` mapping declared keys to all observed numeric values.
M1 translates its original 30004 fields to `speed`, `acceleration`, `global_speed`
inside the driver, while preserving the original `measured_speeds` record.
The generic task does not interpret native firmware field names. Multiple values
are displayed as a set, including the final segment. Unknown sources, missing
samples and malformed values remain unavailable; requested values never fill gaps.
Piper declares no firmware rate fields and retains actual joint feedback instead.

A stock MoveIt/Pilz action alone does not satisfy this application contract.
Its adapter must publish actual per-segment joint/FK evidence under the original
action UUID, supply fresh device/model metadata, arbitrate control ownership,
enforce producer loss, and confirm hold/release on completion or cancellation.
`FollowJointTrajectory` may be implemented by JTC or a capable vendor controller;
the hardware must preserve the planned path/timing within declared tolerances.
M1's current native queue does not provide arbitrary timed joint trajectory
execution, so its geometry cannot be advertised as that capability.

| Provider | Planning/execution | Rate basis |
| --- | --- | --- |
| M1 `dobot_native` | Driver IK and native LIN/CIRC queue; untimed geometric preview | Integer 1–100% `SpeedL`/`AccL`, separate global override |
| Piper `joint_spline_sequence` | Driver IK, timed joint spline, existing ros2_control `FollowJointTrajectory` | Individual URDF joint velocities and explicit `sequence_planning.yaml` acceleration/Cartesian reference rates |

Piper's reference limits are configuration, not manufacturer maximum performance
or measured motor rates. Each exact-stop block uses a geometric joint spline
through sampled IK points. Forward/backward propagation bounds path speed and
slows before phase boundaries; final Hermite extrema checks enforce all local
joint velocity/acceleration caps. Cartesian interpolation is sampled
and refined against requested tolerances. This is not a time-optimal planner,
collision checker, jerk limiter or proof of hardware tracking accuracy.

Both pipelines currently blend only already tangent, constant-orientation joins
and reject corners that require generating a fillet. A nonzero MoveIt radius is
not numerically converted to a native CP percentage. Exact feature reversals and
the last item have zero blend radius. Unsupported fields and geometry fail before
execution; no silent fallback to point-by-point motion occurs.

`MoveItSequenceServer` reserves one action, checks cancellation and producer
liveness, and requires its provider to confirm hold/release before returning a
terminal result. The supplemental `<sequence_action>/heartbeat` topic uses the
standard `unique_identifier_msgs/UUID` type and binds each pulse to the action's
goal UUID. The providers require these pulses (M1 0.75 s, Piper 1.5 s), so a stock
MoveIt client needs this small liveness integration; a late pulse cannot revive
an expired goal. `SequenceReceipt.wait()` sends pulses; a manually monitored
receipt must call `heartbeat()` regularly. External MoveIt servers may ignore it.
This watchdog is a project execution contract, not a feature guaranteed by the
official MoveIt action definition.

Humble's `MoveItErrorCodes` carries only an integer. The optional, read-only
`<sequence_action>/diagnostics` topic (`std_msgs/String`, schema 1) preserves
provider failure text and its source node. Preview failures match SHA-256 of both
the serialized request and response; `planning_time` remains measured elapsed
time and distinguishes identical failed requests. Action failures match the
original goal UUID. Bounded client caches never use a global last-error value.
These diagnostics do not authorize motion or replace the official result.

The verification page displays the matched reason, symbolic code and source.
Missing diagnostics produce a named error category and explicitly state that the
server supplied no details; it never guesses a device fault from an integer.
Standard action admission rejection has no reason field or result, so it is
identified separately as a rejected, unstarted goal without inventing a specific
rejection cause. Connection failures and unknown results remain distinct from
controller refusal, and unknown commands are never automatically resent.

Existing model, frame, start-state, command ownership and stop checks remain in
the drivers. Preview does not acquire control or enable hardware. Execution
requires an already enabled robot, acquires internal ownership, and uses the
existing attachment/hold/recovery path. The M1 stop transaction coalesces overlap;
if native cancellation races a stale published state, only fresh inactive fault
feedback can enter its existing signed stop-recovery step.

M1 uses `ProcessSequenceServer` to keep large ROS request decoding and response
construction in a separate interpreter. The service/action names and UUID
semantics are unchanged. A private inherited pipe carries plain parsed plans;
one actor in the original control process owns preparation, the execution
context, observations and hold/release. Prepared tokens are bounded, expire and
can be consumed only once. The child never owns the hardware connection or a
second command path. Other providers can retain the in-process server.

The frontend is not automatically restarted and private calls are not retried.
Loss or stalling of the frontend, UUID heartbeat expiry and cancellation unwind
the original provider context through its existing hold/recovery logic. The
parent checks an independent frontend heartbeat; shared liveness/cancellation
flags have no lock that a killed child could leave owned. An unavailable ROS
frontend can leave the action outcome unknown even after the parent has held;
that is not reported as action success. Hold failure also remains a failure.
This isolation prevents long sequence message conversion from starving hardware
state processing; it does not extend state freshness deadlines.

## Verification backend and observed evidence

`robot_calibration_ros.tcp_verification.sequence_backend` uses this same client
for every selected robot. It sends Cartesian constraints; it never imports a
robot model or SDK. `adapter: moveit_sequence` is the default hardware backend.
It preserves frozen feature IDs, full tool rotation, signed base-Z distance,
straight/tangent-arc paths, independent phase rates, image context, final return,
one-use previews and persistent interruption records. Cameras, including an
optional overview camera, are existing ROS image sources.

The starting Cartesian pose must describe the exact measured joints used in the
request's start state. The M1 provider declares
`start_pose_field: kinematic_tcp_pose`: its state supplies driver FK of `positions`
with the active tool, while `tcp_pose` keeps the independent native firmware TCP
observation. Combining native TCP and joint FK can make even a stationary initial
arc non-planar. The task uses the declared pose and fails if it is absent; it never
imports robot kinematics or relaxes arc checks. Providers whose `tcp_pose` is
already derived from the same joints need no alternate field.

Execution rechecks the measured start against the reviewed start tolerances but
keeps the reviewed initial joint state and Cartesian geometry in the request.
Encoder noise must not deform a previously frozen initial arc. M1 planning and
attachment leave state delivery and cancellation available. Its hardware bridge
also samples and publishes between attachment diagnostic queries; the existing
freshness and observed-state guards still apply.

The action definition does not contain vendor rate fields or per-item measured
poses. Supplementary evidence therefore reuses the existing **read-only** project
`Control` operation `motion`: `motion_id` is the standard action UUID, with an
optional `cursor`. Cursor responses contain `offset`, `completed_count` and up to
128 `completed` records; this avoids repeatedly transferring a long path's prefix.
`evidence_schema=1` capabilities declare this extension. It is not an official
MoveIt data type and does not authorize motion. A stock MoveIt server needs an
observation adapter to meet the verification application's evidence requirements.

Every record retains segment index, actual joints, driver-computed constrained
point pose, source clock, observed endpoint status and residual. M1 preserves
30004 observations, including observed SpeedL/AccL collections and global override;
ambiguous collections are not displayed as one measured scalar. `endpoint_kind`
distinguishes an exact stop from a tangent join. At tangent joins, the existing
3 mm observation envelope applies; `native_endpoint_within_tolerance` separately
retains the native exact-joint-tolerance bit. Exact feature/return points still
require that native bit and the original joint tolerances. Piper uses actual
`FollowJointTrajectory` feedback and driver FK. Desired trajectory time only selects
an observation window; it never supplies a measured pose. Missing samples remain
missing, firmware percentages remain null, and exact endpoints also meet the
controller's joint observation tolerances. The final item is included.

Provider hold/release, terminal action success, actual observations, final command
generation, unchanged model/tool/calibration and the camera recheck must all agree
before success. UUID-specific cancellation is separate from confirmed stopping.
The motion-phase state/camera watcher ends only after every actual endpoint,
including final return, has been validated. During the following hold/release,
the task continues goal heartbeats and binding checks, waits for the original
terminal result, and requires confirmed hold and a fresh released device state.
Stop transactions need not publish at the ordinary motion-monitor frequency.
Complete endpoint evidence alone never marks the task successful.
Failures retain evidence and a pending marker; recovery does not replay the goal.
Cleanup saves the terminal observation prefix separately, including invalid or
unverified endpoint observations, and an independently measured final stop point.
These records never promote failed runs or increase their completed point count.

The shared APIs and simulator tests do not qualify a physical installation. Both
provider and generic-task hardware acceptance remain required before claiming the
migration is deployed and physically verified. ROS dependencies include
`moveit_msgs` and its message dependencies; install them through the distribution's
normal ROS dependency mechanism before starting a hardware runtime. The local
isolated test prefix is not automatically a production dependency installation.
