# Board corners and contact geometry

`CameraCalibration.ordered_corners()` is the source of corner identity. It delegates
to the toolkit's complete `generate_object_points()` order for chessboard, ChArUco
and marker grids. Do not sort projected pixels or assign new identities to a partial
view. `observe(image)` returns that same identity in `corner_indices`.

`filter_board_observation(observation, valid_mask)` excludes corners using a caller
provided image mask, retaining original indices. Masks must be chosen independently
of fitting errors. For a tool occlusion, the caller should include a margin covering
the detector's local refinement window. `estimate_board_pose` consumes the remaining
3D/2D correspondences and measured intrinsics; it returns board-to-camera and every
point's reprojection error. It does not prune high residuals or certify a physical TCP.

`plane_from_board_pose` represents the board plane as `normal_camera · point = offset_m`,
with a unit normal toward the camera. `contact_axis_target` intersects a free tool
axis with that plane, then calculates the tangent translation to a specified board
corner while preserving axial gap. Negative gaps, shallow approaches, spatial limits,
clearance and whether contact is possible remain decisions of the calling station.

```python
from industry_cv import estimate_board_pose
from robot_calibration import CameraCalibration, contact_axis_target

board = CameraCalibration(toolkit_root, pattern)
sequence = board.ordered_corners()
observation = board.observe(image)
pose = estimate_board_pose(observation, camera_matrix, distortion)
proposal = contact_axis_target(
    pose["board_to_camera"], measured_tip_camera_m, measured_axis_camera,
    sequence["corners"][corner_index]["board_point_m"],
)
```

`bounded_camera_correction` accepts current/desired board-to-camera and camera-to-tool
matrices. Translation and rotation limits must be supplied explicitly; the returned
`tcp_delta` right-multiplies the current tool-to-reference transform. The mount's lever
arm is included before limiting the correction. The library never sends this proposal
to a robot. `pose_scatter` describes a distribution; adjacent video frames are not
automatically independent return visits.

`track_patch_translation` measures local pixel displacement with a finite search
window, correlation score, separated-peak gap and boundary flag. A caller can compare
moving and fixed tool regions to observe relative travel. The function itself does
not identify contact, a spring, a distance scale or the tracked material.

For a compliant contact model, a verified visit has an `id` and `planes`, each with
`normal_camera`, `offset_m` and nonnegative `compression_px`. Free-tip position follows
`p(c) = p(0) - c * k * axis`. Point contact has zero radius; the explicit `circular_lip`
hypothesis additionally estimates radius and accounts for tilt. These are geometry
hypotheses, not evidence that a deformable lip has seated or that contact is centred.

`fit_spring_contact_tip` accepts caller-selected visit counts, conditioning and physical
parameter bounds. Each visit has equal total weight regardless of its frame count.
Conditioning uses column normalization, and rank is checked before any optional image
axis-plane constraint. That constraint has one uncertainty weight per fit, not per frame.
Covariance is grouped by visit; correlated plane scale, tool-axis and shape errors remain
outside it. `assess_spring_contact_tip` rejects overlap with fit visit identities and
evaluates all supplied held-out planes without refitting.

Final execution assessment uses `evaluate_corner_visits` with **independently measured**
TCP positions in the sequence's named frame. Missing, failed and out-of-order visits
remain incomplete. Camera pose fit, model intersection, spring deflection, encoder FK
and a successful stop are insufficient to claim this independent physical measurement.
