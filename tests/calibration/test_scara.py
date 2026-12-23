"""A simulated four-axis wrist, fixed camera intrinsics and real board detection."""

import json
import time
from pathlib import Path

import cv2
import numpy as np
import pytest
from industry_cv.core import Frame
from robot_calibration import CameraCalibration, restore_calibration_report
from robot_calibration.geometry import pose_matrix
from robot_calibration.scan_sessions import ScanSessions
from robot_calibration.sessions import CalibrationSessions, validate_capture_state
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2] / "third_party/camera_calibration_toolkit"


def state(x=0, y=0, yaw=0):
    pose = dict(
        position=[0.28 + x, 0.1 + y, 0.19],
        orientation=Rotation.from_euler("z", yaw).as_quat().tolist(),
    )
    return dict(
        backend="sim",
        connected=True,
        errors=[],
        mode="disabled",
        feedback_age=0.001,
        joint_names=["joint1", "joint2", "joint3", "joint4"],
        velocities=[0.0] * 4,
        tcp_pose=pose,
        flange_pose=pose,
        frames={"revision": 1},
        instance_id="sim1",
        command_generation=2,
        control_framework="ros2_control",
    )


@pytest.mark.parametrize("height", [{"board_z": -0.042}, {"camera_z_m": -0.027}])
def test_scara_session_fixed_intrinsics_holdout_and_restore(tmp_path, height):
    pattern = json.loads(
        (ROOT / "sample_data/apriltag_test_images/chessboard_config.json").read_text()
    )
    workflow = CameraCalibration(ROOT, pattern)
    texture = workflow.pattern.generate_pattern_image(pixels_per_meter=5000, border_pixels=25)
    k = np.array([[490.0, 0, 319.5], [0, 490.0, 239.5], [0, 0, 1]])
    mount = np.diag([1.0, -1.0, -1.0, 1.0])
    mount[:3, 3] = [0.012, 0.004, -0.027]
    target = np.diag([1.0, -1.0, -1.0, 1.0])
    target[:3, 3] = [0.22, 0.175, -0.042]
    cfg = dict(
        camera_matrix=k.tolist(),
        distortion_coefficients=[0.0] * 5,
        image_size=[640, 480],
        **height,
        estimated=True,
        datum_source="simulation <Z>",
    )
    store = CalibrationSessions(tmp_path, ROOT, "sim")
    args = dict(
        robot_id="m1",
        camera_id="wrist",
        frames=state()["frames"],
        pattern=pattern,
        calibration_mode="scara_eye_in_hand",
    )
    with pytest.raises(ValueError, match="SCARA requires"):
        store.create(**args)
    with pytest.raises(ValueError):
        store.create(**args, scara=dict(cfg, board_z=-0.042, camera_z_m=-0.027))
    with pytest.raises(ValueError):
        store.create(**args, scara=dict(cfg, **{next(iter(height)): None}))
    session = store.create(**args, scara=cfg)
    h, w = texture.shape[:2]
    source = np.float32([[0, 0], [w, 0], [w, h], [0, h]]) - 0.5
    corners = np.float64(
        [[-0.0226, -0.0226, 0], [0.1656, -0.0226, 0], [0.1656, 0.1656, 0], [-0.0226, 0.1656, 0]]
    )
    for i, (x, y, yaw) in enumerate(
        [(0, 0, 0), (0.02, 0, 0.3), (0, -0.02, -0.34), (-0.02, 0.01, 0.1), (0.01, 0.02, -0.19)]
    ):
        feedback = state(x, y, yaw)
        board = np.linalg.inv(pose_matrix(feedback["tcp_pose"]) @ mount) @ target
        pixels = cv2.projectPoints(corners, board[:3, :3], board[:3, 3], k, None)[0]
        H = cv2.getPerspectiveTransform(source, pixels.astype(np.float32))
        image = cv2.warpPerspective(texture, H, (640, 480), borderValue=(200, 200, 200))
        obs = workflow.observe(image)
        store.append(
            session["id"],
            image=image,
            before=feedback,
            after=feedback,
            split="fit" if i < 4 else "validation",
            observation=obs,
            timestamp=time.time(),
        )
    result = store.solve(session["id"])
    assert len(result["fit_ids"]) == 4 and len(result["validation"]) == 1
    assert result["validation"][0]["chain_reprojection_rms_px"] < 1
    np.testing.assert_allclose(
        np.asarray(result["handeye"]["cam2end_matrix"])[:3, 3], mount[:3, 3], atol=0.001
    )
    assert not result["accepted"] and result["handeye"]["scara"]["estimated"]
    if "board_z" in height:
        assert result["handeye"]["target2base_matrix"][2][3] == height["board_z"]
        assert result["handeye"]["scara"]["camera_z_m"] is None
    output = store.directory(session["id"]) / result["id"]
    snapshot = output / result["reports"]["handeye"]["json"]
    restore_calibration_report(ROOT, snapshot, tmp_path / "restored", mode="scara_eye_in_hand")
    assert "simulation &lt;Z&gt;" in (tmp_path / "restored/calibration_report.html").read_text()
    if "board_z" in height:
        assert "board_z = -0.042 m" in (tmp_path / "restored/calibration_report.html").read_text()


def test_passive_scan_fences_m1_command_changes_and_vertical_speed(tmp_path):
    before = dict(state(), queue_running=True, device_mode="idle")
    with pytest.raises(ValueError, match="stationary"):
        validate_capture_state(dict(before, running=True), "sim")
    store = ScanSessions(tmp_path, "sim")
    session = store.create(robot_id="m1", camera_id="wrist", frames=before["frames"])
    frame = Frame(np.zeros((20, 20, 3), np.uint8), 1, time.time(), time.monotonic(), 1)
    with pytest.raises(ValueError, match="ownership"):
        store.append(
            session["id"],
            frame=frame,
            before=before,
            after=dict(before, command_generation=3),
            split="fit",
        )
    with pytest.raises(ValueError, match="vertical"):
        validate_capture_state(dict(before, velocities=[0.0, 0.0, 0.01, 0.0]), "sim")
    sample = store.append(session["id"], frame=frame, before=before, after=before, split="fit")
    assert sample["after"]["command_generation"] == 2


def test_reconstruction_uses_image_identity_and_does_not_fit_validation():
    from industry_cv.reconstruction.poses import compare_camera_centers

    poses = [state(), state(0.03, 0), state(0, 0.04), state(0.03, 0.04)]
    samples = [
        dict(after=pose, split="validation" if i == 3 else "fit", image_sha256=str(i))
        for i, pose in enumerate(poses)
    ]
    scan = dict(
        frames=poses[0]["frames"],
        samples=samples,
        calibration=dict(cam2end_matrix=np.eye(4).tolist()),
    )
    manifest = dict(
        provenance=scan,
        views=[dict(image=f"images/{i}.png", sha256=str(i)) for i in reversed(range(4))],
    )
    centers = {
        f"{i}.png": np.array(p["tcp_pose"]["position"]) * 5 + [1, 2, 3] for i, p in enumerate(poses)
    }
    centers["3.png"][2] += 0.01
    result = compare_camera_centers(manifest, centers)
    assert result["scale_m_per_sfm_unit"] == pytest.approx(0.2)
    assert result["fit_rms_m"] < 1e-12
    assert result["validation_rms_m"] == pytest.approx(0.002)
    assert not result["metric_scale_verified"]
    samples[0]["image_sha256"] = "1"
    with pytest.raises(ValueError, match="unique"):
        compare_camera_centers(manifest, centers)
