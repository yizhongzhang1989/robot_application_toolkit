"""Single-frame fixed-camera observations; no controller writes or installed transforms."""

import hashlib
import json
import time
import uuid

from industry_cv.geometry.rigid import rigid_transform
from industry_cv_ros.image_source import RosImageSource
from robot_calibration.capture import ID, CaptureSessions, atomic_json, safe_child

from robot_calibration_ros.calibration.scara import intrinsic_candidates


def source_id(item):
    return {key: item[key] for key in ("source", "session_id", "solution_id")}


class FixedLocalization:
    def __init__(self, camera, root):
        self.camera = camera
        self.store = CaptureSessions(root, camera.mode)

    def options(self, camera_id):
        stores = self.camera.intrinsic_stores
        boards = []
        for name, store in stores.items():
            for s in store.list():
                if (
                    s.get("calibration_mode") not in {"eye_in_hand", "scara_eye_in_hand"}
                    or s.get("camera_id") == camera_id
                    or not s.get("pattern")
                ):
                    continue
                solution = next(
                    (v for v in reversed(s["solutions"]) if v["status"] == "computed"), None
                )
                if solution:
                    boards.append(
                        dict(
                            source=name,
                            session_id=s["id"],
                            solution_id=solution["id"],
                            name=s["name"],
                            robot_id=s["robot_id"],
                            setup_id=s["setup_id"],
                            camera_id=s["camera_id"],
                            board_frame=s["board_frame"],
                            created_unix=s["created_unix"],
                            pattern_id=s["pattern"]["pattern_id"],
                            accepted=solution.get("accepted") is True,
                        )
                    )
        boards.sort(key=lambda item: item["created_unix"], reverse=True)
        return dict(lenses=intrinsic_candidates(stores, camera_id), boards=boards)

    def _frame(self, camera_id):
        descriptor = self.camera.catalog().get(camera_id)
        if not descriptor or descriptor["kind"] != "camera" or "health" not in descriptor["topics"]:
            raise ValueError("请选择在线相机")
        topics = descriptor["topics"]
        with RosImageSource(
            topics["image"]["name"], topics["health"]["name"], mode=self.camera.mode
        ) as source:
            frame = source.read(timeout_s=4, max_age_s=0.25)
        current = self.camera.catalog().get(camera_id)
        if (
            not current
            or current["instance_id"] != descriptor["instance_id"]
            or current["topics"] != topics
        ):
            raise ValueError("采图时相机来源发生变化，请重新选择")
        return frame, descriptor["instance_id"]

    def capture(self, body):
        import cv2
        import numpy as np
        from industry_cv import estimate_board_pose
        from robot_calibration import CameraCalibration

        camera_id, setup = body["camera_id"], body["setup_id"]
        if not all(isinstance(v, str) and ID.fullmatch(v) for v in (camera_id, setup)):
            raise ValueError("请选择相机和安装批次")
        options = self.options(camera_id)
        lens = next(
            (
                v
                for v in options["lenses"]
                if v["setup_id"] == setup and source_id(v) == body.get("lens")
            ),
            None,
        )
        if not lens:
            raise ValueError("找不到与所选相机和安装批次一致的内参")
        reference = None
        board_to_base = None
        if body.get("reference") is not None:
            reference = next(
                (
                    v
                    for v in options["boards"]
                    if source_id(v) == body["reference"]
                    and v["setup_id"] == setup
                    and v["robot_id"] == body.get("robot_id")
                ),
                None,
            )
            if not reference:
                raise ValueError("手眼结果已改变，或机器人、安装批次不匹配")
            store = self.camera.intrinsic_stores[reference["source"]]
            s = store.read(reference["session_id"])
            pattern = s["pattern"]
            if body.get("board_unchanged") is True:
                path = safe_child(
                    store.directory(s["id"]), reference["solution_id"] + "/workflow.json"
                )
                report = json.loads(path.read_text())
                if (
                    report.get("status") != "computed"
                    or report.get("mode") != s["calibration_mode"]
                    or report.get("pattern_sha256") != s["pattern_sha256"]
                ):
                    raise ValueError("手眼报告与标定板记录不一致")
                board_to_base = rigid_transform(report["handeye"]["target2base_matrix"])
                reference = dict(
                    reference, frames=s["frames"], rms_px=report["handeye"]["rms_error"]
                )
        else:
            if body.get("board_unchanged") is True:
                raise ValueError("缺少标定板到基座的完整变换，不能计算基座外参")
            pattern = body["pattern"]
        workflow = (CameraCalibration if reference else CameraCalibration.validated_pattern)(
            self.camera.toolkit, pattern
        )
        if reference and workflow.pattern_sha256 != s["pattern_sha256"]:
            raise ValueError("标定板配置已变化，请重新检查来源")
        frame, instance = self._frame(camera_id)
        image = frame.image
        if list(image.shape[1::-1]) != lens["image_size"]:
            raise ValueError("相机原图分辨率与内参不一致，请重新选择内参")
        obs = workflow.observe(image)
        if not obs["found"] or obs["count"] < 4:
            raise ValueError("未检出足够角点，请核对标定板类型、尺寸、朝向和可见区域")
        pose = estimate_board_pose(obs, lens["camera_matrix"], lens["distortion_coefficients"])
        board_to_camera = rigid_transform(pose["board_to_camera"])
        camera_to_board = np.linalg.inv(board_to_camera)
        result = dict(
            status="computed",
            accepted=False,
            independent_validation=False,
            units="m",
            camera_id=camera_id,
            setup_id=setup,
            camera_to_board=camera_to_board.tolist(),
            board_to_camera=pose["board_to_camera"],
            camera_to_base=None,
            board_to_base=None,
            board_unchanged_confirmed=board_to_base is not None,
            reprojection_rms_px=pose["reprojection_rms_px"],
            corner_count=obs["count"],
            point_errors_px=pose["point_errors_px"],
            intrinsics=lens,
            board_reference=reference,
        )
        if board_to_base is not None:
            result.update(
                board_to_base=board_to_base.tolist(),
                camera_to_base=(board_to_base @ camera_to_board).tolist(),
            )
        overlay = image.copy()
        for xy in obs["image_points"]:
            cv2.circle(overlay, tuple(np.rint(xy).astype(int)), 5, (0, 210, 255), 2, cv2.LINE_AA)
        cv2.drawFrameAxes(
            overlay,
            np.array(lens["camera_matrix"]),
            np.array(lens["distortion_coefficients"]),
            cv2.Rodrigues(board_to_camera[:3, :3])[0],
            board_to_camera[:3, 3],
            0.03,
            3,
        )
        ok, png = cv2.imencode(".png", image)
        if not ok:
            raise OSError("保存原图失败")
        sid = "location_" + uuid.uuid4().hex[:16]
        directory = self.store.directory(sid)
        directory.mkdir(parents=True)
        (directory / "original.png").write_bytes(png.tobytes())
        if not cv2.imwrite(str(directory / "corners.jpg"), overlay):
            raise OSError("保存角点图失败")
        session = dict(
            schema_version=1,
            id=sid,
            created_unix=time.time(),
            acquisition_mode=self.camera.mode,
            name=camera_id + " · 单图定位",
            calibration_mode="fixed_pose",
            camera_id=camera_id,
            robot_id=reference["robot_id"] if board_to_base is not None else None,
            setup_id=setup,
            pattern=workflow.pattern_config,
            pattern_sha256=workflow.pattern_sha256,
            board_frame=reference["board_frame"] if reference else "board",
            sample_count=1,
            current_solution="pose",
            samples=[
                dict(
                    image="original.png",
                    overlay="corners.jpg",
                    image_sha256=hashlib.sha256(png.tobytes()).hexdigest(),
                    camera_instance=instance,
                    timestamp=frame.received_at_unix,
                    sequence=frame.sequence,
                    image_size=obs["image_size"],
                    observation=obs,
                )
            ],
        )
        atomic_json(directory / "pattern.json", session["pattern"])
        atomic_json(directory / "pose.json", result)
        atomic_json(directory / "session.json", session)
        return dict(session=session, solution=result)
