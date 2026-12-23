"""Bind shared-command M1 devices as observers in the lease-based vision consoles."""

import threading


def calibration_session():
    """Keep optional device dependencies out of other robots' startup paths."""
    try:
        from dobot_control.calibration import CalibrationSession
    except ImportError as exc:
        raise ValueError(f"M1 Pro 需要匹配的 dobot_control 和机器人工具库：{exc}") from exc
    return CalibrationSession()


class M1FeedbackReader:
    """Serialize native packet checks across the preview, teaching and camera threads."""

    def __init__(self, client):
        self.client = client
        self.lock = threading.Lock()
        self.window = self.authority = None

    def read(self, *, require_healthy=True):
        from robot_application_toolkit.console_control import fresh_state
        from robot_calibration.sessions import WindowedFeedback, capture_authority

        with self.lock:
            try:
                state = fresh_state(self.client, "hardware", require_healthy=require_healthy)
            except (RuntimeError, ValueError, TypeError, KeyError):
                self.window = None
                raise
            try:
                authority = capture_authority(state)
            except ValueError:
                self.window = None
                if not require_healthy:
                    return state  # Keep motion visible; capture validation rejects it.
                raise
            if self.window is None or authority != self.authority:
                self.window, self.authority = calibration_session(), authority
            return WindowedFeedback(state, self.window)


def is_m1(robot):
    return (
        robot.get("presentation", {}).get("package") == "dobot_control"
        or robot.get("information", {}).get("kinematics") == "m1pro_scara"
    )


def observation_descriptor(robot):
    info = robot.get("information", {})
    if not is_m1(robot):
        return robot

    # A read-only declaration need not have an info service. Model metadata
    # describes the installation; the live tool always comes from state.frames.
    if not info.get("base_frame"):
        try:
            from dobot_control.frames import FrameModel
        except ImportError as exc:
            raise ValueError(f"无法加载 M1 Pro 模型，请核对 dobot_control 及其依赖：{exc}") from exc

        metadata = FrameModel().metadata()
        for key in ("tcp_configuration", "tcp_offset", "tcp_orientation"):
            metadata.pop(key)
        info = {**metadata, **info}
    return {**robot, "services": {}, "information": info}


def intrinsic_candidates(stores, camera_id):
    """Read completed intrinsic solves only; size comes from their original inputs."""
    import json
    import math

    from robot_calibration.capture import safe_child
    from robot_calibration.scara import optical_parameters

    candidates = []
    for source, store in stores.items():
        for item in store.list():
            if item.get("camera_id") != camera_id or item.get("calibration_mode") != "intrinsic":
                continue
            try:
                session = store.read(item["id"])
                samples = {s["id"]: s for s in session["samples"]}
            except (KeyError, OSError, ValueError, TypeError):
                continue
            for entry in session["solutions"]:
                try:
                    if entry["status"] != "computed":
                        continue
                    file = safe_child(store.directory(item["id"]), entry["id"] + "/workflow.json")
                    result = json.loads(file.read_text())
                    if result["mode"] != "intrinsic" or result["status"] != "computed":
                        continue
                    inputs = [samples[key] for key in result["fit_ids"]]
                    if not inputs or any(
                        s["image_sha256"] != result["source_sha256"][s["id"]] for s in inputs
                    ):
                        continue
                    sizes = {tuple(s["image_size"]) for s in inputs}
                    if len(sizes) != 1:
                        continue
                    intrinsics = result["intrinsics"]
                    optics = optical_parameters(dict(intrinsics, image_size=list(sizes.pop())))
                    rms = intrinsics["rms_error"]
                    if not math.isfinite(rms) or rms < 0:
                        continue
                    candidates.append(
                        dict(
                            **optics,
                            name=session["name"],
                            camera_id=camera_id,
                            setup_id=session["setup_id"],
                            source=source,
                            session_id=session["id"],
                            solution_id=entry["id"],
                            rms_px=rms,
                            accepted=result.get("accepted") is True,
                            solved_unix=file.stat().st_mtime,
                        )
                    )
                except (OSError, KeyError, TypeError, ValueError, OverflowError):
                    continue  # A damaged historical result must not mask other valid solves.
    return sorted(candidates, key=lambda c: c["solved_unix"], reverse=True)
