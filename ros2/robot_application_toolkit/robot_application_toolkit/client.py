"""Dependency-free client for the existing controller HTTP API v1."""

import json
import math
import time
from urllib.error import HTTPError
from urllib.parse import quote, urlsplit
from urllib.request import Request, urlopen


def _reject_constant(value):
    raise ValueError(f"Non-finite JSON constant from controller: {value}")


def _finite_float(value):
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"Non-finite JSON number from controller: {value}")
    return number


class RobotClient:
    def __init__(self, url, timeout=5.0, control_token=None):
        if urlsplit(url).scheme not in ("http", "https"):
            raise ValueError("url must use http or https")
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("timeout must be finite and positive")
        self.url, self.timeout = url.rstrip("/"), timeout
        self.control_token = control_token

    def _request(self, method, path, payload=None, timeout=None):
        data = None if payload is None else json.dumps(payload, allow_nan=False).encode()
        request = Request(
            self.url + "/api/" + path,
            data=data,
            method=method,
            headers={
                "Content-Type": "application/json",
                **({"X-Control-Token": self.control_token} if self.control_token else {}),
            },
        )
        try:
            with urlopen(request, timeout=self.timeout if timeout is None else timeout) as response:
                return json.load(
                    response, parse_constant=_reject_constant, parse_float=_finite_float
                )
        except HTTPError as error:
            detail = error.read().decode(errors="replace")
            raise RuntimeError(f"HTTP {error.code}: {detail}") from error

    def info(self):
        return self._request("GET", "info")

    def state(self):
        return self._request("GET", "state")

    def enable(self):
        return self._request("POST", "enable")

    def stop(self):
        return self._request("POST", "stop")

    def disable(self):
        return self._request("POST", "disable")

    def frames(self):
        return self._request("GET", "frames")

    def configure_frames(self, *, tool=None, reference=None, tcp=None, revision=None):
        payload = {"tool": tool, "reference": reference}
        if tcp is not None:
            payload["tcp"] = tcp
        if revision is not None:
            payload["revision"] = revision
        return self._request("POST", "frames", payload)

    def settings(self):
        """Read optional controller runtime settings and their revision/bounds."""
        return self._request("GET", "settings")

    def configure_settings(self, changes, revision=None):
        """Explicit bounded update; controller enforces lease, idle and revision rules.

        This optional extension is not available on every controller. Callers must
        inspect settings first and retain the original values for scoped changes.
        No workspace is saved and no setting is automatically applied on connect.
        """
        return self._request("POST", "settings", {"changes": changes, "revision": revision})

    def gripper(self, width, effort=1.0):
        return self._request("POST", "gripper", {"width": width, "effort": effort})

    def freedrive(self, enabled):
        return self._request("POST", "freedrive", {"enabled": enabled})

    def acquire_control(self, owner, ttl_s=3.0):
        lease = self._request("POST", "control/acquire", {"owner": owner, "ttl_s": ttl_s})
        self.control_token = lease["token"]
        return lease

    def renew_control(self, ttl_s=3.0):
        return self._request("POST", "control/renew", {"ttl_s": ttl_s})

    def release_control(self):
        result = self._request("POST", "control/release", {})
        self.control_token = None
        return result

    def motion(self, motion_id):
        return self._request("GET", "motions/" + quote(motion_id, safe=""))

    def movej(self, positions, duration=None, *, joint_goal_tolerances=None):
        payload = dict(positions=list(positions), duration=duration)
        if joint_goal_tolerances is not None:
            payload["joint_goal_tolerances"] = list(joint_goal_tolerances)
        return self._request("POST", "movej", payload)

    def movel(self, pose, **options):
        return self._request("POST", "movel", dict(pose=pose, **options))

    def movec(self, via, pose, **options):
        return self._request("POST", "movec", dict(via=via, pose=pose, **options))

    def trajectory(self, points, joint_names=None):
        return self._request("POST", "trajectory", dict(points=points, joint_names=joint_names))

    def servo_joints(self, positions):
        return self._request("POST", "stream/joints", dict(positions=list(positions)))

    def firmware_mode(self, mode):
        """Optional experimental_firmware_joints capability; requires an existing lease."""
        return self._request("POST", "experimental/firmware-mode", dict(mode=mode))

    def firmware_joints(self, positions, speed_percent=1):
        """Publish a bounded firmware probe target; acceptance is not measured completion."""
        return self._request(
            "POST",
            "experimental/firmware-joints",
            dict(positions=list(positions), speed_percent=speed_percent),
        )

    def hold_reference(
        self,
        action,
        native_identity,
        expected_actuator_target,
        excursion_limit_rad=0.15,
        *,
        recenter_integral=None,
    ):
        """Explicit local support reference; acceptance never means achieved motion accuracy."""
        options = {}
        if recenter_integral is not None:
            if (
                not isinstance(recenter_integral, (list, tuple))
                or len(recenter_integral) != 6
                or any(type(value) is not bool for value in recenter_integral)
            ):
                raise ValueError("Integral recenter axes require six booleans")
            options["recenter_integral"] = list(recenter_integral)
        return self._request(
            "POST",
            "experimental/hold-reference",
            dict(
                action=action,
                native_identity=native_identity,
                expected_actuator_target=list(expected_actuator_target),
                excursion_limit_rad=excursion_limit_rad,
                **options,
            ),
        )

    def holding_damping(self, target_kd, duration_s=4.0, native_identity=None):
        """Optional leased gain experiment; completion still requires restore or acceptance."""
        return self._request(
            "POST",
            "experimental/holding-damping",
            dict(target_kd=list(target_kd), duration_s=duration_s, native_identity=native_identity),
        )

    def derate_holding_damping(
        self,
        target_kd,
        native_identity,
        effort_limits,
        duration_s=30.0,
        resume_id=None,
        velocity_limits=None,
        extend=False,
    ):
        """Optional bounded oscillating-hold recovery; never changes the held target."""
        return self._request(
            "POST",
            "experimental/holding-damping/derate",
            dict(
                target_kd=list(target_kd),
                native_identity=native_identity,
                effort_limits=list(effort_limits),
                duration_s=duration_s,
                resume_id=resume_id,
                **({} if velocity_limits is None else {"velocity_limits": list(velocity_limits)}),
                **({"extend": extend} if extend is not False else {}),
            ),
        )

    def restore_holding_gains(self, duration_s=4.0, disabled_reset=False):
        return self._request(
            "POST",
            "experimental/holding-damping/restore",
            dict(duration_s=duration_s, disabled_reset=disabled_reset),
        )

    def holding_stiffness(self, target_kp, native_identity, duration_s=4.0):
        return self._request(
            "POST",
            "experimental/holding-stiffness",
            dict(target_kp=list(target_kp), duration_s=duration_s, native_identity=native_identity),
        )

    def holding_stiffness_reduction(self, target_kp, native_identity, duration_s=4.0):
        return self._request(
            "POST",
            "experimental/holding-stiffness-reduction",
            dict(target_kp=list(target_kp), duration_s=duration_s, native_identity=native_identity),
        )

    def paired_holding_stiffness(
        self,
        target_kp,
        native_identity,
        effort_limits,
        reference_frames=None,
        duration_s=4.0,
        resume_id=None,
        restore=False,
    ):
        """Optional durable stiffness/reference pairs; no goal or accuracy acceptance."""
        return self._request(
            "POST",
            "experimental/holding-stiffness/paired",
            dict(
                target_kp=list(target_kp),
                native_identity=native_identity,
                effort_limits=list(effort_limits),
                duration_s=duration_s,
                reference_frames=(
                    None
                    if reference_frames is None
                    else [dict(can_id=f["can_id"], data=list(f["data"])) for f in reference_frames]
                ),
                resume_id=resume_id,
                restore=restore,
            ),
        )

    def paired_holding_damping(
        self,
        target_kd,
        native_identity,
        effort_limits,
        reference_frames=None,
        duration_s=4.0,
        resume_id=None,
        restore=False,
    ):
        """Optional durable damping/reference pairs; no goal or accuracy acceptance."""
        return self._request(
            "POST",
            "experimental/holding-damping/paired",
            dict(
                target_kd=list(target_kd),
                native_identity=native_identity,
                effort_limits=list(effort_limits),
                duration_s=duration_s,
                reference_frames=(
                    None
                    if reference_frames is None
                    else [dict(can_id=f["can_id"], data=list(f["data"])) for f in reference_frames]
                ),
                resume_id=resume_id,
                restore=restore,
            ),
        )

    def holding_effort_reduction(
        self,
        joint,
        target_equivalent_nm,
        native_identity,
        effort_limits,
        reference_frames=None,
        duration_s=4.0,
        resume_id=None,
        restore=False,
    ):
        """Optional fixed-gain recovery; equivalent effort is not measured contact force."""
        return self._request(
            "POST",
            "experimental/holding-effort-reduction",
            dict(
                joint=joint,
                target_equivalent_nm=target_equivalent_nm,
                native_identity=native_identity,
                effort_limits=list(effort_limits),
                reference_frames=(
                    None
                    if reference_frames is None
                    else [dict(can_id=f["can_id"], data=list(f["data"])) for f in reference_frames]
                ),
                duration_s=duration_s,
                resume_id=resume_id,
                restore=restore,
            ),
        )

    def holding_gains_accept(
        self, experiment_id, target_kp, target_kd, native_identity, observation_s=5.0
    ):
        """Verify and adopt an identified completed experiment; never starts ordinary motion."""
        return self._request(
            "POST",
            "experimental/holding-gains/accept",
            dict(
                experiment_id=experiment_id,
                target_kp=list(target_kp),
                target_kd=list(target_kd),
                native_identity=native_identity,
                observation_s=observation_s,
            ),
        )

    def holding_derating_adopt(
        self, experiment_id, target_kp, target_kd, native_identity, observation_s=300.0
    ):
        """Observe a completed downward recovery; never certifies stationary or TCP accuracy."""
        return self._request(
            "POST",
            "experimental/holding-damping/adopt-bounded",
            dict(
                experiment_id=experiment_id,
                target_kp=list(target_kp),
                target_kd=list(target_kd),
                native_identity=native_identity,
                observation_s=observation_s,
            ),
        )

    def servo_pose(self, pose):
        return self._request("POST", "stream/tcp", dict(pose=pose))

    def servo_twist(self, linear, angular=(0, 0, 0), frame="base"):
        return self._request(
            "POST", "stream/twist", dict(linear=list(linear), angular=list(angular), frame=frame)
        )

    def wait(self, motion, timeout=None, poll_interval=0.02):
        """Wait for measured completion. A local timeout does not stop the robot."""
        task = self.motion(motion) if isinstance(motion, str) else motion
        if timeout is None:
            timeout = task.get("duration", 30.0) + self.info().get("goal_timeout", 5.0) + 2.0
        if (
            not math.isfinite(timeout)
            or timeout <= 0
            or not math.isfinite(poll_interval)
            or poll_interval <= 0
        ):
            raise ValueError("timeout and poll_interval must be finite and positive")
        deadline = time.monotonic() + timeout
        path = "motions/" + quote(task["id"], safe="")
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("motion wait timed out; use stop() explicitly if needed")
            result = self._request("GET", path, timeout=min(self.timeout, remaining))
            if result["status"] == "succeeded":
                return result
            if result["status"] in ("cancelled", "aborted"):
                raise RuntimeError(f"motion {result['status']}: {result.get('error')}")
            if result["status"] not in ("queued", "running"):
                raise RuntimeError(f"unknown motion status: {result['status']}")
            time.sleep(min(poll_interval, max(0.0, deadline - time.monotonic())))

    def close(self):
        """No persistent connection; closing never changes controller state."""

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
