"""Transport-neutral robot transactions with instance fencing and bounded deduplication.

This module never owns a driver or bypasses its controller. All state, control lease,
interlocks, motion completion and stop semantics remain in that controller.
"""

import base64
import copy
import hashlib
import json
import math
import re
import threading
import time
import uuid

READS = {
    "preview_cartesian_path",
    "info",
    "state",
    "frames",
    "settings",
    "motion",
    "calibration",
    "calibration_file",
    "load_settings",
}
OPERATIONS = READS | {
    "enable",
    "disable",
    "stop",
    "acquire_control",
    "renew_control",
    "release_control",
    "gripper",
    "freedrive",
    "movej",
    "movel",
    "movec",
    "trajectory",
    "servo_joints",
    "servo_pose",
    "servo_twist",
    "firmware_mode",
    "firmware_joints",
    "holding_damping",
    "hold_reference",
    "holding_stiffness",
    "holding_stiffness_reduction",
    "holding_gains_accept",
    "holding_derating_adopt",
    "derate_holding_damping",
    "paired_holding_stiffness",
    "paired_holding_damping",
    "holding_effort_reduction",
    "holding_probe",
    "save_settings",
    "start_calibration",
    "apply_calibration",
}
TOKENLESS = READS | {"acquire_control", "stop", "request_status"}
IDENTIFIER = re.compile(r"[A-Za-z0-9_-]{1,128}\Z")


def finite_json(value):
    """Reject non-finite numbers recursively, including overflow of ordinary JSON floats."""
    if isinstance(value, float) and not math.isfinite(value):
        raise ValueError("non-finite JSON number")
    if isinstance(value, dict):
        for item in value.values():
            finite_json(item)
    elif isinstance(value, list):
        for item in value:
            finite_json(item)
    return value


class ControlDispatcher:
    def __init__(
        self,
        controller,
        control_scope,
        *,
        wall_clock=time.time,
        clock=time.monotonic,
        capacity=4096,
    ):
        self.controller, self.control_scope = controller, control_scope
        # Only the controller can opt into shared commands. No request field
        # changes this policy or relaxes instance, deadline or replay checks.
        self.shared_commands = getattr(controller, "shared_commands", False) is True
        self.wall_clock, self.clock, self.capacity = wall_clock, clock, capacity
        self.instance = uuid.uuid4().hex
        self.started_wall, self.started_mono = self.wall_clock(), self.clock()
        self.lock = threading.RLock()
        self.records = {}

    def _response(self, request_id, success, code, result=None, message=""):
        return {
            "server_instance": self.instance,
            "request_id": request_id,
            "success": success,
            "code": code,
            "result_json": json.dumps(result, allow_nan=False),
            "message": message,
        }

    def dispatch(self, request):
        request_id = request.get("request_id", "")
        if not isinstance(request_id, str) or not IDENTIFIER.fullmatch(request_id):
            return self._response("", False, "INVALID_REQUEST", message="invalid request_id")
        try:
            if type(request.get("schema_version")) is not int or request["schema_version"] != 1:
                raise ValueError("unsupported schema_version")
            operation = request["operation"]
            if operation not in OPERATIONS | {"request_status"}:
                raise ValueError("unsupported operation")
            payload_text = request["payload_json"]
            if not isinstance(payload_text, str) or len(payload_text) > 262144:
                raise ValueError("payload too large")
            payload = finite_json(json.loads(payload_text))
            if not isinstance(payload, dict):
                raise ValueError("payload must be an object")
            token = request["control_token"]
            if not isinstance(token, str) or len(token) > 256:
                raise ValueError("invalid control token")
            deadline = request["deadline_unix"]
            if type(deadline) not in (int, float) or not math.isfinite(deadline):
                raise ValueError("invalid deadline")
            server = request["server_instance"]
            if not isinstance(server, str):
                raise ValueError("invalid server instance")
            # Only reads may discover an instance. A stale producer cannot command a restart.
            if server != self.instance and (server or operation not in READS):
                return self._response(
                    request_id,
                    False,
                    "SERVER_CHANGED",
                    message="read info and explicitly create a new control session",
                )
            if not self.shared_commands and operation not in TOKENLESS and not token:
                return self._response(
                    request_id, False, "CONTROL_REQUIRED", message="explicit control lease required"
                )
            fingerprint = hashlib.sha256(
                json.dumps(request, sort_keys=True, allow_nan=False).encode()
            ).hexdigest()
            token_hash = hashlib.sha256(token.encode()).hexdigest()
        except (KeyError, TypeError, ValueError, RecursionError):
            return self._response(
                request_id, False, "INVALID_REQUEST", message="malformed control request"
            )

        mutating = operation not in READS | {"request_status"}
        with self.lock:
            previous = self.records.get(request_id)
            if previous:
                if previous["fingerprint"] != fingerprint:
                    return self._response(request_id, False, "REQUEST_ID_CONFLICT")
                return (
                    copy.deepcopy(previous["response"])
                    if previous["response"]
                    else self._response(
                        request_id,
                        False,
                        "IN_PROGRESS",
                        message="request already executing; do not resend",
                    )
                )
            if not 0 < deadline - self.wall_clock() <= 30:
                return self._response(request_id, False, "EXPIRED_REQUEST")
            drift = (self.wall_clock() - self.started_wall) - (self.clock() - self.started_mono)
            if mutating and abs(drift) > 0.5:
                return self._response(
                    request_id,
                    False,
                    "CLOCK_CHANGED",
                    message="control clock changed; re-establish server and session explicitly",
                )
            if operation == "request_status":
                if set(payload) != {"request_id"} or not isinstance(payload["request_id"], str):
                    return self._response(request_id, False, "INVALID_REQUEST")
                record = self.records.get(payload["request_id"])
                if record is None:
                    return self._response(request_id, False, "RESULT_UNKNOWN")
                if record["token_hash"] != token_hash:
                    return self._response(request_id, False, "CONTROL_REQUIRED")
                return self._response(
                    request_id, True, "OK", record["response"] or {"code": "IN_PROGRESS"}
                )
            if mutating:
                for key, record in list(self.records.items()):
                    if record["response"] is not None and self.clock() - record["created"] > 60:
                        del self.records[key]
                if len(self.records) >= self.capacity:
                    return self._response(
                        request_id, False, "BUSY", message="transaction cache full"
                    )
                self.records[request_id] = {
                    "fingerprint": fingerprint,
                    "token_hash": token_hash,
                    "created": self.clock(),
                    "response": None,
                }
        try:
            method = getattr(self.controller, operation, None)
            if not callable(method):
                response = self._response(request_id, False, "UNSUPPORTED_CAPABILITY")
            else:
                with self.control_scope(token or None):
                    result = method(**payload)
                if operation == "calibration_file":
                    # The controller validates allowed job/file names; never
                    # expose a server-side filesystem path to the remote UI.
                    with result.open("rb") as stream:
                        content = stream.read(2 * 1024 * 1024 + 1)
                    if len(content) > 2 * 1024 * 1024:
                        raise ValueError("calibration download exceeds 2 MiB")
                    result = {
                        "name": result.name,
                        "base64": base64.b64encode(content).decode("ascii"),
                    }
                try:
                    response = self._response(request_id, True, "OK", result)
                except (TypeError, ValueError, RecursionError):
                    response = self._response(
                        request_id,
                        False,
                        "RESULT_UNKNOWN",
                        message="controller returned an invalid result after execution; inspect state",
                    )
        except (TypeError, ValueError) as exc:
            response = self._response(request_id, False, "REJECTED", message=str(exc))
        except (RuntimeError, KeyError) as exc:
            response = self._response(request_id, False, "CONTROLLER_ERROR", message=str(exc))
        except Exception:
            # An exception may occur after a side effect. Never label this safely retryable.
            response = self._response(
                request_id,
                False,
                "RESULT_UNKNOWN",
                message="controller result unknown; inspect state before recovery",
            )
        if mutating:
            with self.lock:
                self.records[request_id]["response"] = response
        return copy.deepcopy(response)
