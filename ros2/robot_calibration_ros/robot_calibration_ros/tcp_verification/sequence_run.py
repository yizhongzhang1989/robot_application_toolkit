"""Supervise one standard MoveIt sequence and retain actual feature evidence."""

import math
import threading
import time

from robot_calibration.capture import atomic_json
from robot_runtime_common.tcp_catalog import digest

from . import acquisition as field
from .sequence_state import healthy, identity, tool_pose


class SequenceRun:
    speed_l = acc_l = None
    phase, index = "preflight", None

    def __init__(self, plan, compiled, client, action, cameras, board, folder, bound):
        self.plan, self.compiled, self.client, self.action = plan, compiled, client, action
        self.cameras, self.board, self.folder, self.bound = cameras, board, folder, bound
        self.abort, self.retired = threading.Event(), threading.Event()
        self.lock = threading.RLock()
        self.fault, self.receipt = None, None
        self.rows, self.frames = [], {}
        self.cursor, self.previous_ms, self.pending = 0, -math.inf, None
        self.report = dict(
            status="running",
            plan_sha256=digest(plan),
            mode="hardware",
            completed=self.rows,
            points_per_round=sum(s["phase"] == "position" for s in plan["steps"]),
            rounds=1,
            measured_legs=0,
            position_verified=False,
            contact_verified=False,
            physical_corner_centering_verified=False,
            stop_confirmed=False,
            collision_checked=False,
            motion_completed=False,
            started_unix=time.time(),
            rate_basis=plan["sequence_profile"]["rate_basis"],
            observations=[],
        )

    def persist(self):
        atomic_json(self.folder / "result.json", self.report)

    def guard(self):
        if self.abort.is_set():
            raise RuntimeError(self.fault or "运行已停止")
        if not self.bound():
            raise RuntimeError("配置、标定或设备绑定在运行期间改变")

    def request_cancel(self):
        try:
            self.receipt.cancel()
        except Exception as exc:
            # Keep the original receipt and inspect its result/hold separately;
            # an unavailable cancellation ACK does not justify resubmission.
            self.report.setdefault("cancel_error", str(exc))

    def watch(self):
        while not self.retired.wait(0.025):
            state = None
            try:
                self.guard()
                state = self.client.state()
                healthy(state)
                if identity(state) != self.plan["controller_identity"] or not state["enabled"]:
                    raise RuntimeError("机器人实例、模型、工具或使能状态改变")
                frames = {
                    key: camera.read(timeout_s=0.05, max_age_s=0.4)
                    for key, camera in self.cameras.items()
                }
                with self.lock:
                    if self.retired.is_set():
                        return
                    self.frames = frames
                    if state.get("feedback_frozen"):
                        self.report["repeated_feedback_observed"] = True
                    if self.receipt:
                        self.receipt.heartbeat()
            except Exception as exc:
                with self.lock:
                    if self.retired.is_set():
                        return
                    self.fault = self.fault or str(exc)
                    self.report.setdefault(
                        "observation_failure",
                        dict(
                            source="monitor",
                            error=self.fault,
                            time_unix=time.time(),
                            phase=self.phase,
                            index=self.index,
                            motion_completed=self.report["motion_completed"],
                            robot_state=state,
                            frames={
                                k: dict(
                                    sequence=v.sequence,
                                    age_s=(
                                        time.monotonic() - v.received_monotonic
                                        if hasattr(v, "received_monotonic")
                                        else None
                                    ),
                                )
                                for k, v in self.frames.items()
                            },
                        ),
                    )
                    self.abort.set()
                    if self.receipt:
                        self.request_cancel()
                return

    def _step(self, step, sample, actual):
        self.index, self.phase = step["index"], step["phase"]
        if self.phase == "position":
            if self.pending is not None:
                raise RuntimeError("前一特征点缺少抬升实测")
            self.pending = dict(
                index=self.index,
                nominal_m=step["tcp_m"],
                measured_tcp_m=actual,
                feature_m=self.plan["board"]["reference"]["xyz"][self.index],
                point_distance_mm=self.plan["board"]["point_distance_mm"],
                timestamp_ms=sample["timestamp_ms"],
                joints=sample["positions"],
                contact_verified=False,
                motion_id=self.receipt.id,
                images={},
            )
            # Buffered context images, explicitly not synchronized metrology.
            for name, frame in self.frames.copy().items():
                file = f"point-{self.index}-{name}.jpg"
                field.save_image(self.folder / file, frame.image)
                self.pending["images"][name] = file
        elif self.phase == "lift":
            if self.pending is None or self.pending["index"] != self.index:
                raise RuntimeError("抬升实测与特征点不匹配")
            self.pending.update(returned_tcp_m=actual, lift_timestamp_ms=sample["timestamp_ms"])
            self.rows.append(self.pending)
            self.pending = None

    def evidence_identity(self, evidence):
        sequence = self.compiled.request
        if (
            evidence.get("id") != self.receipt.id
            or evidence.get("evidence_schema") != 1
            or evidence.get("joint_names") != list(sequence.joint_names)
            or evidence.get("base_frame") != sequence.base_frame
            or evidence.get("link") != sequence.link
            or evidence.get("target_offset") != list(sequence.target_offset)
        ):
            raise RuntimeError("动作 UUID、坐标系或工具实测证据不匹配")

    def stopped_evidence(self):
        """Retain the driver's terminal prefix, including unverified observations.

        Camera/geometry failures must not erase measurements that arrived just
        before stopping. These raw records never increase completed point count.
        """
        page = self.client.motion(self.receipt.id, cursor=0)
        self.evidence_identity(page)
        total = page["completed_count"]
        if (
            type(total) is not int
            or not 0 <= total <= len(self.compiled.step_groups)
            or page["status"] not in ("succeeded", "aborted")
        ):
            raise RuntimeError("停止后的序列证据仍未终结或数量不合法")
        metadata = {k: v for k, v in page.items() if k not in ("offset", "completed")}
        records = []
        while True:
            if (
                {k: v for k, v in page.items() if k not in ("offset", "completed")} != metadata
                or page["offset"] != len(records)
                or len(records) + len(page["completed"]) > total
                or [r.get("segment") for r in page["completed"]]
                != list(range(len(records), len(records) + len(page["completed"])))
            ):
                raise RuntimeError("停止后的逐段证据分页改变或不连续")
            records.extend(page["completed"])
            if len(records) == total:
                break
            if not page["completed"]:
                raise RuntimeError("停止后的逐段证据缺页")
            page = self.client.motion(self.receipt.id, cursor=len(records))
        evidence = dict(metadata, completed=records)
        atomic_json(self.folder / "stopped-sequence.json", evidence)
        self.report.update(
            stopped_evidence="stopped-sequence.json",
            observed_segments_at_stop=total,
            unfinished_point=self.pending,
        )
        return evidence

    def record_stop(self):
        """A terminal receipt and same-device released state are separate proofs."""
        from action_msgs.msg import GoalStatus

        held = False
        try:
            terminal = self.receipt.wait(5)
            self.report["terminal_action"] = dict(
                status=terminal.status, code=terminal.result.response.error_code.val
            )
            if terminal.status not in (
                GoalStatus.STATUS_SUCCEEDED,
                GoalStatus.STATUS_CANCELED,
                GoalStatus.STATUS_ABORTED,
            ):
                raise RuntimeError("停止后原动作仍无明确终态")
            evidence = self.stopped_evidence()
            held = evidence["stop_confirmed"] is True
            self.report["goal_final_generation"] = evidence.get("final_generation")
        except Exception as exc:
            self.report["stop_error"] = str(exc)
        try:
            # Even when the action/evidence query failed, retain an independently
            # observed stop point. It must not by itself mark that goal stopped.
            final = healthy(self.client.query_state(), released=True)
            if identity(final) != self.plan["controller_identity"]:
                raise RuntimeError("停止后机器人或工具身份改变，不能归属停点")
            _, pose = tool_pose(
                final, self.plan["tool"]["definition"], self.plan["sequence_profile"]
            )
            self.report.update(
                stop_confirmed=held,
                final=final["positions"],
                final_tcp_m=pose["position"],
                final_generation=final.get("command_generation"),
            )
        except Exception as exc:
            self.report["stop_state_error"] = str(exc)
            self.report["stop_confirmed"] = False

    def consume(self, evidence):
        self.evidence_identity(evidence)
        sequence = self.compiled.request
        records = evidence["completed"]
        offset = evidence.get("offset", 0)
        total = evidence.get("completed_count", len(records))
        if offset not in (0, self.cursor) or not self.cursor <= offset + len(
            records
        ) <= total <= len(self.compiled.step_groups):
            raise RuntimeError("逐段实测记录倒退或越界")
        for sample in records[self.cursor - offset :]:
            stamp = sample.get("timestamp_ms")
            distance = sample.get("distance_m")
            pose = sample.get("constrained_pose")
            if (
                sample.get("segment") != self.cursor
                or sample.get("endpoint_observed") is not True
                or type(stamp) not in (int, float)
                or not math.isfinite(stamp)
                or stamp < self.previous_ms
                or not pose
                or type(distance) not in (int, float)
                or not math.isfinite(distance)
                or not 0 <= distance <= 0.003
            ):
                raise RuntimeError(f"第 {self.cursor + 1} 段缺少有效的实测到位证据")
            actual = pose["position"]
            target = sequence.segments[self.cursor].position
            if (
                len(actual) != 3
                or not all(math.isfinite(v) for v in actual)
                or math.dist(actual, target) > 0.003
            ):
                raise RuntimeError("实测 TCP 偏离已冻结的路径端点")
            observed = sample.get("measured_speeds") or {}
            native = observed.get("source") == "30004" and observed.get("samples", 0) > 0
            for key in ("speed_l", "acc_l"):
                value = observed.get(key)
                if isinstance(value, list):
                    value = value[0] if len(value) == 1 else None
                setattr(
                    self,
                    key,
                    value if native and type(value) is int and 1 <= value <= 100 else None,
                )
            self.report["observations"].append(sample)
            for step_index in self.compiled.step_groups[self.cursor]:
                self._step(self.plan["steps"][step_index], sample, actual)
            self.cursor += 1
            self.previous_ms = stamp
            self.report["measured_legs"] = self.cursor
        if (
            self.cursor == len(self.compiled.step_groups)
            and self.pending is None
            and len(self.rows) == self.report["points_per_round"]
        ):
            # Every endpoint, including return, has actual evidence. The driver
            # now holds/releases the robot; its stop transaction may suspend
            # ordinary state publication. End only the motion-phase watcher:
            # the original action result, confirmed hold, binding guards and
            # fresh final device state remain mandatory below.
            with self.lock:
                self.guard()
                self.report["motion_completed"] = True
                self.retired.set()
        self.persist()

    def final_state(self, evidence):
        final = healthy(self.client.query_state(), idle=True, released=True)
        if identity(final) != self.plan["controller_identity"] or final.get(
            "command_generation"
        ) != evidence.get("final_generation"):
            raise RuntimeError("最终机器人身份或标定工具改变")
        _, pose = tool_pose(final, self.plan["tool"]["definition"], self.plan["sequence_profile"])
        if math.dist(pose["position"], self.plan["start_tcp_m"]) > 0.003:
            raise RuntimeError("最终实测 TCP 未返回起点")
        return final, pose

    def verify_final_board(self):
        from .board import BoardObservationUnstable

        record = dict(
            status="checking", stage="capture", not_before_monotonic=time.monotonic(), attempts=[]
        )
        self.report["completion_check"] = record
        deadline = record["not_before_monotonic"] + 3.0
        after = record["not_before_monotonic"]
        try:
            for number in range(1, 6):
                record["stage"] = "capture"
                frames = field.sample_after(
                    self.cameras["top"],
                    after,
                    self.guard,
                    timeout_s=max(0.0, deadline - time.monotonic()),
                )
                record["frames"] = []
                attempt = dict(number=number, frames=record["frames"])
                record["attempts"].append(attempt)
                for index, frame in enumerate(frames, 1):
                    name = f"completion-{number}-top-{index}.png"
                    field.save_image(self.folder / name, frame.image)
                    record["frames"].append(
                        dict(
                            image=name,
                            sequence=frame.sequence,
                            connection_id=frame.connection_id,
                            source_unix=frame.received_at_unix,
                            source_monotonic=frame.received_monotonic,
                        )
                    )
                record["stage"] = "frame_consistency"
                try:
                    observed = self.board.freeze(frames)
                except BoardObservationUnstable as exc:
                    attempt.update(status="unstable", error=str(exc))
                    atomic_json(self.folder / "completion-check.json", record)
                    if number == 5 or time.monotonic() >= deadline:
                        raise ValueError(
                            f"停止后观测未在 3 秒、最多 5 组采样内稳定：{exc}"
                        ) from exc
                    after = frames[-1].received_monotonic
                    continue
                attempt["status"] = "stable"
                if time.monotonic() >= deadline:
                    raise TimeoutError("停止后稳定图像的求解超过 3 秒期限")
                break
            atomic_json(self.folder / "completion-board.json", observed)
            record["board"] = "completion-board.json"
            record["stage"] = "reviewed_board"
            self.guard()
            shift = self.board.check_reviewed(self.plan["board"], observed)
            record.update(status="passed", max_shift_m=shift)
        except Exception as exc:
            record.update(status="failed", error=str(exc) or type(exc).__name__)
            stage = {
                "capture": "停止后采图",
                "frame_consistency": "多帧稳定性检查",
                "reviewed_board": "与执行前板位比较",
            }[record["stage"]]
            raise RuntimeError(
                f"结束后标定板复核未通过（{stage}）：{record['error']}；"
                "复核记录：completion-check.json"
            ) from exc
        finally:
            atomic_json(self.folder / "completion-check.json", record)
            self.persist()

    def run(self):
        from action_msgs.msg import GoalStatus
        from moveit_msgs.msg import MoveItErrorCodes

        watcher = threading.Thread(target=self.watch, daemon=True)
        try:
            self.guard()
            self.frames = {k: field.sample(v)[0] for k, v in self.cameras.items()}
            self.receipt = self.action.execute(self.compiled.request.message())
            self.report["motion_id"] = self.receipt.id
            self.persist()
            watcher.start()
            result = None
            while result is None:
                self.guard()
                try:
                    result = self.receipt.wait(0.05)
                except TimeoutError:
                    pass
                # Admission may still be pending. A missing evidence record is
                # only expected before its context starts, never after success.
                if (self.receipt.feedback or result is not None) and (
                    result is None or result.status == GoalStatus.STATUS_SUCCEEDED
                ):
                    evidence = self.client.motion(self.receipt.id, cursor=self.cursor)
                    self.consume(evidence)
            if (
                result.status != GoalStatus.STATUS_SUCCEEDED
                or result.result.response.error_code.val != MoveItErrorCodes.SUCCESS
            ):
                raise RuntimeError(
                    "标准动作执行未成功："
                    + self.receipt.failure_reason(result)
                    + f"；动作 UUID={self.receipt.id}，status={result.status}"
                )
            evidence = self.client.motion(self.receipt.id, cursor=self.cursor)
            self.consume(evidence)
            while self.cursor < evidence.get("completed_count", self.cursor):
                evidence = self.client.motion(self.receipt.id, cursor=self.cursor)
                self.consume(evidence)
            if (
                evidence["status"] != "succeeded"
                or not evidence["stop_confirmed"]
                or self.cursor != len(self.compiled.step_groups)
                or self.pending is not None
                or len(self.rows) != self.report["points_per_round"]
            ):
                raise RuntimeError("动作缺少完整逐点、末段或保持证据")
            self.report["motion_completed"] = True
            self.guard()
            # Confirm return/release before defining the camera time barrier.
            # Ordinary "fresh" images may still belong to the last return move.
            self.final_state(evidence)
            self.verify_final_board()
            self.guard()
            final, pose = self.final_state(evidence)
            with self.lock:
                self.guard()
                self.retired.set()
                self.report.update(
                    status="completed",
                    position_verified=True,
                    stop_confirmed=True,
                    final=final["positions"],
                    final_tcp_m=pose["position"],
                    final_generation=final.get("command_generation"),
                )
        except Exception as exc:
            self.report.update(status="failed", error=str(exc), monitor_error=self.fault)
            if self.receipt:
                self.request_cancel()
                self.record_stop()
            raise
        finally:
            with self.lock:
                self.retired.set()
            if watcher.ident:
                watcher.join(2)
            self.report.update(phase=self.phase, index=self.index, finished_unix=time.time())
            self.persist()
        return self.report
