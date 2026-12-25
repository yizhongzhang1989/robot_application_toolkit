"""Passive device discovery, calibrated observations and portable run artifacts."""

import csv
import json
import math
import threading
import time
import uuid
from contextlib import contextmanager

import cv2
import numpy as np
from robot_calibration.capture import atomic_json
from robot_calibration.sessions import RobotNotStationary, validate_capture_state
from robot_runtime_common.calibration_catalog import setup_name
from robot_runtime_common.ros_devices import DeviceSubscriber
from robot_runtime_common.tcp_catalog import digest


def save_image(path, image):
    if not cv2.imwrite(str(path), image):
        raise OSError(f"Cannot write {path}")


def independent_validation(result, solution_id):
    if not isinstance(result, dict) or result.get("solution_id") != solution_id:
        return False
    ids = result.get("sample_ids")
    if (
        not isinstance(ids, list)
        or not all(isinstance(v, str) and v for v in ids)
        or len(set(ids)) != len(ids)
        or len(ids) < 3
    ):
        return False
    errors = np.asarray(result.get("errors_m"), dtype=float)
    return (
        errors.shape == (len(ids),)
        and np.isfinite(errors).all()
        and (errors >= 0).all()
        and math.isclose(result.get("max_m", -1), float(errors.max()))
        and math.isclose(result.get("rms_m", -1), float(np.sqrt(np.mean(errors**2))))
        and result.get("scope") == "operator_aligned_fixed_point_position_consistency"
    )


@contextmanager
def discovery(station, ids):
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions

    context = Context()
    rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("scara_touch_" + uuid.uuid4().hex[:10], context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    devices = DeviceSubscriber(node, station, "hardware", subscribe_data=False)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    def read():
        rows = devices.report()
        return {k: rows[k]["descriptor"] for k in ids if rows.get(k, {}).get("status") == "online"}

    try:
        deadline = time.monotonic() + 6
        while set(read()) != set(ids):
            if time.monotonic() > deadline:
                raise RuntimeError(f"Missing devices in this ROS domain: {set(ids) - set(read())}")
            time.sleep(0.05)
        yield read
    finally:
        executor.shutdown()
        thread.join(3)
        devices.close()
        node.destroy_node()
        context.try_shutdown()


def binding(devices):
    return {k: dict(instance=d["instance_id"], topics=d["topics"]) for k, d in devices.items()}


def sample(source, count=1):
    frames = []
    for _ in range(count):
        frames.append(
            source.read(
                after_sequence=frames[-1].sequence if frames else 0, timeout_s=5, max_age_s=0.35
            )
        )
    return frames


def sample_after(source, not_before, check, *, count=5, timeout_s=3.0):
    """Require source-timestamped frames newer than a confirmed physical stop.

    A frame can satisfy the ordinary age limit while still predating the stop.
    RosImageSource expresses the source header time on the local monotonic clock.
    This is one bounded acquisition, not a retry of a failed board comparison.
    """
    frames, sequence = [], 0
    deadline = time.monotonic() + timeout_s
    while len(frames) < count:
        check()
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError(f"停止后新图像不足：已收到 {len(frames)}/{count} 帧")
        try:
            frame = source.read(
                after_sequence=sequence, timeout_s=min(0.15, remaining), max_age_s=0.35
            )
        except TimeoutError:
            continue
        stamp = frame.received_monotonic
        if not math.isfinite(stamp) or stamp > time.monotonic() or frame.sequence <= sequence:
            raise ValueError("停止后复核图像的时间戳或帧序号无效")
        sequence = frame.sequence
        if stamp > not_before:
            frames.append(frame)
    check()
    return frames


def stationary(reader):
    deadline = time.monotonic() + 3
    while True:
        state = reader.read()
        try:
            validate_capture_state(state, "hardware")
            return state
        except RobotNotStationary:
            if time.monotonic() >= deadline:
                raise
            time.sleep(0.025)


def plan_files(folder, plan, frames):
    board = plan["board"]
    if board.get("pattern"):
        atomic_json(folder / "pattern.json", board["pattern"])
    ids = [s["index"] for s in plan["steps"] if s["phase"] in ("position", "probe_limit")]
    targets = {p["index"]: p for p in board["targets"]}
    frame = next(f for f in frames if f.sequence == board["reference_sequence"])
    overlay = frame.image.copy()
    pixels = []
    distance = board.get("point_distance_mm")
    endpoints = {s["index"]: s["tcp_m"] for s in plan["steps"] if s["phase"] == "position"}
    with (folder / "corners.csv").open("w", newline="") as out:
        writer = csv.writer(out)
        writer.writerow(
            ["order", "native_index", "u_px", "v_px", "x_mm", "y_mm", "z_mm", "observations"]
            + (["target_z_mm", "point_distance_mm"] if distance is not None else [])
        )
        for order, i in enumerate(ids, 1):
            target = targets[i]
            seen = target["observations"]
            px = next(
                (r["pixel"] for r in seen if r["sequence"] == frame.sequence), seen[0]["pixel"]
            )
            writer.writerow(
                [order, i, *px, *[round(x * 1000, 5) for x in target["point_m"]], len(seen)]
                + ([round(endpoints[i][2] * 1000, 5), distance] if distance is not None else [])
            )
            pixels.append(tuple(np.rint(px).astype(int)))
    cv2.polylines(overlay, [np.array(pixels, np.int32)], False, (215, 170, 30), 2, cv2.LINE_AA)
    for i, pt in enumerate(pixels, 1):
        cv2.circle(overlay, pt, 5, (0, 235, 255), -1)
        pos = pt[0] + 5, pt[1] - 5
        for color, width in [((0, 0, 0), 3), ((30, 255, 255), 1)]:
            cv2.putText(
                overlay, str(i), pos, cv2.FONT_HERSHEY_SIMPLEX, 0.49, color, width, cv2.LINE_AA
            )
    save_image(folder / "route.jpg", overlay)
    atomic_json(folder / "plan.json", plan)
    (folder / "plan.sha256").write_text(digest(plan) + "\n")


def calibration(store, tools, args):
    setup_name(args.setup)
    active = store.read_active()
    if args.version:
        bundle = store.read(args.setup, args.version)
    elif active and active["manifest"]["setup_id"] == args.setup:
        bundle = active
    else:
        latest = json.loads((store.root / args.setup / "manifest.json").read_text())
        bundle = store.read(args.setup, latest["version"])
    robot = bundle["robots"][args.robot]
    entry = tools.entry(args.robot, "hardware", args.tool)
    source = entry["provenance"]
    if (
        source["setup_id"] != args.setup
        or source.get("accepted_by_operator") is not True
        or entry["model_binding"]["model_geometry_sha256"] != robot["base"]["model_sha256"]
    ):
        raise ValueError("Wrong tool installation, model or unreviewed tool")
    tool = entry["definition"]["position"]
    if len(tool) != 3 or not np.isfinite(tool).all():
        raise ValueError("Invalid TCP translation")
    reasons = []
    if not active or active["manifest"] != bundle["manifest"]:
        reasons.append("待验收：标定参数库尚未启用所选相机/机器人版本")
    evidence = robot["tcp"]["tools"].get(source["tool_id"])
    if (
        not evidence
        or evidence["source"]["solution_id"] != source["solution_id"]
        or (
            evidence["source"]["session_id"] != source["session_id"]
            or evidence["candidate_tool"]["position"] != tool
        )
    ):
        reasons.append("待核对：所选版本没有包含当前工具的同一份 TCP 求解")
    if not args.position_only and not independent_validation(
        (evidence or {}).get("validation"), source["solution_id"]
    ):
        reasons.append("待复核：版本中缺少当前吸嘴解的至少三个独立对针验证记录")
    return bundle, entry, reasons
