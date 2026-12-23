"""Read-only camera and robot feedback recording during an independently owned task."""

import hashlib
import json
import math
import threading
import time
from pathlib import Path

import cv2


def record(robot, camera, directory, *, duration_s=120, frame_interval_s=0.15, image_format="jpeg"):
    if not math.isfinite(duration_s) or not 0 < duration_s <= 600:
        raise ValueError("observation duration must be within 0..600 seconds")
    if not math.isfinite(frame_interval_s) or not 0.05 <= frame_interval_s <= 1:
        raise ValueError("frame interval must be within 0.05..1 seconds")
    if image_format not in ("jpeg", "png"):
        raise ValueError("observation image format must be jpeg or png")
    root = Path(directory)
    root.mkdir(parents=True, exist_ok=False)
    result = {
        "status": "starting",
        "hardware_commands_sent": False,
        "motion_authorized": False,
        "scope": "read-only recording; no lease, motion, stop, enable or parameter commands",
        "timestamp_scope": "host decode receipt; exposure time unavailable",
        "camera_topic": getattr(camera, "topic", None),
        "camera_mode": getattr(camera, "mode", None),
        "image_format": image_format,
        "lossless_images": image_format == "png",
    }

    def save():
        path = root / "report.json"
        temporary = path.with_suffix(".tmp")
        temporary.write_text(json.dumps(result, indent=2))
        temporary.replace(path)

    save()
    done = threading.Event()
    failures = []
    worker = None
    try:
        camera.read(timeout_s=12, max_age_s=0.2)
        initial = robot.state()
        result.update(
            initial=initial,
            settings=robot.settings(),
            decoder_threads_applied=getattr(camera, "decoder_threads_applied", None),
            status="observing",
        )
        save()

        def states():
            try:
                previous = None
                with (root / "states.jsonl").open("w") as stream:
                    while not done.is_set():
                        state = robot.state()
                        received = time.monotonic()
                        if state["timestamp"] != previous:
                            stream.write(
                                json.dumps({"received_monotonic": received, "state": state}) + "\n"
                            )
                            stream.flush()
                            previous = state["timestamp"]
                        done.wait(0.01)
            except Exception as exc:
                failures.append(str(exc))
                done.set()

        worker = threading.Thread(target=states, daemon=True)
        worker.start()
        until, sequence, count = time.monotonic() + duration_s, 0, 0
        with (root / "frames.jsonl").open("w") as stream:
            while time.monotonic() < until and not done.is_set():
                start = time.monotonic()
                before = robot.state()
                frame = camera.read(after_sequence=sequence, timeout_s=0.4, max_age_s=0.2)
                after = robot.state()
                if frame.sequence <= sequence:
                    raise RuntimeError("camera sequence did not advance")
                if before["frames"] != initial["frames"] or after["frames"] != initial["frames"]:
                    raise RuntimeError("controller frame configuration changed")
                sequence = frame.sequence
                extension = ".png" if image_format == "png" else ".jpg"
                parameters = (
                    [cv2.IMWRITE_PNG_COMPRESSION, 1]
                    if image_format == "png"
                    else [cv2.IMWRITE_JPEG_QUALITY, 96]
                )
                encoded, data = cv2.imencode(extension, frame.image, parameters)
                if not encoded:
                    raise RuntimeError("motion observation image encoding failed")
                name = f"frame-{count:05}{extension}"
                contents = data.tobytes()
                (root / name).write_bytes(contents)
                stream.write(
                    json.dumps(
                        {
                            "image": name,
                            "sha256": hashlib.sha256(contents).hexdigest(),
                            "source": {
                                "image_topic": getattr(camera, "topic", None),
                                "health_topic": getattr(camera, "health_topic", None),
                                "mode": getattr(camera, "mode", None),
                            },
                            "sequence": sequence,
                            "connection_id": frame.connection_id,
                            "received_at_unix": frame.received_at_unix,
                            "received_monotonic": frame.received_monotonic,
                            "before": before,
                            "after": after,
                            "image_size": list(frame.image.shape[1::-1]),
                        }
                    )
                    + "\n"
                )
                stream.flush()
                count += 1
                done.wait(max(0, frame_interval_s - (time.monotonic() - start)))
        if failures:
            raise RuntimeError("feedback observation failed: " + "; ".join(failures))
        result.update(status="observed", frame_count=count, final=robot.state())
    except BaseException as exc:
        result.update(status="observation_stopped", error=str(exc))
        raise
    finally:
        done.set()
        if worker is not None:
            worker.join(timeout=2)
            if worker.is_alive():
                result.update(status="observation_stopped", error="feedback worker did not stop")
            elif failures:
                result.update(status="observation_stopped", error="; ".join(failures))
        save()
    if result["status"] != "observed":
        raise RuntimeError(result["error"])
    return result
