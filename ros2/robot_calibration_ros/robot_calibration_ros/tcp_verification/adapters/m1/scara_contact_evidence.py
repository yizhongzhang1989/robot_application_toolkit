"""Link a SCARA contact to its own probe, spring frames, measured lift and release."""

import hashlib
import math

import cv2
import numpy as np
from dobot_control import model
from robot_calibration.experiments.contact_evidence import qualify_contact
from robot_runtime_common.tcp_catalog import digest

from .scara_board import APPROACH_M, MAX_OVERTRAVEL_M, PROBE_STEP_M, tip_position


def frame_digest(image):
    return hashlib.sha256(np.ascontiguousarray(image)).hexdigest()


def frame_name(number, index, label, sequence):
    return f"round-{number}-{index}-{label}-{sequence}.png"


def require(ok, reason):
    if not ok:
        raise ValueError("Contact evidence: " + reason)


class ContactTrace:
    """One instance per run: a frame or motion cannot be reused at a later point."""

    def __init__(self, folder, plan, spring):
        self.folder, self.plan, self.spring = folder, plan, spring
        self.sequence = self.frame_time = self.device_ms = -1
        self.connection = None
        self.images, self.motions = set(), set()
        self.floors = {
            s["index"]: s["positions"] for s in plan["steps"] if s["phase"] == "probe_limit"
        }

    def frames(self, event, label, motion, count, *, pressed):
        samples = event["samples"]
        require(
            event["label"] == label
            and event["motion_id"] == motion["motion_id"]
            and len(samples) == count,
            "wrong wrist phase, motion or frame count",
        )
        config = self.spring.config
        for sample in samples:
            seq, stamp = sample["sequence"], sample["time_unix"]
            connection = sample["connection_id"]
            if self.connection is None:
                self.connection = connection
            require(
                connection is not None
                and connection == self.connection
                and type(seq) is int
                and seq > self.sequence
                and math.isfinite(stamp)
                and max(self.frame_time, motion["time_unix"]) < stamp <= event["time_unix"],
                "repeated, stale or unrelated wrist frame",
            )
            self.sequence, self.frame_time = seq, stamp
            name = frame_name(event["round"], event["index"], label, seq)
            require(sample["image"] == name, "image belongs to another point or phase")
            path = self.folder / name
            require(path.is_file() and not path.is_symlink(), "missing raw wrist image")
            image = cv2.imread(str(path), cv2.IMREAD_COLOR)
            require(image is not None, "unreadable raw wrist image")
            fingerprint = frame_digest(image)
            require(
                fingerprint == sample["pixels_sha256"] and fingerprint not in self.images,
                "changed or repeated wrist pixels",
            )
            self.images.add(fingerprint)
            observed = self.spring.measure(image)
            saved = sample["spring"]
            require(
                not sample.get("error")
                and math.isclose(observed["compression_px"], saved["compression_px"], abs_tol=1e-4)
                and math.dist(observed["relative_translation_px"], saved["relative_translation_px"])
                <= 1e-4,
                "raw wrist image disagrees with saved measurement",
            )
            amount = observed["compression_px"]
            require(
                amount >= config["trigger_px"] if pressed else abs(amount) <= 1,
                "missing sustained compression or incomplete release",
            )
        return samples

    def motion(self, events, phase):
        require(
            [e["kind"] for e in events] == ["submitting", "admission", "terminal", "settled"]
            and all(e["phase"] == phase for e in events),
            "missing or reordered " + phase,
        )
        submit, admission, terminal, settled = events
        receipt, result = admission["receipt"], terminal["result"]
        task = result["motion"]
        mid = receipt["motion_id"]
        require(
            isinstance(mid, str)
            and mid
            and mid not in self.motions
            and receipt["server_instance"] == self.plan["server"]
            and receipt["status"] == "accepted"
            and mid
            == receipt["motion"]["id"]
            == result["motion_id"]
            == task["id"]
            == settled["motion_id"]
            and result["status"] == task["firmware_status"] == "succeeded"
            and task["interpolation"] == "MovL"
            and model.near(task["positions"], submit["target"])
            and model.near(settled["measured"], submit["target"])
            and type(settled["timestamp_ms"]) is int
            and settled["timestamp_ms"] > self.device_ms,
            "unconfirmed or reused " + phase + " motion",
        )
        self.motions.add(mid)
        self.device_ms = settled["timestamp_ms"]
        return settled

    def point(self, events, row, lift):
        number, index = row["round"], row["index"]
        require(
            index == lift["index"]
            and all(e["round"] == number and e["index"] == index for e in events),
            "mixed rounds or corners",
        )
        chain = [e for e in events if e["kind"] != "board"]
        # The two endpoint frames which actually ended descent must be immediately
        # followed by the held observation, then the lift transaction and free return.
        require(
            len(chain) >= 11
            and [e["kind"] for e in chain[-7:]]
            == ["witness", "witness", "submitting", "admission", "terminal", "settled", "witness"],
            "incomplete trigger/hold/lift/return chain",
        )
        probe = self.motion(chain[-11:-7], "probe")
        floor = self.floors[index]
        goal = chain[-11]["target"]
        offset = (goal[2] - floor[2]) / PROBE_STEP_M
        require(
            all(goal[j] == floor[j] for j in (0, 1, 3))
            and math.isclose(offset, round(offset), abs_tol=1e-7)
            and 0 <= round(offset) < round((APPROACH_M + MAX_OVERTRAVEL_M) / PROBE_STEP_M),
            "trigger does not belong to this corner's bounded descent",
        )
        trigger, held, returned = chain[-7], chain[-6], chain[-1]
        require(
            (trigger["phase"], held["phase"], returned["phase"]) == ("probe", "held", "lift"),
            "wrong observation phase",
        )
        require(
            [
                e["label"]
                for e in chain
                if e["kind"] == "witness" and e["label"] in ("held", "returned")
            ]
            == ["held", "returned"],
            "ambiguous contact witnesses",
        )
        evidence = self.frames(trigger, "probe", probe, 2, pressed=True)
        compressed = self.frames(held, "held", probe, 3, pressed=True)
        raised = self.motion(chain[-5:-1], "lift")
        require(
            held["time_unix"] <= chain[-5]["time_unix"]
            and chain[-5]["target"] == lift["positions"]
            and model.near(row["flange_at_trigger"], probe["measured"])
            and model.near(row["flange_after_lift"], raised["measured"])
            and row["flange_after_lift"][2] > row["flange_at_trigger"][2],
            "lift not linked to this probe and reviewed height",
        )
        tool = self.plan["tool"]["definition"]["position"]
        require(
            row["nominal_m"] == self.plan["board"]["reference"]["xyz"][index]
            and row["uncompressed_tcp_m"] == tip_position(row["flange_at_trigger"], tool)
            and row["returned_tcp_m"] == tip_position(row["flange_after_lift"], tool),
            "contact or return position changed",
        )
        released = self.frames(returned, "returned", raised, 3, pressed=False)
        outcome = dict(
            held=compressed,
            returned=released,
            visual_stop=all(
                s["spring"]["compression_px"] >= self.spring.config["trigger_px"] for s in evidence
            ),
        )
        verdict = qualify_contact(outcome, self.spring.config)
        require(verdict["qualified"] and verdict == row["contact"], "contact verdict mismatch")
        return dict(
            probe_motion_id=probe["motion_id"],
            lift_motion_id=raised["motion_id"],
            sequences=[s["sequence"] for s in evidence + compressed + released],
            events_sha256=digest(chain[-11:]),
        )

    def replay(self, events, rows):
        """Verify each recorded point in order, without accepting an isolated summary."""
        by_point = {}
        previous = None
        for e in events:
            key = (e["round"], e["index"])
            if e.get("index") is not None:
                require(key == previous or key not in by_point, "interleaved point evidence")
                by_point.setdefault(key, []).append(e)
            previous = key
        lifts = [s for s in self.plan["steps"] if s["phase"] == "lift"]
        expected = [
            (n, step["index"])
            for n in range(1, self.plan.get("rounds", self.plan.get("contact_rounds", 1)) + 1)
            for step in lifts
        ]
        require(
            expected
            and list(by_point) == expected
            and [(r["round"], r["index"]) for r in rows] == expected,
            "missing, extra or out-of-order point",
        )
        for i, (key, row) in enumerate(zip(expected, rows, strict=True)):
            require(
                self.point(by_point[key], row, lifts[i % len(lifts)]) == row["evidence"],
                "point evidence changed",
            )
