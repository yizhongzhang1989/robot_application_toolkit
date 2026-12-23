"""Board-free scan sessions using shared device, teaching and stop semantics."""

import copy
import hashlib
import json
import mimetypes
import time
import uuid
from importlib.resources import files
from pathlib import Path
from urllib.parse import unquote

from industry_cv.reconstruction.client import ComputeClient, package_dataset, training_settings
from robot_application_toolkit.console_control import fresh_state
from robot_application_toolkit.tool_geometry import pose_matrix
from robot_calibration.capture import CaptureSessions, atomic_json, safe_child
from robot_calibration.scan_sessions import ScanSessions

from ..acquisition import stationary_frames
from ..calibration.console import CalibrationConsole


class ReconstructionConsole(CalibrationConsole):
    detection_enabled = False
    observation_topic = "reconstruction/observation"

    def __init__(self, *, compute_url, calibration_data_dir="", viewer_assets="", **kwargs):
        super().__init__(toolkit_root=None, **kwargs)
        self.compute = ComputeClient(compute_url, timeout_s=10)
        self.calibration_store = (
            CaptureSessions(calibration_data_dir, self.mode) if calibration_data_dir else None
        )
        self.viewer_assets = Path(viewer_assets).resolve() if viewer_assets else None
        self.training = {}

    def _prepare(self):
        with self.lock:
            if self.store is None:
                self.store = ScanSessions(self.data_dir, self.mode)

    def select(self, identity):
        from industry_cv_ros.image_source import RosImageSource

        self._idle()
        if self.record_thread and self.record_thread.is_alive():
            raise RuntimeError("finish recording before selecting a session")
        if any(c.snapshot()["active"] for c in self.controls.values()):
            raise RuntimeError("release teaching control before switching scan sessions")
        value = self.store.read(identity)
        camera = self.catalog().get(value["camera_id"])
        if not camera or camera["kind"] != "camera" or "health" not in camera["topics"]:
            raise ValueError("select an online camera with a health topic")
        source = RosImageSource(
            camera["topics"]["image"]["name"], camera["topics"]["health"]["name"], mode=self.mode
        ).start()
        with self.lock:
            previous = self.source
            self.source, self.active_session = source, identity
            self.active_camera_id = value["camera_id"]
            self.camera_identity = (camera["instance_id"], camera["topics"])
            self.image = self.preview = None
            self.teaching_load(identity)
            self.teaching_plan = None
        if previous:
            previous.close()
        return value

    def _teaching_source(self, identity, payload):
        store = self._source_store(payload)
        return store.read(identity), (store.directory(identity) / "teaching.json").read_bytes()

    def _source_store(self, payload):
        kind = payload.get("source_kind", "scan")
        if kind == "scan":
            return self.store
        if kind == "calibration" and self.calibration_store:
            return self.calibration_store
        raise ValueError("trajectory source must be scan or the configured calibration store")

    def _teaching_target(self, value):
        return self.store.create(
            **{
                k: value[k]
                for k in ("robot_id", "camera_id", "frames", "intrinsics", "calibration")
            },
            name=value["name"][:105] + " · 自动扫描",
        )

    def _validate_teaching_solve(self, points):
        if len(points) < 8:
            raise ValueError("reconstruction requires at least 8 distinct views")

    def _capture(self, identity, split, source=None):
        value = self.store.read(identity)
        client = self._robot(value["robot_id"])
        reader = self.source

        def check_camera():
            camera = self.catalog().get(value["camera_id"])
            if not camera or (camera["instance_id"], camera["topics"]) != self.camera_identity:
                raise RuntimeError(
                    "camera instance or source changed; reopen the session explicitly"
                )
            if reader is not self.source or identity != self.active_session:
                raise RuntimeError("capture session changed during acquisition")

        frame, before, after, _, _ = stationary_frames(
            reader,
            client=client,
            mode=self.mode,
            cancel=self.cancel,
            check_camera=check_camera,
            owner=self.controls[value["robot_id"]].owner,
        )
        return self.store.append(
            identity, frame=frame, before=before, after=after, split=split, source=source
        )

    def _compute_record(self, identity):
        path = self.store.directory(identity) / "compute.json"
        return json.loads(path.read_text()) if path.is_file() else None

    def _watch_compute(self, identity, record):
        client = ComputeClient(record["server_url"], timeout_s=10)
        path = self.store.directory(identity) / "compute.json"
        cancelling = False
        while True:
            if self.cancel.is_set() or self.closed.is_set():
                if not cancelling:
                    # The known persistent job identity is cancelled once, never resubmitted.
                    client.cancel(record["job_id"])
                    cancelling = True
            remote = client.job(record["job_id"])
            record.update(status=remote["status"], remote=remote, checked_unix=time.time())
            atomic_json(path, record)
            self.job.update(
                phase="compute", compute_id=record["job_id"], compute_phase=remote.get("progress")
            )
            if remote["status"] not in {"receiving", "queued", "running", "cancelling"}:
                if remote["status"] != "succeeded":
                    raise RuntimeError("reconstruction task ended: " + remote["status"])
                result = remote["result"]
                destination = self.store.directory(identity) / (record["job_id"] + ".ply")
                if not destination.exists():
                    data = client.artifact(record["job_id"], result["artifact"])
                    if hashlib.sha256(data).hexdigest() != result["sha256"]:
                        raise ValueError("downloaded Gaussian artifact checksum mismatch")
                    temporary = destination.with_suffix(".partial")
                    temporary.write_bytes(data)
                    temporary.replace(destination)
                if hashlib.sha256(destination.read_bytes()).hexdigest() != result["sha256"]:
                    raise ValueError("local Gaussian artifact checksum mismatch")
                if self.viewer_assets and result.get("viewer"):
                    from industry_cv import export_gaussian_viewer

                    viewer = self.store.directory(identity) / (record["job_id"] + "_viewer")
                    if not viewer.exists():
                        temporary_viewer = viewer.with_name(viewer.name + "_" + uuid.uuid4().hex)
                        export_gaussian_viewer(
                            destination,
                            temporary_viewer,
                            assets=self.viewer_assets,
                            **result["viewer"],
                        )
                        temporary_viewer.rename(viewer)
                    record["viewer_url"] = (
                        f"/reconstruction-artifacts/{identity}/{viewer.name}/index.html"
                    )
                record["model_url"] = f"/reconstruction-artifacts/{identity}/{destination.name}"
                atomic_json(path, record)
                return record
            self.cancel.wait(0.5) if not cancelling else time.sleep(0.2)

    def _solve_job(self, identity):
        value = self.store.read(identity)
        if len(value["samples"]) < 8:
            raise ValueError("capture at least 8 distinct scan observations before reconstruction")
        previous = self._compute_record(identity)
        if previous and previous["status"] not in {
            "succeeded",
            "failed",
            "cancelled",
            "rejected",
            "interrupted",
        }:
            raise ValueError("reconcile the existing compute job before starting another")
        request = uuid.uuid4().hex
        directory = self.store.directory(identity)
        archive = directory / ("dataset_" + request + ".zip")
        package_dataset(
            [directory / s["image"] for s in value["samples"]],
            archive,
            provenance=value,
            intrinsics=value["intrinsics"],
            training=copy.deepcopy(self.training),
        )
        record = dict(
            schema_version=1,
            server_url=self.compute.base_url,
            request_id=request,
            job_id="job_" + request,
            status="submitting",
            archive=archive.name,
            archive_sha256=hashlib.sha256(archive.read_bytes()).hexdigest(),
            session_id=identity,
            submitted_unix=time.time(),
        )
        atomic_json(directory / "compute.json", record)
        self.store.event(identity, "compute_submission", record)
        # A failed response leaves the identity on disk for explicit reconciliation.
        remote = self.compute.submit(archive, request_id=request)
        if remote["id"] != record["job_id"]:
            raise ValueError("compute service returned a different request identity")
        return self._watch_compute(identity, record)

    def state(self, *, details=True):
        result = super().state(details=False)
        result["compute_url"] = self.compute.base_url
        if not details:
            return result
        identity = self.active_session
        selected = self.store.read(identity) if identity else None
        sources = []
        for kind, store in (("scan", self.store), ("calibration", self.calibration_store)):
            if store:
                sources.extend({**s, "source_kind": kind} for s in store.list())
        edges = []
        for r in result["robots"]:
            if r["state"] and r["state"].get("tcp_pose"):
                edges.append(
                    dict(
                        parent=f"robot/{r['id']}/base",
                        child=f"robot/{r['id']}/tcp",
                        matrix=pose_matrix(r["state"]["tcp_pose"]).tolist(),
                        source="measured ROS feedback",
                    )
                )
        result.update(
            selected=selected,
            sessions=self.store.list(),
            sources=sources,
            teaching=self.teaching_summary(),
            compute=self._compute_record(identity) if identity else None,
            scene=dict(
                root=f"robot/{selected['robot_id']}/base" if selected else None,
                edges=edges,
                cameras=[],
                boards=[],
            ),
        )
        if identity != self.active_session:
            raise RuntimeError("selected session changed while reading; refresh state")
        return result

    def _post(self, action, payload):
        if action == "create":
            self._idle()
            if self.record_thread and self.record_thread.is_alive():
                raise RuntimeError("finish recording before creating another session")
            state = fresh_state(self._robot(payload["robot_id"]), self.mode, require_healthy=False)
            camera = self.catalog().get(payload["camera_id"])
            if not camera or camera["kind"] != "camera":
                raise ValueError("select an online camera")
            value = self.store.create(
                robot_id=payload["robot_id"],
                camera_id=payload["camera_id"],
                frames=state["frames"],
                name=payload.get("name", ""),
            )
            return self.select(value["id"])
        if action in {"reconstruct", "refresh_compute"}:
            if payload.get("session_id") != self.active_session:
                raise ValueError("selected scan session changed")
            identity = self.active_session
            if action == "refresh_compute":
                record = self._compute_record(identity)
                if not record:
                    raise ValueError("no compute request exists for this session")
                return self._submit("reconstruction", lambda: self._watch_compute(identity, record))
            self.training = training_settings(payload.get("training"))
            return self._submit("reconstruction", lambda: self._solve_job(identity))
        if action == "import_dataset":
            self._idle()
            if payload.get("session_id") != self.active_session:
                raise ValueError("selected scan session changed")
            value = self.store.read(self.active_session)
            if value["samples"]:
                raise ValueError("import into an empty scan session")
            store = self._source_store(payload)
            source = store.read(payload["source_session"])
            if any(source[k] != value[k] for k in ("robot_id", "camera_id", "frames")):
                raise ValueError("imported dataset robot, camera and frames must match")
            imported = []
            for sample in source["samples"]:
                raw = safe_child(store.directory(source["id"]), sample["image"]).read_bytes()
                if hashlib.sha256(raw).hexdigest() != sample["image_sha256"]:
                    raise ValueError("source image hash mismatch")
                entry = copy.deepcopy(sample)
                entry["source"] = dict(
                    source_kind=payload.get("source_kind", "scan"),
                    session=source["id"],
                    sample=sample["id"],
                    imported=True,
                )
                destination = safe_child(self.store.directory(value["id"]), sample["image"])
                destination.write_bytes(raw)
                imported.append(entry)
            value.update(samples=imported, sample_count=len(imported))
            if source.get("solutions"):
                latest = source["solutions"][-1]
                solution = json.loads(
                    (store.directory(source["id"]) / latest["id"] / "workflow.json").read_text()
                )
                intrinsic = solution["intrinsics"]
                k = intrinsic["camera_matrix"]
                d = list(intrinsic["distortion_coefficients"])
                while len(d) == 1 and isinstance(d[0], list):
                    d = d[0]
                if len(d) <= 8:
                    value["intrinsics"] = dict(
                        model="FULL_OPENCV",
                        params=[
                            k[0][0],
                            k[1][1],
                            k[0][2] + 0.5,
                            k[1][2] + 0.5,
                            *(d + [0.0] * (8 - len(d))),
                        ],
                    )
                    value["calibration"] = dict(
                        session=source["id"],
                        solution=latest["id"],
                        accepted=solution["accepted"],
                        **(
                            {
                                "scara": solution["scara"],
                                "cam2end_matrix": solution["handeye"]["cam2end_matrix"],
                            }
                            if solution.get("mode") == "scara_eye_in_hand"
                            else {}
                        ),
                        image_size=imported[0]["image_size"] if imported else None,
                    )
            atomic_json(self.store.directory(value["id"]) / "session.json", value)
            self.store.event(
                value["id"], "dataset_imported", dict(source=source["id"], images=len(imported))
            )
            return dict(session=value["id"], imported=len(imported))
        if action == "run_teaching":
            self.training = training_settings(payload.get("training"))
        if action in {"solve", "preview_replay", "replay", "spacemouse"}:
            raise ValueError("unsupported reconstruction operation")
        return super()._post(action, payload)

    def post(self, path, payload):
        if not path.startswith("/api/reconstruction/"):
            raise ValueError("unknown reconstruction endpoint")
        return super().post(path.replace("/api/reconstruction/", "/api/calibration/", 1), payload)

    def get(self, path):
        self._start()
        if path == "/reconstruction":
            return (
                200,
                files("robot_calibration_ros")
                .joinpath("profiles/reconstruction/dashboard.html")
                .read_bytes(),
                "text/html; charset=utf-8",
            )
        if path.startswith("/reconstruction-assets/"):
            name = path.removeprefix("/reconstruction-assets/")
            if name not in {"dashboard.js", "dashboard.css"}:
                raise ValueError("unknown reconstruction asset")
            return (
                200,
                files("robot_calibration_ros")
                .joinpath("profiles/reconstruction/" + name)
                .read_bytes(),
                mimetypes.guess_type(name)[0],
            )
        if path.startswith("/reconstruction-artifacts/"):
            identity, name = unquote(path.removeprefix("/reconstruction-artifacts/")).split("/", 1)
            file = safe_child(self.store.directory(identity), name)
            if file.suffix not in {".ply", ".png", ".jpg", ".js", ".json", ".html"}:
                raise ValueError("unsupported scan artifact")
            return (
                200,
                file.read_bytes(),
                mimetypes.guess_type(file.name)[0] or "application/octet-stream",
            )
        if path.startswith("/api/reconstruction/"):
            return super().get(path.replace("/api/reconstruction/", "/api/calibration/", 1))
        if path.startswith("/calibration-assets/"):
            # Shared robot model/teaching renderer; no running calibration node is used.
            return super().get(path)
        return None
