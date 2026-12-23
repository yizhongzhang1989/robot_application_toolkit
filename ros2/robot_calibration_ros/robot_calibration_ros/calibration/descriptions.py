"""Live, display-only URDFs. Never feed ROS display XML to planning or calibration."""

import hashlib
import mimetypes
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from functools import partial
from pathlib import Path
from urllib.parse import unquote, urlsplit

from robot_calibration.capture import safe_child


def _resource(uri, asset, package):
    """Resolve only visual files within a declared model or installed ROS package."""
    parsed = urlsplit(uri)
    name = unquote(parsed.path)
    root = asset.get("model")
    if parsed.scheme == "package":
        if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", parsed.netloc):
            raise ValueError("invalid mesh package")
        name = name.lstrip("/")
        if parsed.netloc != package or not root or not safe_child(root, name).is_file():
            from ament_index_python.packages import get_package_share_directory

            root = Path(get_package_share_directory(parsed.netloc))
    elif parsed.scheme not in ("", "file") or parsed.netloc:
        raise ValueError("unsupported visual URI")
    if not root or not name:
        raise ValueError("missing visual resource root")
    file = safe_child(root, name)
    if file.suffix.lower() not in {".stl", ".dae", ".png", ".jpg", ".jpeg"} or not file.is_file():
        raise ValueError("unsupported or missing visual resource")
    return file


def visual_description(xml, asset, package):
    """Keep only the display tree; ros2_control may contain private deployment settings."""
    if len(xml) > 4_000_000 or "<!DOCTYPE" in xml:
        raise ValueError("invalid URDF")
    root = ET.fromstring(xml)
    if root.tag != "robot" or root.find("link") is None:
        raise ValueError("expected a URDF robot")
    root[:] = [n for n in root if n.tag in ("link", "joint", "material")]
    for link in root.findall("link"):
        link[:] = link.findall("visual")
    files = {}
    for element in [*root.iter("mesh"), *root.iter("texture")]:
        file = _resource(element.get("filename", ""), asset, package)
        name = f"resource-{len(files)}{file.suffix.lower()}"
        files[name] = file
        element.set("filename", name)
    return ET.tostring(root), files


@dataclass(frozen=True)
class _Revision:
    digest: str
    xml: bytes
    files: dict


@dataclass
class _Model:
    instance: str
    topic: str
    publisher: tuple
    subscription: object = None
    revision: _Revision | None = None
    error: str = ""


class RobotDescriptions:
    """Maintain one transient-local subscription per online robot, on the node executor."""

    def __init__(self, node, catalog, resolve_asset):
        self.node, self.catalog, self.resolve_asset = node, catalog, resolve_asset
        self.models = {}
        self.timer = node.create_timer(0.5, self.sync)

    def sync(self):
        from rclpy.qos import QoSProfile
        from std_msgs.msg import String

        catalog = self.catalog()
        for key in list(self.models):
            if catalog.get(key, {}).get("kind") != "robot":
                self.remove(key)
        for key, device in catalog.items():
            if device["kind"] != "robot":
                continue
            topics = device["topics"]
            namespace = topics["state"]["name"].rsplit("/", 1)[0]
            topic = topics.get("robot_description", {}).get(
                "name", namespace + "/robot_description"
            )
            publishers = self.node.get_publishers_info_by_topic(topic)
            identity = tuple(tuple(p.endpoint_gid) for p in publishers)
            old = self.models.get(key)
            if old and (old.instance, old.topic, old.publisher) == (
                device["instance_id"],
                topic,
                identity,
            ):
                continue
            if not publishers and (not old or old.instance != device["instance_id"]):
                self.remove(key)
                continue  # Legacy controller: use the packaged model until a publisher appears.
            self.remove(key)
            model = _Model(device["instance_id"], topic, identity)
            self.models[key] = model
            if len(publishers) != 1 or publishers[0].topic_type != "std_msgs/msg/String":
                model.error = "模型发布者冲突或类型不符" if publishers else "模型发布者已离线"
                continue
            offered = publishers[0].qos_profile
            qos = QoSProfile(
                depth=1, durability=offered.durability, reliability=offered.reliability
            )
            model.subscription = self.node.create_subscription(
                String, topic, partial(self.receive, device, model), qos
            )

    def receive(self, device, model, msg):
        xml = msg.data
        revision = hashlib.sha256((model.instance + "\0" + xml).encode()).hexdigest()
        if model.revision and revision == model.revision.digest:
            return
        try:
            asset = self.resolve_asset(device) if self.resolve_asset else None
            package = device.get("presentation", {}).get("package")
            body, files = visual_description(xml, asset or {}, package)
        except (ValueError, ET.ParseError, OSError, LookupError, RuntimeError, ImportError):
            model.revision = None
            model.error = "ROS 模型无效或缺少网格资源"
            return
        model.error = ""
        model.revision = _Revision(revision, body, files)

    def snapshot(self, key, instance):
        model = self.models.get(key)
        if not model or model.instance != instance:
            return None
        revision = model.revision
        return dict(
            model_source=model.topic,
            model_url=f"/calibration-assets/descriptions/{key}/{revision.digest}/model.urdf"
            if revision
            else None,
            model_error=model.error or (None if revision else "等待 ROS 模型"),
        )

    def get(self, path):
        key, revision, name = path.removeprefix("/calibration-assets/descriptions/").split("/", 2)
        model = self.models.get(key)
        current = model.revision if model else None
        if not current or current.digest != revision:
            raise ValueError("model revision expired")
        if name == "model.urdf":
            return 200, current.xml, "application/xml"
        file = current.files.get(name)
        if file is None:
            raise ValueError("unknown model resource")
        return 200, file.read_bytes(), mimetypes.guess_type(name)[0] or "application/octet-stream"

    def remove(self, key):
        model = self.models.pop(key, None)
        if model and model.subscription:
            self.node.destroy_subscription(model.subscription)

    def close(self):
        self.node.destroy_timer(self.timer)
        for key in list(self.models):
            self.remove(key)
