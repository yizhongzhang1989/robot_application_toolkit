"""Read-only controller model and viewer resources shared by calibration dashboards."""

import importlib.util
import mimetypes
from pathlib import Path
from urllib.parse import unquote

from robot_calibration.capture import safe_child


def viewer_asset(path, assets, information):
    if path.startswith("/calibration-assets/vendor/"):
        asset = next((a for a in assets.values() if a["vendor"].is_dir()), None)
        # M1 Pro ships meshes but no JS bundle. Reuse an installed controller
        # viewer without adding another copy to the vision package.
        if asset is None:
            for package in ("piper_control", "nero_control"):
                spec = importlib.util.find_spec(package)
                if spec and spec.origin:
                    vendor = Path(spec.origin).resolve().parent / "web/vendor"
                    if (vendor / "URDFLoader.js").is_file():
                        asset = {"vendor": vendor}
                        break
        if asset is None:
            raise RuntimeError("declare a local controller viewer asset package")
        file = safe_child(
            asset["vendor"], unquote(path.removeprefix("/calibration-assets/vendor/"))
        )
    elif path.startswith("/calibration-assets/robot/"):
        key, name = unquote(path.removeprefix("/calibration-assets/robot/")).split("/", 1)
        asset = assets.get(key)
        if asset is None:
            model_name = information.get(key, {}).get("name")
            asset = next(
                (
                    a
                    for known, a in assets.items()
                    if model_name and information.get(known, {}).get("name") == model_name
                ),
                None,
            )
            if asset is None:
                raise ValueError("unknown robot model")
        if name == "model.urdf":
            info = information.get(key, {})
            declared = asset.get("model_file")
            if declared is not None and (
                not isinstance(declared, str)
                or not declared.endswith(".urdf")
                or Path(declared).is_absolute()
            ):
                raise ValueError("model_file must be a relative URDF path")
            candidate = safe_child(
                asset["model"], declared or str(info.get("end_effector", "")) + ".urdf"
            )
            if declared or candidate.is_file():
                file = candidate
            elif (asset["model"] / "model.urdf").is_file():
                file = asset["model"] / "model.urdf"
            else:
                urdfs = list(asset["model"].glob("*.urdf"))
                if len(urdfs) != 1:
                    raise ValueError("controller model selection is unavailable")
                file = urdfs[0]
            if info.get("model_calibration"):
                from robot_application_toolkit.model_calibration import corrected_description

                return (
                    200,
                    corrected_description(file, info["model_calibration"]),
                    "application/xml",
                )
        else:
            file = safe_child(asset["model"], name)

    else:
        return None
    if not file.is_file() or file.suffix.lower() not in {
        ".js",
        ".stl",
        ".urdf",
        ".dae",
        ".png",
        ".jpg",
        ".json",
        ".css",
        ".txt",
        ".html",
    }:
        raise ValueError("unknown artifact")
    return 200, file.read_bytes(), mimetypes.guess_type(file.name)[0] or "application/octet-stream"
