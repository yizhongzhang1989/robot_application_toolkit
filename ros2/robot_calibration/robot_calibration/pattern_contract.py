"""Generic checks around the toolkit's public schema and detector contracts."""

import copy
import hashlib
import json
import math

import numpy as np


def validated_config(config, definitions):
    if not isinstance(config, dict) or config.get("pattern_id") not in definitions:
        raise ValueError("标定板类型未在当前工具库注册")
    if not isinstance(config.get("parameters"), dict):
        raise ValueError("标定板 parameters 必须为 JSON 对象")
    result = copy.deepcopy(config)
    params = result["parameters"]
    for field in definitions[config["pattern_id"]]["parameters"]:
        name, kind = field["name"], field["type"]
        if name not in params:
            if "default" in field:
                # Native from_json owns defaults and legacy aliases. Injecting a
                # canonical default here can conflict with a supplied old alias.
                continue
            elif field.get("required", True):
                raise ValueError(f"标定板缺少参数：{name}")
            else:
                continue
        value = params[name]
        if kind in ("integer", "float"):
            if (
                type(value) not in (int, float)
                or not math.isfinite(value)
                or (kind == "integer" and type(value) is not int)
            ):
                raise ValueError(f"Invalid {name}: 需要有限的 {kind} 值")
            if not field.get("min", -math.inf) <= value <= field.get("max", math.inf):
                raise ValueError(f"Invalid {name}: 超出工具库声明的参数范围")
        if kind == "boolean" and type(value) is not bool:
            raise ValueError(f"Invalid {name}: 需要布尔值")
        if kind == "string" and not isinstance(value, str):
            raise ValueError(f"Invalid {name}: 需要字符串")
        if field.get("options") and value not in [v["value"] for v in field["options"]]:
            raise ValueError(f"Invalid {name}: 不在工具库声明的选项中")
    json.dumps(result, allow_nan=False)
    return result


def core_digest(root):
    digest = hashlib.sha256()
    for path in sorted((root / "core").rglob("*.py")):
        digest.update(path.relative_to(root).as_posix().encode() + b"\0")
        digest.update(path.read_bytes())
    return digest.hexdigest()


def toolkit_source(root, pattern_id, definitions):
    """Bind code and current schema without storing a machine-specific path."""
    schema = json.dumps(definitions[pattern_id], sort_keys=True, allow_nan=False).encode()
    return dict(
        provider="camera_calibration_toolkit",
        pattern_id=pattern_id,
        core_sha256=core_digest(root),
        schema_sha256=hashlib.sha256(schema).hexdigest(),
    )


def planar_points(pattern):
    if pattern.is_planar is not True:
        raise ValueError("TCP 特征点验证需要平面标定板：工具库声明此板不是平面板")
    points = np.asarray(pattern.generate_object_points(), dtype=float).reshape(-1, 3)
    if len(points) < 4 or len(points) > 4096 or not np.isfinite(points).all():
        raise ValueError("板面几何需要 4–4096 个有限坐标点")
    # This task's plane fit and coverage calculation use the native board XY plane.
    if (
        np.ptp(points[:, 2]) > 1e-8
        or np.linalg.matrix_rank(points[:, :2] - points[:, :2].mean(0)) != 2
    ):
        raise ValueError("标定板几何不构成原生 XY 平面内的二维点集")
    from scipy.spatial import cKDTree

    if cKDTree(points).query_pairs(1e-8):
        raise ValueError("标定板包含重复物理坐标，无法唯一关联特征")
    return points


def native_identity(pattern, ids, objects, *, allow_ordered=False):
    """Preserve detector IDs, including multiple points belonging to one native ID.

    The native API returns IDs for sparse patterns, or None for a complete ordered
    pattern. An ordered observation has local point keys, never fabricated IDs or
    a claim of persistent physical identity.
    """
    if ids is None:
        if not allow_ordered:
            raise ValueError("工具库检测未提供原生特征编号；有序点或几何唯一不能确认跨帧物理身份")
        complete = np.asarray(pattern.generate_object_points(), dtype=float).reshape(-1, 3)
        if objects.shape != complete.shape or not np.array_equal(objects, complete):
            raise ValueError("原生有序检测必须提供完整板的图像点与物理点对应关系")
        return dict(
            source="camera_calibration_toolkit.detect_corners",
            kind="native_order",
            ids=None,
            point_keys=[[i, 0] for i in range(len(complete))],
            persistent_identity=False,
            independent_physical_verification=False,
        )
    ids = np.asarray(ids)
    if ids.dtype.kind not in "iu" or not ids.size or (ids < 0).any():
        raise ValueError("工具库原生特征编号必须是非负整数")
    ids = ids.reshape(-1)
    if len(set(ids.tolist())) != len(ids):
        raise ValueError("检测结果包含重复原生编号，无法消除特征身份歧义")
    groups, keys = [], []
    for identity in ids:
        group = np.asarray(
            pattern.generate_object_points(np.array([[identity]], dtype=ids.dtype)), dtype=float
        ).reshape(-1, 3)
        if not len(group) or not np.isfinite(group).all():
            raise ValueError("原生特征编号没有对应的有限物理坐标")
        groups.extend(group)
        keys.extend([[int(identity), slot] for slot in range(len(group))])
    if np.shape(groups) != objects.shape or not np.allclose(groups, objects, rtol=0, atol=1e-8):
        raise ValueError("工具库原生编号的逐项几何与检测点顺序不一致")
    return dict(
        source="camera_calibration_toolkit.detect_corners",
        kind="native_ids",
        ids=ids.tolist(),
        point_keys=keys,
        independent_physical_verification=False,
    )
