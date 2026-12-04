"""Bounded JSON wire values; never execute pickle or import arbitrary classes."""

import base64
import json
import math

MAX_BYTES = 4 * 1024 * 1024
MAX_DEPTH = 32


def encode(value, depth=0):
    if depth > MAX_DEPTH:
        raise ValueError("Value nesting exceeds limit")
    if value is None or type(value) in (str, bool, int):
        return value
    if type(value) is float:
        if not math.isfinite(value):
            raise ValueError("Non-finite values cannot be stored")
        return value
    if isinstance(value, bytes):
        return {"$type": "bytes", "data": base64.b64encode(value).decode("ascii")}
    if isinstance(value, dict):
        if any(not isinstance(key, str) for key in value):
            raise ValueError("Dictionary keys must be strings")
        # Wrap every dict so user data cannot impersonate a codec tag.
        return {"$type": "dict", "data": {k: encode(v, depth + 1) for k, v in value.items()}}
    if isinstance(value, (tuple, set, list)):
        return {"$type": type(value).__name__, "data": [encode(v, depth + 1) for v in value]}
    if type(value).__module__.startswith("numpy"):
        import numpy as np

        if isinstance(value, np.generic):
            return encode(value.item(), depth + 1)
        if (
            isinstance(value, np.ndarray)
            and value.dtype.kind in "biuf"
            and value.nbytes <= MAX_BYTES
        ):
            if not np.isfinite(value).all():
                raise ValueError("Array contains non-finite values")
            return {
                "$type": "ndarray",
                "dtype": value.dtype.str,
                "shape": list(value.shape),
                "data": base64.b64encode(value.tobytes()).decode("ascii"),
            }
    raise ValueError("Unsupported value type; use an explicit JSON representation")


def decode(value, depth=0):
    if depth > MAX_DEPTH:
        raise ValueError("Value nesting exceeds limit")
    if not isinstance(value, dict):
        if value is None or type(value) in (str, bool, int):
            return value
        if type(value) is float and math.isfinite(value):
            return value
        raise ValueError("Invalid wire scalar")
    kind, data = value.get("$type"), value.get("data")
    if kind == "dict" and isinstance(data, dict):
        return {k: decode(v, depth + 1) for k, v in data.items()}
    if kind in ("list", "tuple", "set") and isinstance(data, list):
        return {"list": list, "tuple": tuple, "set": set}[kind](decode(v, depth + 1) for v in data)
    if kind in ("bytes", "ndarray") and isinstance(data, str):
        raw = base64.b64decode(data, validate=True)
        if len(raw) > MAX_BYTES:
            raise ValueError("Value exceeds size limit")
        if kind == "bytes":
            return raw
        import numpy as np

        dtype = np.dtype(value["dtype"])
        shape = value["shape"]
        if dtype.kind not in "biuf" or not isinstance(shape, list) or len(shape) > MAX_DEPTH:
            raise ValueError("Unsupported ndarray type or dimensions")
        if any(type(n) is not int or n < 0 for n in shape):
            raise ValueError("Invalid ndarray dimensions")
        if math.prod(shape) * dtype.itemsize != len(raw):
            raise ValueError("Invalid ndarray payload length")
        result = np.frombuffer(raw, dtype=dtype).reshape(shape).copy()
        if not np.isfinite(result).all():
            raise ValueError("Array contains non-finite values")
        return result
    raise ValueError("Unknown wire type")


def dumps(value):
    text = json.dumps(value, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
    if len(text.encode("utf-8")) > MAX_BYTES:
        raise ValueError("Value exceeds size limit")
    return text


def loads(text):
    if len(text) > MAX_BYTES:
        raise ValueError("Value exceeds size limit")
    return json.loads(
        text, parse_constant=lambda _: (_ for _ in ()).throw(ValueError("Non-finite JSON"))
    )
