"""Bound native preview work in a separate process, independent of board type."""

import inspect
import json
import os
import subprocess
import sys
import tempfile
import threading
from pathlib import Path

_RENDER_SLOT = threading.BoundedSemaphore(1)


def render(toolkit, config):
    if not _RENDER_SLOT.acquire(timeout=0.25):
        raise ValueError("标定板预览正在生成，请稍后重试")
    try:
        with tempfile.TemporaryDirectory(prefix="pattern-preview-") as directory:
            env = dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1")
            try:
                process = subprocess.run(
                    [sys.executable, "-m", __name__, directory],
                    input=json.dumps(
                        dict(toolkit=str(Path(toolkit).resolve()), config=config), allow_nan=False
                    ),
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.PIPE,
                    text=True,
                    env=env,
                    timeout=6,
                )
            except subprocess.TimeoutExpired as exc:
                raise ValueError("标定板预览超过 6 秒资源期限") from exc
            output = Path(directory)
            result = output / "result.json"
            if process.returncode or not result.is_file():
                raise ValueError("工具库预览进程失败或超过内存/CPU 资源限制")
            data = json.loads(result.read_text())
            if "error" in data:
                raise ValueError(data["error"])
            return data["pattern"], (output / "preview.png").read_bytes()
    finally:
        _RENDER_SLOT.release()


def main():
    import resource

    import cv2
    import numpy as np

    from .camera import CameraCalibration, _toolkit

    data = json.load(sys.stdin)
    output = Path(sys.argv[1])
    try:
        # Load numerical libraries before limiting additional renderer allocations.
        _toolkit(data["toolkit"])
        memory = int(Path("/proc/self/statm").read_text().split()[0]) * os.sysconf("SC_PAGE_SIZE")
        resource.setrlimit(resource.RLIMIT_AS, (memory + 256 * 1024**2,) * 2)
        resource.setrlimit(resource.RLIMIT_CPU, (4, 4))
        resource.setrlimit(resource.RLIMIT_FSIZE, (24 * 1024**2,) * 2)
        model = CameraCalibration.validated_pattern(data["toolkit"], data["config"])
        generate = model.pattern.generate_pattern_image
        signature = inspect.signature(generate).parameters
        options = {
            k: v for k, v in dict(pixel_per_square=48, border_pixels=12).items() if k in signature
        }
        image = generate(**options)
        if (
            not isinstance(image, np.ndarray)
            or image.dtype != np.uint8
            or image.ndim not in (2, 3)
            or not image.size
            or (image.ndim == 3 and image.shape[2] not in (1, 3, 4))
            or max(image.shape[:2]) > 2400
            or image.shape[0] * image.shape[1] > 2400**2
        ):
            raise ValueError("工具库预览必须是有效的 uint8 图像，尺寸不得超过 2400×2400")
        ok, encoded = cv2.imencode(".png", image)
        if not ok:
            raise ValueError("工具库预览 PNG 编码失败")
        (output / "preview.png").write_bytes(encoded.tobytes())
        result = dict(pattern=model.pattern_config)
    except Exception as exc:
        result = dict(error=f"标定板预览失败：{str(exc) or type(exc).__name__}")
    (output / "result.json").write_text(json.dumps(result, allow_nan=False))


if __name__ == "__main__":
    main()
