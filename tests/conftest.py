import sys
from pathlib import Path

import pytest

# Also supports Ubuntu 22.04's pytest 6, which has no pythonpath config option.
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2/robot_application_toolkit"))


@pytest.fixture
def dynamic_toolkit(tmp_path):
    """An isolated registry: original files are read-only links, never edited."""
    import json

    source = Path(__file__).resolve().parents[1] / "third_party/camera_calibration_toolkit"
    root = tmp_path / "toolkit"
    for file in (source / "core").rglob("*.py"):
        target = root / file.relative_to(source)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.symlink_to(file)
    (root / "web").symlink_to(source / "web", target_is_directory=True)
    fixture = Path(__file__).parent / "fixtures/dynamic_pattern.py"
    target = root / "core/calibration_patterns/dynamic_pattern.py"
    target.write_bytes(fixture.read_bytes())
    schema = dict(
        name="Isolated coded panel",
        description="Test-only native detector delegation",
        parameters=[
            dict(
                name="columns",
                native_name="width",
                type="integer",
                default=4,
                min=2,
                max=10,
                label="Columns",
                description="Columns",
            ),
            dict(
                name="rows",
                native_name="height",
                type="integer",
                default=4,
                min=2,
                max=10,
                label="Rows",
                description="Rows",
            ),
            dict(
                name="edge",
                native_name="marker_size",
                type="float",
                default=0.025,
                min=0.01,
                max=0.06,
                label="Edge (m)",
                description="Physical edge",
            ),
            dict(
                name="gap",
                native_name="marker_spacing",
                type="float",
                default=0.008,
                min=0.001,
                max=0.02,
                label="Gap (m)",
                description="Physical gap",
            ),
        ],
    )
    target.with_suffix(".json").write_text(json.dumps(schema))
    return root
