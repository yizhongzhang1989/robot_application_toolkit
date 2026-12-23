"""Independent planar calibration node, using the common ROS/Web transaction transport."""

import json
from pathlib import Path

from std_msgs.msg import String

from ..calibration.node import CalibrationNode, run_node
from .console import PlaneConsole


class PlaneCalibrationNode(CalibrationNode):
    node_name = "plane_calibration"
    console_type = PlaneConsole
    api_prefix = "/api/plane/"
    root_path = "/plane-calibration"
    requires_toolkit = False
    extra_defaults = dict(
        data_dir=str(Path.home() / ".local/share/industry_cv/plane_calibration"),
        dashboard_port=8094,
    )

    def console_parameters(self, values, pattern):
        return dict(toolkit_root=values["toolkit_root"], pattern=pattern)

    def publish_status(self):
        state = self.console.state(details=False)
        state.update(schema_version=1, server_instance=self.instance)
        self.status_publisher.publish(String(data=json.dumps(state, allow_nan=False)))


def main(args=None):
    run_node(PlaneCalibrationNode, args)


if __name__ == "__main__":
    main()
