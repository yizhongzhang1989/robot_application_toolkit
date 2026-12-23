"""Fixed-needle TCP node using the existing calibration ROS/Web transport."""

import json
from pathlib import Path

from std_msgs.msg import String

from ..calibration.node import CalibrationNode, run_node
from .console import TcpConsole


class TcpCalibrationNode(CalibrationNode):
    node_name = "tcp_calibration"
    console_type = TcpConsole
    api_prefix = "/api/tcp/"
    root_path = "/tcp-calibration"
    requires_toolkit = False
    extra_defaults = dict(
        data_dir=str(Path.home() / ".local/share/industry_cv/tcp_calibration"),
        dashboard_port=8093,
    )

    def console_parameters(self, values, pattern):
        return {}

    def publish_status(self):
        state = self.console.state(details=False)
        state.update(schema_version=1, server_instance=self.instance)
        self.status_publisher.publish(String(data=json.dumps(state, allow_nan=False)))


def main(args=None):
    run_node(TcpCalibrationNode, args)


if __name__ == "__main__":
    main()
