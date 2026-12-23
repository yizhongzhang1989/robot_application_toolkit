"""Independent reconstruction node; startup discovers devices without commanding them."""

from pathlib import Path

from industry_cv_interfaces.srv import ReconstructionCommand

from ..calibration.node import CalibrationNode, run_node
from .console import ReconstructionConsole


class ReconstructionNode(CalibrationNode):
    node_name = "gaussian_reconstruction"
    console_type = ReconstructionConsole
    command_type = ReconstructionCommand
    api_prefix = "/api/reconstruction/"
    root_path = "/reconstruction"
    requires_toolkit = False
    extra_defaults = dict(
        data_dir=str(Path.home() / ".local/share/industry_cv/reconstruction"),
        dashboard_port=8096,
        compute_url="http://127.0.0.1:8095",
        calibration_data_dir="",
        viewer_assets="",
    )

    def console_parameters(self, values, pattern):
        return {
            key: values[key] for key in ("compute_url", "calibration_data_dir", "viewer_assets")
        }


def main(args=None):
    run_node(ReconstructionNode, args)


if __name__ == "__main__":
    main()
