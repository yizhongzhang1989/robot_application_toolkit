"""Start reconstruction acquisition and its dashboard, without starting hardware."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        "station_id": "workstation",
        "mode": "sim",
        "compute_url": "http://127.0.0.1:8095",
        "calibration_data_dir": "",
        "viewer_assets": "",
        "data_dir": str(Path.home() / ".local/share/industry_cv/reconstruction"),
        "dashboard_host": "127.0.0.1",
        "dashboard_port": "8096",
    }
    arguments = [DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()]
    arguments.append(
        DeclareLaunchArgument(
            "python",
            default_value="",
            description="Optional Python interpreter with acquisition dependencies",
        )
    )
    arguments.append(DeclareLaunchArgument("namespace", default_value=""))
    return LaunchDescription(
        arguments
        + [
            Node(
                package="robot_calibration_ros",
                executable="gaussian_reconstruction_node",
                namespace=LaunchConfiguration("namespace"),
                output="screen",
                prefix=LaunchConfiguration("python"),
                parameters=[
                    {
                        key: ParameterValue(
                            LaunchConfiguration(key),
                            value_type=int if key == "dashboard_port" else str,
                        )
                        for key in defaults
                    }
                ],
            )
        ]
    )
