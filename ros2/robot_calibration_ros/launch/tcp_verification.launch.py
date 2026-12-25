"""Launch the portable TCP verification node, without bringing up devices."""

import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    defaults = dict(
        python=sys.executable,
        mode="sim",
        config="",
        station_id="robot_lab",
        dashboard_port="8101",
        viewer_assets="",
        camera_toolkit_root="",
    )
    command = [LaunchConfiguration("python"), "-m", "robot_calibration_ros.tcp_verification.node"]
    for name in (
        "mode",
        "config",
        "station_id",
        "dashboard_port",
        "viewer_assets",
        "camera_toolkit_root",
    ):
        command.append(["--" + name.replace("_", "-") + "=", LaunchConfiguration(name)])
    return LaunchDescription(
        [
            *(DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()),
            ExecuteProcess(
                cmd=command, output="screen", sigterm_timeout="20", sigkill_timeout="10"
            ),
        ]
    )
