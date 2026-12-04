"""Launch the reusable status service directly; Redis server is managed separately."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("config_file", default_value=""),
            DeclareLaunchArgument("config_key", default_value=""),
            DeclareLaunchArgument("namespace", default_value=""),
            DeclareLaunchArgument("python", default_value="python3"),
            Node(
                package="robot_status_redis",
                executable="robot_status_redis",
                namespace=LaunchConfiguration("namespace"),
                prefix=[LaunchConfiguration("python")],
                output="screen",
                parameters=[
                    {
                        "config_file": LaunchConfiguration("config_file"),
                        "config_key": LaunchConfiguration("config_key"),
                    }
                ],
            ),
        ]
    )
