"""Start vendor-independent teleop and optionally the unchanged upstream driver."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from robot_runtime_common.cli import native_parameters


def generate_launch_description():
    share = get_package_share_directory("robot_application_toolkit")
    args = [
        DeclareLaunchArgument("robot_namespace", default_value="/robot"),
        DeclareLaunchArgument("config", default_value=share + "/config/spacemouse.yaml"),
        DeclareLaunchArgument("start_driver", default_value="true"),
        DeclareLaunchArgument("python", default_value="python3"),
        DeclareLaunchArgument("config_file", default_value=""),
        DeclareLaunchArgument("driver_name", default_value="spacenav_node"),
        DeclareLaunchArgument("input_topic", default_value=""),
        DeclareLaunchArgument("frame_id", default_value=""),
        DeclareLaunchArgument("deadman_button", default_value=""),
        DeclareLaunchArgument("require_deadman", default_value=""),
    ]
    return LaunchDescription(
        args
        + [
            OpaqueFunction(function=driver),
            OpaqueFunction(function=teleop),
        ]
    )


def driver(context):
    if LaunchConfiguration("start_driver").perform(context).lower() != "true":
        return []
    filename = LaunchConfiguration("config_file").perform(context)
    name = LaunchConfiguration("driver_name").perform(context)
    parameters = {
        "full_scale": 350.0,
        "zero_when_static": True,
        "static_count_threshold": 30,
        "static_trans_deadband": 0.1,
        "static_rot_deadband": 0.1,
        "num_buttons": 15,
    }
    if filename:
        parameters.update(native_parameters(filename, "/" + name))
    return [
        Node(
            package="spacenav",
            executable="spacenav_node",
            name=name,
            output="screen",
            parameters=[parameters],
        )
    ]


def teleop(context):
    filename = LaunchConfiguration("config_file").perform(context) or LaunchConfiguration(
        "config"
    ).perform(context)
    parameters = {"config_file": filename}
    for key in ("input_topic", "frame_id", "deadman_button", "require_deadman"):
        value = LaunchConfiguration(key).perform(context)
        if value:
            if key == "deadman_button":
                value = int(value)
            elif key == "require_deadman":
                if value.lower() not in ("true", "false"):
                    raise ValueError("require_deadman must be true or false")
                value = value.lower() == "true"
            parameters[key] = value
    return [
        Node(
            package="robot_application_toolkit",
            executable="spacemouse_teleop",
            namespace=LaunchConfiguration("robot_namespace"),
            prefix=[LaunchConfiguration("python")],
            output="screen",
            parameters=[parameters],
        )
    ]
