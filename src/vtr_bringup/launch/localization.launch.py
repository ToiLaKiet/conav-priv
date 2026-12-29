from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="robot_02"),
        DeclareLaunchArgument("camera_topic", default_value="camera/image_raw"),
        DeclareLaunchArgument(
            "map_id", default_value="",
            description="Map to preview. Leave empty to follow mission/state in REPEAT mode.",
        ),
        DeclareLaunchArgument("map_version", default_value="1"),
        DeclareLaunchArgument("map_root", default_value=str(Path.home() / ".local/share/conavpriv/maps")),
        DeclareLaunchArgument("motion_w_l", default_value="-1"),
        DeclareLaunchArgument("motion_w_u", default_value="2"),
        DeclareLaunchArgument("measurement_delta", default_value="5.0"),
        Node(
            package="vtr_localization", executable="localizer_node",
            namespace=LaunchConfiguration("namespace"), output="screen",
            remappings=[("camera/image_raw", LaunchConfiguration("camera_topic"))],
            parameters=[{
                key: ParameterValue(LaunchConfiguration(key), value_type=value_type)
                for key, value_type in (
                    ("map_id", str), ("map_version", int), ("map_root", str),
                    ("motion_w_l", int), ("motion_w_u", int),
                    ("measurement_delta", float),
                )
            }],
        ),
    ])
