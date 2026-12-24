from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    profile = Path(get_package_share_directory("vtr_platform_flatbot")) / "config" / "teach.yaml"
    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="robot_01"),
        DeclareLaunchArgument("camera_topic", default_value="camera/image_raw"),
        DeclareLaunchArgument("camera_frame", default_value=""),
        Node(
            package="vtr_platform_flatbot", executable="oak_camera_node",
            name="camera_node", namespace=LaunchConfiguration("namespace"), output="screen",
            parameters=[
                str(profile),
                {"frame_id": ParameterValue(LaunchConfiguration("camera_frame"), value_type=str)},
            ],
            remappings=[("camera/image_raw", LaunchConfiguration("camera_topic"))],
        ),
    ])
