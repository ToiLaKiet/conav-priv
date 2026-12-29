from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    namespace = LaunchConfiguration("namespace")
    profile = Path(get_package_share_directory("vtr_platform_flatbot")) / "config" / "teach.yaml"
    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="robot_01"),
        DeclareLaunchArgument("joy_device_id", default_value="0"),
        DeclareLaunchArgument("joy_source", default_value="gamepad", choices=["gamepad", "keyboard"]),
        Node(
            package="joy", executable="game_controller_node", name="joy_node",
            namespace=namespace, output="screen",
            condition=LaunchConfigurationEquals("joy_source", "gamepad"),
            parameters=[
                str(profile),
                {"device_id": ParameterValue(LaunchConfiguration("joy_device_id"), value_type=int)},
            ],
        ),
        Node(
            package="vtr_teleop", executable="teach_teleop_node", name="teach_teleop_node",
            namespace=namespace, output="screen", parameters=[str(profile)],
        ),
        Node(
            package="vtr_platform_flatbot", executable="agent_driver_node", name="robot_driver_node",
            namespace=namespace, output="screen", parameters=[str(profile)],
        ),
    ])
