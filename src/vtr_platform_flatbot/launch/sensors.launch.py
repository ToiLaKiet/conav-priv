from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    namespace = LaunchConfiguration("namespace")
    agent_port = ParameterValue(LaunchConfiguration("agent_port"), value_type=int)
    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="robot_01"),
        DeclareLaunchArgument("agent_port", default_value="8100"),
        *[
            Node(
                package="vtr_platform_flatbot", executable=executable,
                namespace=namespace, output="screen", parameters=[{"agent_port": agent_port}],
            )
            for executable in ("imu_node", "wheel_encoders_node", "battery_node", "lidar_node")
        ],
    ])
