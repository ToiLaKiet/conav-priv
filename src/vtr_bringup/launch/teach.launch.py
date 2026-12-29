import re
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def create_teach_nodes(context):
    platform = LaunchConfiguration("platform").perform(context)
    namespace = LaunchConfiguration("namespace").perform(context)
    camera_topic = LaunchConfiguration("camera_topic").perform(context)
    camera_profile = LaunchConfiguration("camera_profile").perform(context)
    capture_platform = LaunchConfiguration("capture_platform").perform(context) or platform
    teleop = LaunchConfiguration("teleop").perform(context) == "true"
    map_root = ParameterValue(LaunchConfiguration("map_root"), value_type=str)
    if not camera_topic:
        raise ValueError("camera_topic is required.")
    if teleop and platform == "external":
        raise ValueError("teleop requires a platform with a Teach drive adapter.")
    recorder_parameters = []
    actions = []
    if platform != "external":
        if not re.fullmatch(r"[a-z][a-z0-9_]*", platform):
            raise ValueError("platform must be 'external' or a lowercase ROS package suffix.")
        package = f"vtr_platform_{platform}"
        try:
            share = Path(get_package_share_directory(package))
        except PackageNotFoundError as exc:
            raise RuntimeError(
                f"Install {package}, or use platform:=external with a running camera publisher."
            ) from exc

        camera_launch = share / "launch" / "teach_camera.launch.py"
        if not camera_launch.is_file():
            raise RuntimeError(f"Platform {package} must install {camera_launch.name}.")
        profile = share / "config" / "teach.yaml"
        if profile.is_file():
            recorder_parameters.append(str(profile))
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(camera_launch)),
            launch_arguments={
                "namespace": namespace,
                "camera_topic": camera_topic,
                "camera_frame": LaunchConfiguration("camera_frame"),
            }.items(),
        ))
        if teleop:
            drive_launch = share / "launch" / "teach_drive.launch.py"
            if not drive_launch.is_file():
                raise RuntimeError(f"Platform {package} must install {drive_launch.name} for teleop.")
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(drive_launch)),
                launch_arguments={
                    "namespace": namespace,
                    "joy_device_id": LaunchConfiguration("joy_device_id"),
                    "joy_source": LaunchConfiguration("joy_source"),
                }.items(),
            ))

    recorder_overrides = {
        "map_root": map_root,
        "capture_platform": ParameterValue(capture_platform, value_type=str),
    }
    if camera_profile:
        recorder_overrides["camera_profile"] = ParameterValue(camera_profile, value_type=str)
    recorder_parameters.append(recorder_overrides)
    actions.extend([
        Node(
            package="vtr_mapping", executable="map_recorder_node",
            name="map_recorder_node", namespace=namespace, output="screen",
            parameters=recorder_parameters,
            remappings=[("camera/image_raw", camera_topic)],
        ),
        Node(
            package="vtr_mission", executable="mission_manager_node",
            name="mission_manager_node", namespace=namespace, output="screen",
            parameters=[{"map_root": map_root}],
        ),
    ])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("platform", default_value="external"),
        DeclareLaunchArgument("namespace", default_value="robot_01"),
        DeclareLaunchArgument("camera_topic", default_value="camera/image_raw"),
        DeclareLaunchArgument("camera_frame", default_value=""),
        DeclareLaunchArgument("capture_platform", default_value=""),
        DeclareLaunchArgument("camera_profile", default_value=""),
        DeclareLaunchArgument("teleop", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("joy_device_id", default_value="0"),
        DeclareLaunchArgument("joy_source", default_value="gamepad", choices=["gamepad", "keyboard"]),
        DeclareLaunchArgument(
            "map_root", default_value=str(Path.home() / ".local/share/conavpriv/maps")
        ),
        OpaqueFunction(function=create_teach_nodes),
    ])
