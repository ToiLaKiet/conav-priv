from setuptools import setup


package_name = "vtr_platform_flatbot"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", [
            "launch/teach_camera.launch.py", "launch/teach_drive.launch.py",
            "launch/sensors.launch.py",
        ]),
        ("share/" + package_name + "/config", ["config/teach.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="CoNavPriv maintainers",
    maintainer_email="maintainers@conavpriv.invalid",
    description="ROS 2 camera, sensor, and drive adapters for Flatbot.",
    license="UNLICENSED",
    entry_points={
        "console_scripts": [
            "oak_camera_node = vtr_platform_flatbot.oak_camera:main",
            "agent_driver_node = vtr_platform_flatbot.agent_driver:main",
            "keyboard_joy_node = vtr_platform_flatbot.keyboard_joy:main",
            "imu_node = vtr_platform_flatbot.sensors:main_imu",
            "wheel_encoders_node = vtr_platform_flatbot.sensors:main_wheel_encoders",
            "battery_node = vtr_platform_flatbot.sensors:main_battery",
            "lidar_node = vtr_platform_flatbot.sensors:main_lidar",
        ],
    },
)
