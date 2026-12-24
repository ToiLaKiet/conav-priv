from setuptools import setup


package_name = "vtr_mission"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="CoNavPriv maintainers",
    maintainer_email="maintainers@conavpriv.invalid",
    description="Mission services for Visual Teach and Repeat.",
    license="UNLICENSED",
    entry_points={
        "console_scripts": [
            "mission_manager_node = vtr_mission.mission_manager:main",
        ],
    },
)
