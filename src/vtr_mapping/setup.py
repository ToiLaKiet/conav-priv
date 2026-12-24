from setuptools import setup


package_name = "vtr_mapping"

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
    description="Record and export Visual Teach and Repeat route maps.",
    license="UNLICENSED",
    entry_points={
        "console_scripts": [
            "map_recorder_node = vtr_mapping.map_recorder:main",
            "export_patrol_topomap = vtr_mapping.export_topomap:main",
        ],
    },
)
