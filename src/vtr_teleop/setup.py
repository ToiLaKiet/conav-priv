from setuptools import setup


setup(
    name="vtr_teleop",
    version="0.1.0",
    packages=["vtr_teleop"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/vtr_teleop"]),
        ("share/vtr_teleop", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="CoNavPriv maintainers",
    maintainer_email="maintainers@conavpriv.invalid",
    description="Joystick control during a VTR Teach mission.",
    license="UNLICENSED",
    entry_points={"console_scripts": ["teach_teleop_node = vtr_teleop.teach_teleop:main"]},
)
