from setuptools import setup


setup(
    name="vtr_localization",
    version="0.1.0",
    packages=["vtr_localization"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/vtr_localization"]),
        ("share/vtr_localization", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="CoNavPriv maintainers",
    maintainer_email="maintainers@conavpriv.invalid",
    description="Visual localization on an ordered Teach route.",
    license="UNLICENSED",
    entry_points={"console_scripts": ["localizer_node = vtr_localization.localizer:main"]},
)
