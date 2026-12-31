import os
from glob import glob
from setuptools import setup

package_name = "evr_bringup"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="EVR Consulting",
    maintainer_email="noreply@example.com",
    description="EVR bringup: RTAB-Map mapping on a Jetson",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "map_keeper = evr_bringup.map_keeper:main",
            "tegrastats_logger = evr_bringup.tegrastats_logger:main",
            "speed_logger = evr_bringup.speed_logger:main",
        ],
    },
)
