from setuptools import find_packages, setup
from glob import glob
import os

package_name = "mivia_rover_localization_bringup"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        # Install launch files into share/<pkg>/launch
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        # LiDAR localization parameters and the static map -> lidar_map transform
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="emilio",
    maintainer_email="e.amato16@studenti.unisa.it",
    description="Bringup package for Mivia Rover localization stack.",
    license="Apache-2.0",
    extras_require={
        "test": ["pytest"],
    },
    entry_points={
        "console_scripts": [
            "initial_pose_relay = mivia_rover_localization_bringup.initial_pose_relay:main",
        ],
    },
)
