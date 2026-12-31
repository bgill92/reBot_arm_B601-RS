from glob import glob
import os

from setuptools import find_packages, setup

package_name = "rebot_arm_rs_perception"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Bilal Gill",
    maintainer_email="5256190+bgill92@users.noreply.github.com",
    description="Dedicated ROS 2 Orbbec RGB-D camera driver and classical blue-ball 3D perception stack.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "orbbec_camera_node = rebot_arm_rs_perception.orbbec_camera_node:main",
            "ball_perception_node = rebot_arm_rs_perception.ball_perception_node:main",
        ],
    },
)
