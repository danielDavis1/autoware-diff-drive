from glob import glob
from setuptools import find_packages, setup


package_name = "pb2025_autoware_bringup"


setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/config/autoware", glob("config/autoware/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Codex",
    maintainer_email="maintainer@example.com",
    description="PB2025 Autoware bringup package.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "check_msg_latency.py = pb2025_autoware_bringup.check_msg_latency:main",
            "direct_livox_pointcloud = pb2025_autoware_bringup.direct_livox_pointcloud:main",
            "initialpose_to_initialize = pb2025_autoware_bringup.initialpose_to_initialize:main",
            "odometry_to_pose_twist = pb2025_autoware_bringup.odometry_to_pose_twist:main",
            "planning_test_inputs = pb2025_autoware_bringup.planning_test_inputs:main",
            "pointcloud_to_autoware_xyzirc = pb2025_autoware_bringup.pointcloud_to_autoware_xyzirc:main",
        ],
    },
)
