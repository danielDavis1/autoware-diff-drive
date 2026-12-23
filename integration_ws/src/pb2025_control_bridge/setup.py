from setuptools import find_packages, setup


package_name = "pb2025_control_bridge"


setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/control_to_cmd_vel.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Codex",
    maintainer_email="maintainer@example.com",
    description="Bridge Autoware control commands to cmd_vel for PB2025 chassis.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "control_to_cmd_vel = pb2025_control_bridge.control_to_cmd_vel:main",
        ],
    },
)
