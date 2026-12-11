from setuptools import find_packages, setup

package_name = "uav_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="UAV Mission Planner",
    maintainer_email="dev@uav-mission-planner.local",
    description="ROS 2 offboard control, perception, and WorldState bridge",
    license="MIT",
    entry_points={
        "console_scripts": [
            "offboard_control = uav_bridge.offboard_control:main",
        ],
    },
)
