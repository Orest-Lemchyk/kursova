from glob import glob

from setuptools import setup

package_name = "uav_mission"

setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Orest Lemchyk",
    maintainer_email="orestlema@gmail.com",
    description="Autonomous UAV mission with LiDAR map and A* planning",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "mission_node = uav_mission.mission_node:main",
        ],
    },
)
