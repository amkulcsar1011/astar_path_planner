from glob import glob
import os
from setuptools import find_packages, setup

package_name = "astar_path_planner"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "csv"), glob("csv/*.csv")),
        (os.path.join("share", package_name, "config"), glob("config/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Kulcsár Ambrus",
    maintainer_email="amkulcsar1011@users.noreply.github.com",
    description="2D A* (A-Star) path planning and obstacle avoidance package in ROS 2 Humble.",
    license="GPL-3.0-only",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "astar_planner_node = astar_path_planner.astar_planner_node:main",
        ],
    },
)
