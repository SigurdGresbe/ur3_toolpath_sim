from glob import glob
import os

from setuptools import find_packages, setup


package_name = "ur3_toolpath_sim"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (os.path.join("share", package_name), ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (
            os.path.join("share", package_name, "config"),
            glob("config/*.yaml") + glob("config/*.xacro") + glob("config/*.srdf"),
        ),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
        (
            os.path.join("share", package_name, "toolpaths"),
            glob("toolpaths/*.csv")
            + glob("toolpaths/*.json")
            + glob("toolpaths/*.gcode")
            + glob("toolpaths/*.nc"),
        ),
        (os.path.join("share", package_name, "docs"), glob("docs/*.md")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ToDo",
    maintainer_email="todo@todo.todo",
    description="CSV toolpath execution layer for the UR3 MoveIt 2 simulation.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "csv_waypoint_executor = ur3_toolpath_sim.csv_waypoint_executor:main",
            "toolpath_visualizer = ur3_toolpath_sim.toolpath_visualizer:main",
            "capture_tcp_pose = ur3_toolpath_sim.capture_tcp_pose:main",
        ],
    },
)
