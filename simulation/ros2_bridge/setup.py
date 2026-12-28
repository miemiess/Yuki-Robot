"""Register the standalone ROS package without bundling the planner."""

from setuptools import setup

PACKAGE = "yuki_ros2_bridge"

if __name__ == "__main__":
    setup(
        name=PACKAGE,
        version="0.2.0",
        description="Optional ROS 2 transport for Yuki topology planning",
        packages=[PACKAGE],
        package_dir={PACKAGE: "."},
        package_data={PACKAGE: ["loopback.xml"]},
        python_requires=">=3.11",
        data_files=[
            ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE}"]),
            (f"share/{PACKAGE}", ["package.xml"]),
        ],
        entry_points={"console_scripts": [f"yuki_planner_node = {PACKAGE}.yuki_planner_node:main"]},
    )
