"""Install executable nodes and the resources consumed by ros2 launch."""

from glob import glob
from pathlib import Path
from setuptools import setup

PACKAGE_NAME = "car_control"
RESOURCE_DIRECTORIES = ("launch", "config", "maps", "docs")

setup(
    name=PACKAGE_NAME,
    version="0.3.2",
    packages=[PACKAGE_NAME],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + PACKAGE_NAME]),
        ("share/" + PACKAGE_NAME, ["package.xml", "README.md"]),
    ]
    + [
        (
            f"share/{PACKAGE_NAME}/{directory}",
            [path for path in glob(directory + "/*") if Path(path).is_file()],
        )
        for directory in RESOURCE_DIRECTORIES
    ],
    install_requires=["setuptools", "PyYAML", "pyserial"],
    zip_safe=False,
    maintainer="epic",
    maintainer_email="local@example.invalid",
    description="Native ROS 2 Foxy chassis, supervised controls and navigation",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "base_driver = car_control.base_driver:main",
            "command_router = car_control.command_router:main",
            "exploration_supervisor = car_control.exploration_supervisor:main",
            "diagnostics = car_control.diagnostics:main",
            "navigator = car_control.navigator:main",
            "mapping_input = car_control.mapping_input:main",
            "map_state = car_control.map_state:main",
            "serial_bridge = car_control.serial_bridge:main",
            "localization_monitor = car_control.localization:main",
            "teleop = car_control.teleop:main",
            "lidar_watch = car_control.lidar_watch:main",
            "pulse = car_control.pulse:main",
        ]
    },
)
