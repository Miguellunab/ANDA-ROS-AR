from glob import glob
from setuptools import setup

package_name = "anda_ar_floor"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "floor_map_node = anda_ar_floor.floor_map_node:main",
            "floor_monitor = anda_ar_floor.floor_monitor:main",
        ],
    },
)
