from glob import glob
from setuptools import setup

package_name = "anda_ar_v02"

setup(
    name=package_name,
    version="0.2.0",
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
            "anda_v02_node = anda_ar_v02.v02_node:main",
            "anda_v02_monitor = anda_ar_v02.v02_monitor:main",
        ],
    },
)
