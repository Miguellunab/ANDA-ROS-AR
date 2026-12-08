from glob import glob
from setuptools import setup

package_name = "anda_ar_v03"

setup(
    name=package_name,
    version="0.3.1",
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
            "v03_node = anda_ar_v03.v03_node:main",
            "dev_viewer_node = anda_ar_v03.dev_viewer_node:main",
            "benchmark_v031 = anda_ar_v03.benchmark_v031:main",
        ],
    },
)
