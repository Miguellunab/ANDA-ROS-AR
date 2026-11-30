from setuptools import setup

package_name = "anda_ar_lines"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (
            "share/" + package_name + "/launch",
            ["launch/ar_lines.launch.py", "launch/ar_pipeline.launch.py"],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "ar_lines = anda_ar_lines.ar_lines_node:main",
        ],
    },
)
