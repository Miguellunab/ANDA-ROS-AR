from setuptools import setup

package_name = "anda_ar_pose"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/aruco_pose.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "aruco_pose = anda_ar_pose.aruco_pose_node:main",
            "pose_monitor = anda_ar_pose.pose_monitor:main",
        ],
    },
)
