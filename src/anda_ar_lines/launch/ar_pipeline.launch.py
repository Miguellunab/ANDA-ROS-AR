from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    pose_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory("anda_ar_pose") + "/launch/aruco_pose.launch.py"
        )
    )
    lines_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory("anda_ar_lines") + "/launch/ar_lines.launch.py"
        )
    )
    return LaunchDescription([pose_launch, lines_launch])
