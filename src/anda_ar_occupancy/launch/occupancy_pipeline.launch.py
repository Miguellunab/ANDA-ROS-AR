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
    perception_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory("anda_ar_perception") + "/launch/perception.launch.py"
        )
    )
    occupancy_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory("anda_ar_occupancy") + "/launch/occupancy_map.launch.py"
        )
    )
    return LaunchDescription([pose_launch, perception_launch, occupancy_launch])
