from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("calibration_file", default_value=""),
            DeclareLaunchArgument("models_dir", default_value="/Volumes/HumanDev/anda_env/models"),
            DeclareLaunchArgument("model_id", default_value="auto"),
            DeclareLaunchArgument("eye_height_m", default_value="-1.0"),
            DeclareLaunchArgument("perception_target_fps", default_value="-1.0"),
            DeclareLaunchArgument("enable_rgb", default_value="true"),
            DeclareLaunchArgument("enable_perception", default_value="true"),
            DeclareLaunchArgument("enable_viewer", default_value="true"),
            DeclareLaunchArgument("record_dir", default_value=""),
            DeclareLaunchArgument("save_debug_path", default_value=""),
            Node(
                package="anda_ar_v03",
                executable="v03_node",
                name="anda_v03_node",
                output="screen",
                parameters=[
                    {
                        "calibration_file": LaunchConfiguration("calibration_file"),
                        "models_dir": LaunchConfiguration("models_dir"),
                        "model_id": LaunchConfiguration("model_id"),
                        "eye_height_m": LaunchConfiguration("eye_height_m"),
                        "perception_target_fps": LaunchConfiguration("perception_target_fps"),
                        "enable_rgb": LaunchConfiguration("enable_rgb"),
                        "enable_perception": LaunchConfiguration("enable_perception"),
                        "record_dir": LaunchConfiguration("record_dir"),
                        "save_debug_path": LaunchConfiguration("save_debug_path"),
                    }
                ],
            ),
            Node(
                package="anda_ar_v03",
                executable="dev_viewer_node",
                name="anda_v03_dev_viewer",
                output="screen",
                condition=IfCondition(LaunchConfiguration("enable_viewer")),
            ),
        ]
    )
