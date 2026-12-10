from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("calibration_file", default_value=""),
            DeclareLaunchArgument("models_dir", default_value=""),
            DeclareLaunchArgument("model_id", default_value="auto"),
            DeclareLaunchArgument("eye_height_m", default_value="-1.0"),
            DeclareLaunchArgument("perception_target_fps", default_value="-1.0"),
            DeclareLaunchArgument("enable_rgb", default_value="true"),
            DeclareLaunchArgument("enable_perception", default_value="true"),
            DeclareLaunchArgument("enable_viewer", default_value="true"),
            DeclareLaunchArgument("engine_mode", default_value="ai_v030"),
            DeclareLaunchArgument("auto_calibrate", default_value="true"),
            DeclareLaunchArgument("heading_mode", default_value="auto"),
            DeclareLaunchArgument("show_tile_grid", default_value="false"),
            DeclareLaunchArgument("step_spacing_m", default_value="-1.0"),
            DeclareLaunchArgument("tile_grid_spacing_m", default_value="-1.0"),
            DeclareLaunchArgument("glasses_clean_mode", default_value="false"),
            DeclareLaunchArgument("preview_ui", default_value="false"),
            DeclareLaunchArgument("ui_mode", default_value=""),
            DeclareLaunchArgument("down_gaze_enabled", default_value="auto"),
            DeclareLaunchArgument("near_proximity_enabled", default_value="auto"),
            DeclareLaunchArgument("motion_filter_rate_mode", default_value="auto"),
            DeclareLaunchArgument("viewer_window_name", default_value="ANDA Dev Viewer"),
            DeclareLaunchArgument("record_dir", default_value=""),
            DeclareLaunchArgument("save_debug_path", default_value=""),
            DeclareLaunchArgument("ctrl_udp_port", default_value="50054"),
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
                        "engine_mode": LaunchConfiguration("engine_mode"),
                        "auto_calibrate": LaunchConfiguration("auto_calibrate"),
                        "heading_mode": LaunchConfiguration("heading_mode"),
                        "show_tile_grid": LaunchConfiguration("show_tile_grid"),
                        "step_spacing_m": LaunchConfiguration("step_spacing_m"),
                        "tile_grid_spacing_m": LaunchConfiguration("tile_grid_spacing_m"),
                        "glasses_clean_mode": LaunchConfiguration("glasses_clean_mode"),
                        "preview_ui": LaunchConfiguration("preview_ui"),
                        "ui_mode": LaunchConfiguration("ui_mode"),
                        "down_gaze_enabled": LaunchConfiguration("down_gaze_enabled"),
                        "near_proximity_enabled": LaunchConfiguration("near_proximity_enabled"),
                        "motion_filter_rate_mode": LaunchConfiguration("motion_filter_rate_mode"),
                        "record_dir": LaunchConfiguration("record_dir"),
                        "save_debug_path": LaunchConfiguration("save_debug_path"),
                        "ctrl_udp_port": LaunchConfiguration("ctrl_udp_port"),
                    }
                ],
            ),
            Node(
                package="anda_ar_v03",
                executable="dev_viewer_node",
                name="anda_v03_dev_viewer",
                output="screen",
                parameters=[
                    {
                        "window_name": LaunchConfiguration("viewer_window_name"),
                        "preview_ui": LaunchConfiguration("preview_ui"),
                        "ui_mode": LaunchConfiguration("ui_mode"),
                    }
                ],
                condition=IfCondition(LaunchConfiguration("enable_viewer")),
            ),
        ]
    )
