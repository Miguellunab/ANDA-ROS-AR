from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        "dictionary": ("DICT_4X4_50", str),
        "marker_id": ("0", int),
        "marker_size": ("0.15", float),
        "world_frame": ("marker_0", str),
        "axis_length": ("0.09", float),
        "max_reproj_error_px": ("5.0", float),
        "use_filter": ("true", bool),
        "filter_reset_sec": ("0.5", float),
        "publish_debug_image": ("true", bool),
    }

    params = {
        name: ParameterValue(LaunchConfiguration(name), value_type=val_type)
        for name, (_, val_type) in defaults.items()
    }

    node = Node(
        package="anda_ar_pose",
        executable="aruco_pose",
        name="anda_aruco_pose",
        output="screen",
        parameters=[params],
    )

    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=default) for name, (default, _) in defaults.items()),
        node,
    ])
