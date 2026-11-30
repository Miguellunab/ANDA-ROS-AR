from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        "mask_topic": ("/anda/semantic_mask", str),
        "camera_info_topic": ("/camera/camera_info", str),
        "pose_topic": ("/anda/camera_pose", str),
        "tracking_valid_topic": ("/anda/tracking_valid", str),
        "world_frame": ("marker_0", str),
        "marker_size_m": ("0.15", float),
        "ground_plane_z": ("0.0", float),
        "floor_class_id": ("1", int),
        "sample_stride": ("2", int),
        "floor_erode_px": ("4", int),
        "mask_is_undistorted": ("false", bool),
        "min_camera_height_m": ("0.08", float),
        "min_grazing_angle_deg": ("6.0", float),
        "min_range_m": ("0.15", float),
        "max_range_m": ("3.5", float),
        "map_width_m": ("6.0", float),
        "map_height_m": ("6.0", float),
        "map_resolution_m": ("0.05", float),
        "map_origin_x_m": ("-3.0", float),
        "map_origin_y_m": ("-2.0", float),
        "min_confirm_hits": ("2", int),
        "min_pixels_per_cell": ("1", int),
        "max_cell_hits": ("20", int),
        "pose_history_size": ("120", int),
        "max_sync_diff_ms": ("20.0", float),
        "max_interp_gap_ms": ("50.0", float),
        "max_mask_lag_ms": ("600.0", float),
        "pose_sync_wait_ms": ("40.0", float),
        "pose_timeout_ms": ("350.0", float),
        "render_fps": ("15.0", float),
        "map_image_size_px": ("600", int),
    }

    params = {
        name: ParameterValue(LaunchConfiguration(name), value_type=val_type)
        for name, (_, val_type) in defaults.items()
    }

    node = Node(
        package="anda_ar_floor",
        executable="floor_map_node",
        name="anda_ar_floor",
        output="screen",
        parameters=[params],
    )

    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=default) for name, (default, _) in defaults.items()),
        node,
    ])
