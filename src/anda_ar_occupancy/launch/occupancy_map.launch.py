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
        "unknown_class_id": ("0", int),
        "floor_class_id": ("1", int),
        "wall_class_id": ("2", int),
        "obstacle_class_id": ("3", int),
        "person_class_id": ("4", int),
        "sample_stride": ("2", int),
        "floor_erode_px": ("4", int),
        "mask_is_undistorted": ("false", bool),
        "min_camera_height_m": ("0.08", float),
        "min_grazing_angle_deg": ("6.0", float),
        "contact_min_grazing_angle_deg": ("8.0", float),
        "min_range_m": ("0.15", float),
        "max_range_m": ("3.5", float),
        "contact_max_range_m": ("3.0", float),
        "contact_unknown_gap_px": ("10", int),
        "min_contact_object_px": ("6", int),
        "min_contact_floor_px": ("4", int),
        "contact_border_margin_px": ("6", int),
        "visibility_border_margin_px": ("4", int),
        "map_width_m": ("6.0", float),
        "map_height_m": ("6.0", float),
        "map_resolution_m": ("0.05", float),
        "map_origin_x_m": ("-3.0", float),
        "map_origin_y_m": ("-2.0", float),
        "min_pixels_per_cell": ("1", int),
        "max_evidence": ("6.0", float),
        "min_free_confirm": ("2.0", float),
        "min_obstacle_confirm": ("2.0", float),
        "min_person_confirm": ("2.0", float),
        "min_wall_confirm": ("2.0", float),
        "floor_hit_weight": ("1.0", float),
        "obstacle_hit_weight": ("1.25", float),
        "person_hit_weight": ("1.5", float),
        "wall_hit_weight": ("1.0", float),
        "min_occlude_hits": ("2", int),
        "occlude_free_penalty": ("4.5", float),
        "min_unknown_degrade_hits": ("3", int),
        "unknown_free_penalty": ("2.0", float),
        "floor_clear_person_penalty": ("2.5", float),
        "floor_clear_obstacle_penalty": ("2.0", float),
        "floor_clear_wall_penalty": ("1.0", float),
        "person_ttl_s": ("6.0", float),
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
        package="anda_ar_occupancy",
        executable="occupancy_map_node",
        name="anda_ar_occupancy",
        output="screen",
        parameters=[params],
    )

    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=default) for name, (default, _) in defaults.items()),
        node,
    ])
