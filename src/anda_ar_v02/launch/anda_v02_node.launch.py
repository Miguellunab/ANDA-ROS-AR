from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        "image_topic": ("/camera/image_raw", str),
        "camera_info_topic": ("/camera/camera_info", str),
        "semantic_mask_topic": ("/anda/semantic_mask", str),
        "segmentation_image_topic": ("/anda/image_segmentation", str),
        "camera_height_m": ("1.20", float),
        "camera_pitch_deg": ("30.0", float),
        "camera_roll_deg": ("0.0", float),
        "auto_pitch_estimation": ("true", bool),
        "longitud_m": ("0.72", float),
        "grosor_cm": ("3.5", float),
        "separacion_m": ("0.42", float),
        "cantidad": ("5", int),
        "start_dist_m": ("0.28", float),
        "max_range_m": ("3.20", float),
        "adaptive_sizing": ("true", bool),
        "mask_timeout_ms": ("1200.0", float),
        "min_floor_ratio": ("0.045", float),
        "floor_erode_px": ("3", int),
        "obstacle_dilate_px": ("3", int),
        "unknown_dilate_px": ("1", int),
        "strict_mask_clip": ("true", bool),
        "cell_ttl_s": ("8.0", float),
        "color": ("#28dc28", str),
        "opacidad_pct": ("72.0", float),
        "mirror": ("false", bool),
        "fast_pose": ("false", bool),
        "fast_camera_frame": ("camera_optical_frame", str),
        "fast_imu_frame": ("camera_optical_frame", str),
        "fast_imu_topic": ("/anda/replay/imu", str),
        "fast_imu_to_camera_xyzw": ("[0,0,0,1]", str),
        "reference_geometry": ("false", bool),
        "show_hud": ("true", bool),
        "z_near_m": ("0.08", float),
        "subdivide_edges": ("4", int),
        "debug_fps": ("6.0", float),
        "plan_map_size_px": ("480", int),
    }

    params = {
        name: ParameterValue(LaunchConfiguration(name), value_type=val_type)
        for name, (_, val_type) in defaults.items()
    }

    node = Node(
        package="anda_ar_v02",
        executable="anda_v02_node",
        name="anda_v02",
        output="screen",
        parameters=[params],
    )

    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=default) for name, (default, _) in defaults.items()),
        node,
    ])
