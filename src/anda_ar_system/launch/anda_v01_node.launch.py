from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        "image_topic": ("/camera/image_raw", str),
        "camera_info_topic": ("/camera/camera_info", str),
        "pose_topic": ("/anda/camera_pose", str),
        "tracking_valid_topic": ("/anda/tracking_valid", str),
        "occupancy_map_topic": ("/anda/occupancy_map", str),
        "debug_image_topic": ("/anda/image_debug", str),
        "segmentation_image_topic": ("/anda/image_segmentation", str),
        "world_frame": ("marker_0", str),
        "grosor_cm": ("6.7", float),
        "longitud_m": ("3.2", float),
        "separacion_m": ("0.64", float),
        "cantidad": ("8", int),
        "fuente_rumbo": ("auto", str),
        "zona_muerta_deg": ("10.0", float),
        "espera_giro_ms": ("400.0", float),
        "entrada_ms": ("300.0", float),
        "salida_ms": ("380.0", float),
        "pose_timeout_ms": ("350.0", float),
        "pose_sync_wait_ms": ("45.0", float),
        "max_render_pose_diff_ms": ("25.0", float),
        "map_timeout_ms": ("1500.0", float),
        "occupied_threshold": ("65", int),
        "color": ("#28dc28", str),
        "opacidad_pct": ("75.0", float),
        "mirror": ("false", bool),
        "show_hud": ("true", bool),
        "show_axes": ("false", bool),
        "axis_length": ("0.09", float),
        "z_near_m": ("0.05", float),
        "subdivide_edges": ("8", int),
        "debug_fps": ("8.0", float),
        "plan_map_size_px": ("520", int),
    }

    params = {
        name: ParameterValue(LaunchConfiguration(name), value_type=val_type)
        for name, (_, val_type) in defaults.items()
    }

    node = Node(
        package="anda_ar_system",
        executable="anda_v01_node",
        name="anda_v01",
        output="screen",
        parameters=[params],
    )

    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=default) for name, (default, _) in defaults.items()),
        node,
    ])
