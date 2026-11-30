from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        "grosor_cm": ("6.7", float),
        "longitud_m": ("3.2", float),
        "separacion_m": ("0.64", float),
        "cantidad": ("8", int),
        "inicio_m": ("0.56", float),
        "lateral_m": ("0.0", float),
        "elevacion_m": ("0.0", float),
        "rumbo_deg": ("0.0", float),
        "color": ("#28dc28", str),
        "opacidad_pct": ("75.0", float),
        "mirror": ("false", bool),
        "show_hud": ("true", bool),
        "show_axes": ("false", bool),
        "axis_length": ("0.09", float),
        "z_near_m": ("0.05", float),
        "subdivide_edges": ("8", int),
        "pose_timeout_ms": ("350.0", float),
        "pose_sync_wait_ms": ("45.0", float),
        "world_frame": ("marker_0", str),
    }

    params = {
        name: ParameterValue(LaunchConfiguration(name), value_type=val_type)
        for name, (_, val_type) in defaults.items()
    }

    node = Node(
        package="anda_ar_lines",
        executable="ar_lines",
        name="anda_ar_lines",
        output="screen",
        parameters=[params],
    )

    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=default) for name, (default, _) in defaults.items()),
        node,
    ])
