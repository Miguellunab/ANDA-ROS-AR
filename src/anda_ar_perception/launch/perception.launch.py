from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _legacy_or_sentinel(legacy_default: str, sentinel_default: str):
    return PythonExpression([
        repr(legacy_default),
        " if not '", LaunchConfiguration("perception_config_file"), "' and not '", LaunchConfiguration("model_id"), "' else ",
        repr(sentinel_default),
    ])


def generate_launch_description():
    static_defaults = {
        "model_id": ("", str),
        "perception_config_file": ("", str),
        "models_dir": ("/workspace/models", str),
        "image_topic": ("/camera/image_raw", str),
        "camera_info_topic": ("/camera/camera_info", str),
        "postprocess_max_width": ("0", int),
        "postprocess_max_height": ("0", int),
        "overlay_alpha": ("0.55", float),
        "undistort": ("false", bool),
        "mirror": ("false", bool),
        "show_hud": ("true", bool),
        "show_legend": ("true", bool),
    }

    adaptive_defaults = {
        "model_path": ("/workspace/models/segformer-b0-ade20k-int8.onnx", "", str),
        "input_width": ("320", "0", int),
        "input_height": ("256", "0", int),
        "intra_op_threads": ("4", "0", int),
        "target_fps": ("8.0", "-1.0", float),
        "confidence_threshold": ("0.50", "-1.0", float),
        "floor_confidence_threshold": ("0.0", "-1.0", float),
        "temporal_alpha": ("0.0", "-1.0", float),
    }

    params = {
        name: ParameterValue(LaunchConfiguration(name), value_type=val_type)
        for name, (_, val_type) in static_defaults.items()
    }
    params.update({
        name: ParameterValue(LaunchConfiguration(name), value_type=val_type)
        for name, (_, _, val_type) in adaptive_defaults.items()
    })

    node = Node(
        package="anda_ar_perception",
        executable="perception_node",
        name="anda_ar_perception",
        output="screen",
        parameters=[params],
    )

    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=default) for name, (default, _) in static_defaults.items()),
        *(
            DeclareLaunchArgument(name, default_value=_legacy_or_sentinel(legacy, sentinel))
            for name, (legacy, sentinel, _) in adaptive_defaults.items()
        ),
        node,
    ])
