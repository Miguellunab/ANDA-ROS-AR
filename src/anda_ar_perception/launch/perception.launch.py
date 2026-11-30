from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        "model_path": ("/workspace/models/segformer-b0-ade20k-int8.onnx", str),
        "image_topic": ("/camera/image_raw", str),
        "camera_info_topic": ("/camera/camera_info", str),
        "input_width": ("320", int),
        "input_height": ("256", int),
        "intra_op_threads": ("4", int),
        "target_fps": ("8.0", float),
        "confidence_threshold": ("0.50", float),
        "overlay_alpha": ("0.55", float),
        "temporal_alpha": ("0.0", float),
        "undistort": ("false", bool),
        "mirror": ("false", bool),
        "show_hud": ("true", bool),
        "show_legend": ("true", bool),
    }

    params = {
        name: ParameterValue(LaunchConfiguration(name), value_type=val_type)
        for name, (_, val_type) in defaults.items()
    }

    node = Node(
        package="anda_ar_perception",
        executable="perception_node",
        name="anda_ar_perception",
        output="screen",
        parameters=[params],
    )

    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=default) for name, (default, _) in defaults.items()),
        node,
    ])
