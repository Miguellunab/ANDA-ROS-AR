from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


# Los argumentos explícitos del launch prevalecen sobre los valores del perfil.
_PROFILE_OVERRIDES = {
    "pc": {},
    "pi4": {
        "fps": "15",
        "perception_target_fps": "3.0",
        "debug_fps": "3.0",
        "gui": "false",
    },
    "quality": {
        "perception_input_width": "320",
        "perception_input_height": "256",
    },
}


def profile_default(name, default):
    base_expr = default
    if any(name in values for values in _PROFILE_OVERRIDES.values()):
        base_expr = PythonExpression([
            repr(_PROFILE_OVERRIDES), "['", LaunchConfiguration("profile"), "'].get(",
            repr(name), ", ", repr(default), ")",
        ])
    return base_expr


def _config_or_profile_default(name, default, sentinel, *, also_on_model=False):
    profile_expr = profile_default(name, default)
    if isinstance(profile_expr, PythonExpression):
        profile_part = profile_expr.expression
    else:
        profile_part = [repr(profile_expr)]

    if also_on_model:
        cond_prefix = [
            repr(sentinel),
            " if ('", LaunchConfiguration("perception_config_file"), "' or '", LaunchConfiguration("perception_model"), "') else (",
        ]
    else:
        cond_prefix = [
            repr(sentinel),
            " if '", LaunchConfiguration("perception_config_file"), "' else (",
        ]
    return PythonExpression([*cond_prefix, *profile_part, ")"])


def generate_launch_description():
    defaults = {
        "start_camera": "true",
        "fps": "30",
        "width": "640",
        "height": "480",
        "pixel_format": "YUYV",
        "camera_info_url": "file:///workspace/calibration/webcam.yaml",
        "gui": "true",
        "debug": "false",
        "mirror": "false",
        "fast_pose": "false",
        "fast_camera_frame": "camera_optical_frame",
        "fast_imu_frame": "camera_optical_frame",
        "fast_imu_topic": "/anda/replay/imu",
        "fast_imu_to_camera_xyzw": "[0,0,0,1]",
        "reference_geometry": "false",
        "show_hud": "true",
        "camera_height_m": "1.20",
        "camera_pitch_deg": "30.0",
        "camera_roll_deg": "0.0",
        "auto_pitch_estimation": "true",
        "longitud_m": "0.72",
        "grosor_cm": "3.5",
        "separacion_m": "0.42",
        "cantidad": "5",
        "start_dist_m": "0.28",
        "max_range_m": "3.20",
        "adaptive_sizing": "true",
        "mask_timeout_ms": "1200.0",
        "min_floor_ratio": "0.06",
        "strict_mask_clip": "true",
        "subdivide_edges": "4",
        "debug_fps": "8.0",
        "perception_model": "",
        "perception_config_file": "",
        "models_dir": "/workspace/models",
    }

    perception_adaptive = {
        "perception_target_fps": ("10.0", "-1.0", False),
        "perception_input_width": ("256", "0", True),
        "perception_input_height": ("192", "0", True),
        "perception_threads": ("2", "0", False),
        "perception_confidence_threshold": ("0.50", "-1.0", False),
        "perception_floor_confidence_threshold": ("0.58", "-1.0", False),
        "perception_temporal_alpha": ("0.0", "-1.0", False),
        "model_path": ("/workspace/models/segformer-b0-ade20k-int8.onnx", "", True),
    }

    camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory("anda_ar_camera") + "/launch/camera.launch.py"
        ),
        condition=IfCondition(LaunchConfiguration("start_camera")),
        launch_arguments={
            "fps": LaunchConfiguration("fps"),
            "width": LaunchConfiguration("width"),
            "height": LaunchConfiguration("height"),
            "pixel_format": LaunchConfiguration("pixel_format"),
            "camera_info_url": LaunchConfiguration("camera_info_url"),
        }.items(),
    )

    perception_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory("anda_ar_perception") + "/launch/perception.launch.py"
        ),
        launch_arguments={
            "mirror": LaunchConfiguration("mirror"),
            "model_id": LaunchConfiguration("perception_model"),
            "perception_config_file": LaunchConfiguration("perception_config_file"),
            "models_dir": LaunchConfiguration("models_dir"),
            "target_fps": LaunchConfiguration("perception_target_fps"),
            "input_width": LaunchConfiguration("perception_input_width"),
            "input_height": LaunchConfiguration("perception_input_height"),
            "intra_op_threads": LaunchConfiguration("perception_threads"),
            "confidence_threshold": LaunchConfiguration("perception_confidence_threshold"),
            "floor_confidence_threshold": LaunchConfiguration("perception_floor_confidence_threshold"),
            "temporal_alpha": LaunchConfiguration("perception_temporal_alpha"),
            "model_path": LaunchConfiguration("model_path"),
        }.items(),
    )

    v02_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory("anda_ar_v02") + "/launch/anda_v02_node.launch.py"
        ),
        launch_arguments={
            "mirror": LaunchConfiguration("mirror"),
            "fast_pose": LaunchConfiguration("fast_pose"),
            "fast_camera_frame": LaunchConfiguration("fast_camera_frame"),
            "fast_imu_frame": LaunchConfiguration("fast_imu_frame"),
            "fast_imu_topic": LaunchConfiguration("fast_imu_topic"),
            "fast_imu_to_camera_xyzw": LaunchConfiguration("fast_imu_to_camera_xyzw"),
            "reference_geometry": LaunchConfiguration("reference_geometry"),
            "show_hud": LaunchConfiguration("show_hud"),
            "debug_fps": LaunchConfiguration("debug_fps"),
            "camera_height_m": LaunchConfiguration("camera_height_m"),
            "camera_pitch_deg": LaunchConfiguration("camera_pitch_deg"),
            "camera_roll_deg": LaunchConfiguration("camera_roll_deg"),
            "auto_pitch_estimation": LaunchConfiguration("auto_pitch_estimation"),
            "longitud_m": LaunchConfiguration("longitud_m"),
            "grosor_cm": LaunchConfiguration("grosor_cm"),
            "separacion_m": LaunchConfiguration("separacion_m"),
            "cantidad": LaunchConfiguration("cantidad"),
            "start_dist_m": LaunchConfiguration("start_dist_m"),
            "max_range_m": LaunchConfiguration("max_range_m"),
            "adaptive_sizing": LaunchConfiguration("adaptive_sizing"),
            "mask_timeout_ms": LaunchConfiguration("mask_timeout_ms"),
            "min_floor_ratio": LaunchConfiguration("min_floor_ratio"),
            "strict_mask_clip": LaunchConfiguration("strict_mask_clip"),
            "subdivide_edges": LaunchConfiguration("subdivide_edges"),
        }.items(),
    )

    viewer_augmented = Node(
        package="rqt_image_view",
        executable="rqt_image_view",
        name="viewer_augmented",
        arguments=["/anda/image_augmented"],
        condition=IfCondition(LaunchConfiguration("gui")),
        output="screen",
    )

    viewer_debug = Node(
        package="rqt_image_view",
        executable="rqt_image_view",
        name="viewer_debug",
        arguments=["/anda/debug_view"],
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    LaunchConfiguration("gui"),
                    "'.lower() == 'true' and '",
                    LaunchConfiguration("debug"),
                    "'.lower() == 'true'",
                ]
            )
        ),
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument("profile", default_value="pc", choices=list(_PROFILE_OVERRIDES)),
        *(DeclareLaunchArgument(name, default_value=profile_default(name, default))
          for name, default in defaults.items()),
        *(DeclareLaunchArgument(
            name,
            default_value=_config_or_profile_default(name, default, sentinel, also_on_model=on_model),
          )
          for name, (default, sentinel, on_model) in perception_adaptive.items()),
        camera_launch,
        perception_launch,
        v02_launch,
        viewer_augmented,
        viewer_debug,
    ])
