from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    defaults = {
        "start_camera": "true",
        "fps": "30",
        "width": "640",
        "height": "480",
        "gui": "true",
        "debug": "false",
        "mirror": "false",
        "show_hud": "true",
        "show_axes": "false",
        "fuente_rumbo": "auto",
        "grosor_cm": "6.7",
        "longitud_m": "3.2",
        "separacion_m": "0.64",
        "cantidad": "8",
        "map_timeout_ms": "1500.0",
        "pose_timeout_ms": "350.0",
        "perception_threads": "3",
        "occupancy_render_fps": "8.0",
        "model_path": "/workspace/models/segformer-b0-ade20k-int8.onnx",
        "world_frame": "marker_0",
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
        }.items(),
    )

    pose_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory("anda_ar_pose") + "/launch/aruco_pose.launch.py"
        ),
        launch_arguments={
            "publish_debug_image": LaunchConfiguration("debug"),
            "world_frame": LaunchConfiguration("world_frame"),
        }.items(),
    )

    perception_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory("anda_ar_perception") + "/launch/perception.launch.py"
        ),
        launch_arguments={
            "mirror": LaunchConfiguration("mirror"),
            "intra_op_threads": LaunchConfiguration("perception_threads"),
            "model_path": LaunchConfiguration("model_path"),
        }.items(),
    )

    occupancy_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory("anda_ar_occupancy") + "/launch/occupancy_map.launch.py"
        ),
        launch_arguments={
            "render_fps": LaunchConfiguration("occupancy_render_fps"),
            "world_frame": LaunchConfiguration("world_frame"),
        }.items(),
    )

    v01_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory("anda_ar_system") + "/launch/anda_v01_node.launch.py"
        ),
        launch_arguments={
            "mirror": LaunchConfiguration("mirror"),
            "show_hud": LaunchConfiguration("show_hud"),
            "show_axes": LaunchConfiguration("show_axes"),
            "fuente_rumbo": LaunchConfiguration("fuente_rumbo"),
            "grosor_cm": LaunchConfiguration("grosor_cm"),
            "longitud_m": LaunchConfiguration("longitud_m"),
            "separacion_m": LaunchConfiguration("separacion_m"),
            "cantidad": LaunchConfiguration("cantidad"),
            "map_timeout_ms": LaunchConfiguration("map_timeout_ms"),
            "pose_timeout_ms": LaunchConfiguration("pose_timeout_ms"),
            "world_frame": LaunchConfiguration("world_frame"),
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
        *(DeclareLaunchArgument(name, default_value=default) for name, default in defaults.items()),
        camera_launch,
        pose_launch,
        perception_launch,
        occupancy_launch,
        v01_launch,
        viewer_augmented,
        viewer_debug,
    ])
