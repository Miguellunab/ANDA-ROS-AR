from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        "video_device": "/dev/video0",
        "width": "640",
        "height": "480",
        "fps": "15",
        "pixel_format": "YUYV",
        "output_encoding": "rgb8",
        "frame_id": "camera_optical_frame",
        "camera_info_url": "file:///workspace/calibration/webcam.yaml",
    }
    args = {name: LaunchConfiguration(name) for name in defaults}
    driver = Node(
        package="v4l2_camera",
        executable="v4l2_camera_node",
        namespace="camera",
        name="v4l2_camera",
        output="screen",
        parameters=[{
            "video_device": args["video_device"],
            "image_size": ParameterValue(
                ["[", args["width"], ", ", args["height"], "]"], value_type=list[int],
            ),
            "time_per_frame": ParameterValue(
                ["[1, ", args["fps"], "]"], value_type=list[int],
            ),
            "pixel_format": args["pixel_format"],
            "output_encoding": args["output_encoding"],
            "camera_frame_id": args["frame_id"],
            "camera_info_url": ParameterValue(args["camera_info_url"], value_type=str),
            "qos_overrides./camera/image_raw.publisher.history": "keep_last",
            "qos_overrides./camera/image_raw.publisher.depth": 1,
            "qos_overrides./camera/image_raw.publisher.reliability": "best_effort",
        }],
    )
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()),
        RegisterEventHandler(OnProcessExit(
            target_action=driver,
            on_exit=[EmitEvent(event=Shutdown(reason="Terminó el controlador de cámara"))],
        )),
        driver,
    ])
