from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    udp_host = LaunchConfiguration("udp_host")
    udp_port = LaunchConfiguration("udp_port")

    return LaunchDescription([
        DeclareLaunchArgument("udp_host", default_value="127.0.0.1"),
        DeclareLaunchArgument("udp_port", default_value="19735"),
        Node(
            package="anda_viture_bridge",
            executable="viture_bridge_node",
            name="anda_viture_bridge",
            output="screen",
            parameters=[{
                "udp_host": udp_host,
                "udp_port": udp_port,
            }],
        ),
    ])
