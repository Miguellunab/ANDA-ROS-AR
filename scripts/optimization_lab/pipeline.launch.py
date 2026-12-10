"""Launch del laboratorio. Usa los nodos ANDA y activa el sustituto solo en controles."""

from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from optimization_lab.common import read_json


def create_nodes(context):
    plan = read_json(Path(LaunchConfiguration("plan").perform(context)))
    config = plan["config"]
    nodes = []
    if not plan["inject_mask"]:
        if config["backend"]:
            backend = config["backend"]
            path = Path(get_package_share_directory(backend["package"])) / "launch" / backend["launch"]
            nodes.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                                 launch_arguments=backend.get("arguments", {}).items()))
        elif config.get("opencv_threads"):
            nodes.append(ExecuteProcess(
                cmd=[sys.executable, "-m", "optimization_lab.tracker_node", plan["plan_path"], "--perception",
                     "--ros-args", "--params-file", plan["perception_params"]],
                output="screen",
            ))
        else:
            nodes.append(Node(
                package="anda_ar_perception", executable="perception_node", name="anda_ar_perception", output="screen",
                parameters=[{**config["perception"], "model_path": config["model"]}],
            ))
    if plan["inject_pose"] or plan["custom_tracker"] or config.get("opencv_threads"):
        nodes.append(ExecuteProcess(
            cmd=[sys.executable, "-m", "optimization_lab.tracker_node", plan["plan_path"],
                 "--ros-args", "--params-file", plan["params_path"]],
            output="screen",
        ))
    else:
        nodes.append(Node(
            package="anda_ar_v02", executable="anda_v02_node", name="anda_v02", output="screen",
            parameters=[plan["params_path"]],
        ))
    return nodes


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=create_nodes)])
