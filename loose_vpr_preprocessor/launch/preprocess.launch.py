import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    arguments = {
        "dataset": "aerialvl",
        "config": PathJoinSubstitution([
            get_package_share_directory("vins_vpr_config"), "preprocessor",
            [LaunchConfiguration("dataset"), ".yaml"]]),
        "satellite_image": "", "output_override": "",
        "repository_root": os.environ.get("VINS_VPR_ROOT", ""),
        "map_database_root": "", "dino_engine": "",
        "superpoint_engine": "", "superpoint_onnx": "",
        "python_executable": os.environ.get("VPR_PYTHON", "python3"),
    }
    node = Node(
        package="loose_vpr_preprocessor", executable="preprocess_satellite.py",
        name="loose_vpr_preprocessor", output="screen",
        prefix=[LaunchConfiguration("python_executable"), " "],
        parameters=[{key: ParameterValue(LaunchConfiguration(key), value_type=str) for key in arguments
                     if key not in ("dataset", "python_executable")}])
    return LaunchDescription([
        *(DeclareLaunchArgument(key, default_value=value)
          for key, value in arguments.items()),
        RegisterEventHandler(OnProcessExit(
            target_action=node, on_exit=[EmitEvent(event=Shutdown())])),
        node,
    ])
