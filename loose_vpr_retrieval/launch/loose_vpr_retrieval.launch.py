import os
import runpy

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node

from vpr_loose_retrieval.launch_config import load_flat_parameter_yaml


def _launch_node(context):
    config_path = LaunchConfiguration("config").perform(context)
    helper = os.path.join(get_package_share_directory("vins_vpr_config"),
                          "scripts", "prepare_outputs.py")
    config_path = runpy.run_path(helper)["module_input"](config_path)
    parameters = load_flat_parameter_yaml(config_path)
    return [Node(
        package="vpr_loose_retrieval",
        executable="loose_vpr_retrieval_node.py",
        name="loose_vpr_retrieval",
        output="screen",
        prefix=[LaunchConfiguration("python_executable"), " "],
        parameters=[parameters],
    )]


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory("vins_vpr_config"),
        "zhouzhi", "Zhouzhi01", "vpr_config.yaml",
    )
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_config),
        DeclareLaunchArgument(
            "tensorrt_library_dir", default_value="/usr/local/cuda/lib64",
        ),
        DeclareLaunchArgument("python_executable", default_value="python3"),
        SetEnvironmentVariable(
            "LD_LIBRARY_PATH",
            [
                LaunchConfiguration("tensorrt_library_dir"),
                TextSubstitution(text=":"),
                TextSubstitution(text="/usr/local/cuda/lib64:"),
                EnvironmentVariable("LD_LIBRARY_PATH", default_value=""),
            ],
        ),
        OpaqueFunction(function=_launch_node),
    ])
