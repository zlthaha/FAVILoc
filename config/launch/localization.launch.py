import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import SetParameter


def _launch(package, filename, arguments):
    path = os.path.join(
        get_package_share_directory(package), "launch", filename
    )
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=arguments.items()
    )


def generate_launch_description():
    config_share = get_package_share_directory("vins_vpr_config")
    config_dir = LaunchConfiguration("config_dir")
    return LaunchDescription([
        DeclareLaunchArgument("dataset", default_value="aerialvl"),
        DeclareLaunchArgument("sequence", default_value="TD01"),
        DeclareLaunchArgument(
            "config_dir",
            default_value=PathJoinSubstitution([
                config_share,
                LaunchConfiguration("dataset"),
                LaunchConfiguration("sequence"),
            ]),
        ),
        DeclareLaunchArgument("python_executable", default_value="python3"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        SetParameter(name="use_sim_time", value=LaunchConfiguration("use_sim_time")),
        DeclareLaunchArgument(
            "tensorrt_library_dir", default_value="/usr/local/cuda/lib64"
        ),
        _launch("loose_vpr_query", "loose_vpr_local_stack.launch.py", {
            "query_config": [config_dir, "/query_config.yaml"],
            "matcher_config": [config_dir, "/matcher_config.yaml"],
            "fusion_config": [config_dir, "/fusion_config.yaml"],
        }),
        _launch("vpr_loose_retrieval", "loose_vpr_retrieval.launch.py", {
            "config": [config_dir, "/vpr_config.yaml"],
            "python_executable": LaunchConfiguration("python_executable"),
            "tensorrt_library_dir": LaunchConfiguration("tensorrt_library_dir"),
        }),
    ])
