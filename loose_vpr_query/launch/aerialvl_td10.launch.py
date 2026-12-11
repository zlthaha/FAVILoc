import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def generate_launch_description():
    default_runtime = os.path.join(
        get_package_share_directory("vins_vpr_config"), "aerialvl", "TD10"
    )
    query_stack = os.path.join(
        get_package_share_directory("loose_vpr_query"),
        "launch", "loose_vpr_local_stack.launch.py",
    )
    retrieval = os.path.join(
        get_package_share_directory("vpr_loose_retrieval"),
        "launch", "loose_vpr_retrieval.launch.py",
    )
    runtime_dir = LaunchConfiguration("runtime_dir")
    return LaunchDescription([
        DeclareLaunchArgument("runtime_dir", default_value=default_runtime),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(query_stack),
            launch_arguments={
                "query_config": PathJoinSubstitution([runtime_dir, "query_config.yaml"]),
                "matcher_config": PathJoinSubstitution([runtime_dir, "matcher_config.yaml"]),
                "fusion_config": PathJoinSubstitution([runtime_dir, "fusion_config.yaml"]),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(retrieval),
            launch_arguments={
                "config": PathJoinSubstitution([runtime_dir, "vpr_config.yaml"]),
            }.items(),
        ),
    ])
