import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _include(package, launch_file, arguments):
    path = os.path.join(get_package_share_directory(package), "launch", launch_file)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=arguments.items()
    )


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("query_config"),
        DeclareLaunchArgument("matcher_config"),
        DeclareLaunchArgument("fusion_config"),
        _include("loose_vpr_query", "loose_vpr_query.launch.py", {
            "config": LaunchConfiguration("query_config"),
        }),
        _include("loose_vpr_matcher", "loose_vpr_matcher.launch.py", {
            "config": LaunchConfiguration("matcher_config"),
        }),
        _include("loose_vpr_fusion", "loose_vpr_fusion.launch.py", {
            "config": LaunchConfiguration("fusion_config"),
        }),
    ])
