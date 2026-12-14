import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    launch = os.path.join(get_package_share_directory("vins_vpr_config"),
                          "launch", "localization.launch.py")
    return LaunchDescription([
        DeclareLaunchArgument("runtime_dir", default_value=""),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(launch), launch_arguments={
            "dataset": "aerialvl", "sequence": "TD10",
            "config_dir": LaunchConfiguration("runtime_dir"),
        }.items()),
    ])
