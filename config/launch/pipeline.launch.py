import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import SetParameter


def _include(filename, arguments):
    path = os.path.join(
        get_package_share_directory("vins_vpr_config"), "launch", filename
    )
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=arguments.items()
    )


def generate_launch_description():
    config_share = get_package_share_directory("vins_vpr_config")
    config_dir = LaunchConfiguration("config_dir")
    common = {
        "dataset": LaunchConfiguration("dataset"),
        "sequence": LaunchConfiguration("sequence"),
        "config_dir": config_dir,
    }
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
        DeclareLaunchArgument(
            "republish_compressed",
            default_value=PythonExpression([
                "'", LaunchConfiguration("dataset"), "' == 'aerialvl'"
            ]),
        ),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        SetParameter(name="use_sim_time", value=LaunchConfiguration("use_sim_time")),
        DeclareLaunchArgument("python_executable", default_value="python3"),
        DeclareLaunchArgument(
            "tensorrt_library_dir", default_value="/usr/local/cuda/lib64"
        ),
        _include("vio.launch.py", {
            **common,
            "republish_compressed": LaunchConfiguration("republish_compressed"),
            "use_sim_time": LaunchConfiguration("use_sim_time"),
        }),
        _include("localization.launch.py", {
            **common,
            "python_executable": LaunchConfiguration("python_executable"),
            "tensorrt_library_dir": LaunchConfiguration("tensorrt_library_dir"),
            "use_sim_time": LaunchConfiguration("use_sim_time"),
        }),
    ])
