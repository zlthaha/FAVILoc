import os
import runpy

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction, SetLaunchConfiguration, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _resolve_calibration(context):
    script = os.path.join(get_package_share_directory("vins_vpr_config"),
                          "scripts", "prepare_outputs.py")
    path = LaunchConfiguration("config_file").perform(context)
    resolved = runpy.run_path(script)["module_input"](path)
    return [SetLaunchConfiguration("config_file", resolved)]


def generate_launch_description():
    config_share = FindPackageShare("vins_vpr_config")
    config_file = LaunchConfiguration("config_file")
    vins_folder = LaunchConfiguration("vins_folder")
    fisheye_mask = LaunchConfiguration("fisheye_mask")

    return LaunchDescription([
        DeclareLaunchArgument(
            "config_file",
            default_value=PathJoinSubstitution([
                config_share, "aerialvl", "TD01", "vins_config.yaml"
            ]),
            description="Camera and feature-tracker calibration YAML",
        ),
        DeclareLaunchArgument(
            "vins_folder",
            default_value="",
            description="Legacy VINS config root, used to derive the default fisheye mask",
        ),
        DeclareLaunchArgument(
            "fisheye_mask",
            default_value=PathJoinSubstitution([config_share, "fisheye_mask.jpg"]),
            description="Fisheye mask image path",
        ),
        OpaqueFunction(function=_resolve_calibration),
        Node(
            package="feature_tracker",
            executable="feature_tracker",
            name="feature_tracker",
            output="screen",
            parameters=[{
                "config_file": config_file,
                "vins_folder": vins_folder,
                "fisheye_mask": fisheye_mask,
            }],
        ),
    ])
