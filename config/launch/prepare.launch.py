"""Expand one profile before launching individual ROS 2 packages."""
from pathlib import Path
import runpy

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetLaunchConfiguration
from launch.substitutions import LaunchConfiguration


def _prepare(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    if value("config_dir"):
        return []
    share = Path(get_package_share_directory("vins_vpr_config"))
    helper = runpy.run_path(str(share / "scripts/prepare_outputs.py"))
    detailed = value("record_diagnostics").lower()
    if detailed not in {"true", "false", "0", "1"}:
        raise ValueError("record_diagnostics must be true or false")
    folder = helper["launch_snapshot"](
        value("dataset"), value("sequence"), value("run_dir"), value("map"),
        value("weights"), value("override"), detailed in {"true", "1"})
    print("FAVILoc configuration:", folder)
    return [SetLaunchConfiguration("config_dir", str(folder))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("dataset", default_value="aerialvl"),
        DeclareLaunchArgument("sequence", default_value="TD01"),
        DeclareLaunchArgument("config_dir", default_value=""),
        DeclareLaunchArgument("run_dir", default_value=""),
        DeclareLaunchArgument("map", default_value=""),
        DeclareLaunchArgument("weights", default_value=""),
        DeclareLaunchArgument("override", default_value=""),
        DeclareLaunchArgument("record_diagnostics", default_value="false"),
        OpaqueFunction(function=_prepare),
    ])
