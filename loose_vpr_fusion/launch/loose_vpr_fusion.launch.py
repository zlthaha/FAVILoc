import os
import runpy
import re

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


_PACKAGE_FIND = re.compile(r"\$\(find\s+([^)]+)\)")


def _resolve(value):
    if isinstance(value, str):
        value = _PACKAGE_FIND.sub(
            lambda match: get_package_share_directory(match.group(1).strip()),
            value,
        )
        return os.path.normpath(value) if value.startswith("/") else value
    if isinstance(value, list):
        return [_resolve(item) for item in value]
    if isinstance(value, dict):
        return {key: _resolve(item) for key, item in value.items()}
    return value


def _load_parameters(context):
    config_path = os.path.expanduser(LaunchConfiguration("config").perform(context))
    helper = os.path.join(get_package_share_directory("vins_vpr_config"),
                          "scripts", "prepare_outputs.py")
    config_path = runpy.run_path(helper)["module_input"](config_path)
    with open(config_path, "r", encoding="utf-8") as stream:
        parameters = yaml.safe_load(stream) or {}
    if not isinstance(parameters, dict):
        raise ValueError("fusion parameter YAML must contain a flat mapping")
    parameters = {key: _resolve(value) for key, value in parameters.items()}
    parameters["use_sim_time"] = (
        LaunchConfiguration("use_sim_time").perform(context).lower()
        in ("1", "true", "yes", "on")
    )
    return [Node(
        package="loose_vpr_fusion",
        executable="loose_vpr_fusion_node",
        name="loose_vpr_fusion",
        output="screen",
        parameters=[parameters],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        OpaqueFunction(function=_load_parameters),
    ])
