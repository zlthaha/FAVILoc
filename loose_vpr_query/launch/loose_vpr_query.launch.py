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


def _load_parameters(context):
    config_path = os.path.expanduser(LaunchConfiguration("config").perform(context))
    helper = os.path.join(get_package_share_directory("vins_vpr_config"),
                          "scripts", "prepare_outputs.py")
    config_path = runpy.run_path(helper)["module_input"](config_path)
    with open(config_path, "r") as stream:
        parameters = yaml.safe_load(stream) or {}
    if not isinstance(parameters, dict):
        raise ValueError("query parameter YAML must contain a flat mapping")

    def resolve(value):
        if isinstance(value, str):
            value = _PACKAGE_FIND.sub(
                lambda match: get_package_share_directory(match.group(1).strip()),
                value,
            )
            return os.path.normpath(value) if value.startswith("/") else value
        if isinstance(value, list):
            return [resolve(item) for item in value]
        if isinstance(value, dict):
            return {key: resolve(item) for key, item in value.items()}
        return value

    return [Node(
        package="loose_vpr_query",
        executable="loose_vpr_query_node",
        name="loose_vpr_query",
        output="screen",
        parameters=[{key: resolve(value) for key, value in parameters.items()}],
    )]


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory("vins_vpr_config"),
        "zhouzhi", "Zhouzhi01", "query_config.yaml",
    )
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_config),
        OpaqueFunction(function=_load_parameters),
    ])
