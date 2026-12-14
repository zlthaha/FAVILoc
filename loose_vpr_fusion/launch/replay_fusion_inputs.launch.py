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


def _launch_nodes(context):
    config_path = os.path.expanduser(LaunchConfiguration("config").perform(context))
    helper = os.path.join(get_package_share_directory("vins_vpr_config"),
                          "scripts", "prepare_outputs.py")
    config_path = runpy.run_path(helper)["module_input"](config_path)
    with open(config_path, "r", encoding="utf-8") as stream:
        parameters = yaml.safe_load(stream) or {}
    if not isinstance(parameters, dict):
        raise ValueError("fusion parameter YAML must contain a flat mapping")

    output_dir = LaunchConfiguration("output_dir").perform(context)
    if not output_dir or not os.path.isdir(output_dir):
        raise ValueError(
            "output_dir must be an existing directory: {}".format(output_dir)
        )
    parameters = {key: _resolve(value) for key, value in parameters.items()}
    parameters.update({
        "use_sim_time": (
            LaunchConfiguration("use_sim_time").perform(context).lower()
            in ("1", "true", "yes", "on")
        ),
        "fused_result_file": os.path.join(output_dir, "fusion_public.txt"),
        "internal_result_file": os.path.join(output_dir, "fusion_internal.txt"),
        "diagnostics_file": os.path.join(output_dir, "fusion_diagnostics.tsv"),
    })
    factor_sigma = float(
        LaunchConfiguration("pose_graph_factor_sigma_m").perform(context)
    )
    if factor_sigma >= 0.0:
        parameters["pose_graph_factor_sigma_m"] = factor_sigma
    audit_enabled = (
        LaunchConfiguration("pose_graph_optimization_audit_enabled")
        .perform(context)
        .lower()
        in ("1", "true", "yes", "on")
    )
    if audit_enabled:
        parameters.update({
            "pose_graph_optimization_audit_file": os.path.join(
                output_dir, "pose_graph_optimization_audit.tsv"
            ),
            "pose_graph_optimization_audit_start_sec": float(
                LaunchConfiguration(
                    "pose_graph_optimization_audit_start_sec"
                ).perform(context)
            ),
            "pose_graph_optimization_audit_end_sec": float(
                LaunchConfiguration(
                    "pose_graph_optimization_audit_end_sec"
                ).perform(context)
            ),
        })
    bag = LaunchConfiguration("bag").perform(context)
    rate = LaunchConfiguration("rate").perform(context)
    startup_delay = LaunchConfiguration("startup_delay_sec").perform(context)
    drain = LaunchConfiguration("drain_sec").perform(context)
    return [
        Node(
            package="loose_vpr_fusion",
            executable="loose_vpr_fusion_node",
            name="loose_vpr_fusion",
            output="screen",
            parameters=[parameters],
        ),
        Node(
            package="loose_vpr_fusion",
            executable="replay_fusion_inputs.py",
            name="fixed_fusion_input_replay",
            output="screen",
            arguments=[
                "--bag", bag,
                "--rate", rate,
                "--startup-delay-sec", startup_delay,
                "--drain-sec", drain,
            ],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("bag"),
        DeclareLaunchArgument("config"),
        DeclareLaunchArgument("output_dir"),
        DeclareLaunchArgument("rate", default_value="1.0"),
        DeclareLaunchArgument("startup_delay_sec", default_value="1.0"),
        DeclareLaunchArgument("drain_sec", default_value="3.0"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("pose_graph_factor_sigma_m", default_value="-1.0"),
        DeclareLaunchArgument(
            "pose_graph_optimization_audit_enabled", default_value="false"
        ),
        DeclareLaunchArgument(
            "pose_graph_optimization_audit_start_sec", default_value="0.0"
        ),
        DeclareLaunchArgument(
            "pose_graph_optimization_audit_end_sec", default_value="0.0"
        ),
        OpaqueFunction(function=_launch_nodes),
    ])
