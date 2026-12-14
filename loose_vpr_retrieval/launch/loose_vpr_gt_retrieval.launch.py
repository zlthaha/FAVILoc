import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from vpr_loose_retrieval.launch_config import load_flat_parameter_yaml


def _launch_node(context):
    config_path = LaunchConfiguration("config").perform(context)
    parameters = load_flat_parameter_yaml(config_path)
    return [Node(
        package="vpr_loose_retrieval",
        executable="loose_vpr_gt_retrieval_node.py",
        name="loose_vpr_gt_retrieval",
        output="screen",
        parameters=[parameters],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config"),
        OpaqueFunction(function=_launch_node),
    ])
