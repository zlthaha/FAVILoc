import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    config_share = get_package_share_directory("vins_vpr_config")
    estimator_launch = os.path.join(
        get_package_share_directory("vins_estimator"),
        "launch", "zhouzhi.launch.py",
    )
    config_dir = LaunchConfiguration("config_dir")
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
        DeclareLaunchArgument(
            "compressed_image_topic",
            default_value=PythonExpression([
                "'/left_camera/image/compressed' if '", LaunchConfiguration("dataset"),
                "' == 'zhouzhi' else '/camera_array/cam0/image_raw/compressed'",
            ]),
        ),
        DeclareLaunchArgument(
            "raw_image_topic", default_value=PythonExpression([
                "'/left_camera/image' if '", LaunchConfiguration("dataset"),
                "' == 'zhouzhi' else '/camera_array/cam0/image_raw'",
            ])
        ),
        Node(
            package="vins_vpr_config",
            executable="republish_compressed_image.py",
            name="compressed_image_republisher",
            output="screen",
            condition=IfCondition(LaunchConfiguration("republish_compressed")),
            parameters=[{
                "input_topic": LaunchConfiguration("compressed_image_topic"),
                "output_topic": LaunchConfiguration("raw_image_topic"),
            }],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(estimator_launch),
            launch_arguments={
                "config_file": [config_dir, "/vins_config.yaml"],
                "vins_folder": "",
                "fisheye_mask": os.path.join(config_share, "fisheye_mask.jpg"),
            }.items(),
        ),
    ])
