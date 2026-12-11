from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config_file = LaunchConfiguration("config_file")
    republish_compressed = LaunchConfiguration("republish_compressed")
    zhouzhi_launch = PathJoinSubstitution([
        FindPackageShare("vins_estimator"), "launch", "zhouzhi.launch.py"
    ])
    image_topic = "/camera_array/cam0/image_raw"
    return LaunchDescription([
        DeclareLaunchArgument(
            "config_file",
            default_value=PathJoinSubstitution([
                FindPackageShare("vins_vpr_config"), "aerialvl", "TD10",
                "vins_config.yaml",
            ]),
        ),
        DeclareLaunchArgument("republish_compressed", default_value="true"),
        Node(
            package="image_transport",
            executable="republish",
            name="aerialvl_td10_image_republish",
            output="screen",
            arguments=["compressed", "in:=" + image_topic, "raw", "out:=" + image_topic],
            condition=IfCondition(republish_compressed),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(zhouzhi_launch),
            launch_arguments={"config_file": config_file}.items(),
        ),
    ])
