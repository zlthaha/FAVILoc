from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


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
