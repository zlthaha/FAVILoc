from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config_file = LaunchConfiguration("config_file")
    vins_folder = LaunchConfiguration("vins_folder")
    fisheye_mask = LaunchConfiguration("fisheye_mask")
    feature_tracker_launch = PathJoinSubstitution([
        FindPackageShare("feature_tracker"), "launch", "feature_tracker.launch.py"
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            "config_file",
            default_value=PathJoinSubstitution([
                FindPackageShare("vins_vpr_config"), "zhouzhi", "Zhouzhi01",
                "vins_config.yaml",
            ]),
        ),
        DeclareLaunchArgument("vins_folder", default_value=""),
        DeclareLaunchArgument(
            "fisheye_mask",
            default_value=PathJoinSubstitution([
                FindPackageShare("vins_vpr_config"), "fisheye_mask.jpg"
            ]),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(feature_tracker_launch),
            launch_arguments={
                "config_file": config_file,
                "vins_folder": vins_folder,
                "fisheye_mask": fisheye_mask,
            }.items(),
        ),
        Node(
            package="vins_estimator",
            executable="vins_estimator",
            name="vins_estimator",
            output="screen",
            parameters=[{
                "config_file": config_file,
            }],
        ),
    ])
