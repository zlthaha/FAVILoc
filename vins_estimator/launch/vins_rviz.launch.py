from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="rviz2",
            executable="rviz2",
            name="rvizvisualisation",
            output="screen",
            arguments=["-d", PathJoinSubstitution([
                FindPackageShare("vins_vpr_config"), "vins_rviz_config.rviz"
            ])],
        ),
    ])
