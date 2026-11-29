"""Launch the LQR path-tracking node.

Usage:
    ros2 launch tracking_ros lqr.launch.py                      # simulation (default)
    ros2 launch tracking_ros lqr.launch.py platform:=car        # real car
    ros2 launch tracking_ros lqr.launch.py path_file:=/abs/path/to/centerline.csv
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    platform = LaunchConfiguration("platform")
    path_file = LaunchConfiguration("path_file")

    config = PathJoinSubstitution(
        [FindPackageShare("tracking_ros"), "config", ["lqr_", platform, ".yaml"]]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "platform", default_value="sim", description="sim or car (selects config/lqr_<platform>.yaml)"
            ),
            DeclareLaunchArgument(
                "path_file",
                default_value="",
                description="CSV waypoint file; empty = synthetic path from the config",
            ),
            Node(
                package="tracking_ros",
                executable="lqr_node",
                name="lqr_node",
                output="screen",
                parameters=[config, {"path_file": path_file}],
            ),
        ]
    )
