"""Launch the LQR node (shortcut for tracking.launch.py controller:=lqr).

Kept so existing commands keep working; all arguments of tracking.launch.py
(platform, path_file, path_relative, laps, description) are passed through:

    ros2 launch tracking_ros lqr.launch.py platform:=car \
        path_file:=$HOME/f1tenth-path-tracking/paths/circle_r1.5m.csv path_relative:=true
"""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([FindPackageShare("tracking_ros"), "launch", "tracking.launch.py"])
                ),
                launch_arguments={"controller": "lqr"}.items(),
            )
        ]
    )
