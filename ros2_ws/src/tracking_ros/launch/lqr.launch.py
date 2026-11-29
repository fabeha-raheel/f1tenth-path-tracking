"""Launch the LQR path-tracking node.

Usage:
    ros2 launch tracking_ros lqr.launch.py                      # simulation (default)
    ros2 launch tracking_ros lqr.launch.py platform:=car        # real car

    # Test path from paths/, placed at the car's start pose
    ros2 launch tracking_ros lqr.launch.py platform:=car \
        path_file:=$HOME/f1tenth-path-tracking/paths/circle_r1.5m.csv path_relative:=true

    # Track centerline in the map frame
    ros2 launch tracking_ros lqr.launch.py path_file:=/abs/path/to/centerline.csv

    # Two laps, with a note saved in the results summary
    ros2 launch tracking_ros lqr.launch.py platform:=car laps:=2 description:="bench test, wheels off ground"

The launch ends when the run is complete (the node exits after saving results).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    platform = LaunchConfiguration("platform")
    path_file = LaunchConfiguration("path_file")
    path_relative = LaunchConfiguration("path_relative")
    laps = LaunchConfiguration("laps")
    description = LaunchConfiguration("description")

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
                description="CSV waypoint file; empty = synthetic path_type from the config",
            ),
            DeclareLaunchArgument(
                "path_relative",
                default_value="false",
                description="true if path_file is in the car's start frame (e.g. files in paths/)",
            ),
            DeclareLaunchArgument(
                "laps", default_value="1", description="laps of a closed path (circle, figure eight) per run"
            ),
            DeclareLaunchArgument(
                "description", default_value="", description="short note saved with the run results"
            ),
            Node(
                package="tracking_ros",
                executable="lqr_node",
                name="lqr_node",
                output="screen",
                parameters=[
                    config,
                    {
                        "path_file": ParameterValue(path_file, value_type=str),
                        "path_relative": ParameterValue(path_relative, value_type=bool),
                        "laps": ParameterValue(laps, value_type=int),
                        "description": ParameterValue(description, value_type=str),
                        "platform": ParameterValue(platform, value_type=str),
                    },
                ],
                on_exit=Shutdown(reason="run finished"),  # end the launch when the run is done
            ),
        ]
    )
