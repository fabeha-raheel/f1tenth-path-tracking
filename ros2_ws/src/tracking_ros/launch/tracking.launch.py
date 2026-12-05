"""Launch a path-tracking controller node (LQR, LQG, pure pursuit or Stanley).

Parameters are loaded from config/<platform>.yaml (topics, vehicle, run
settings), then config/<controller>.yaml (controller gains), then the launch
arguments below.

Usage:
    # Simulation (default platform), synthetic path from config/sim.yaml
    ros2 launch tracking_ros tracking.launch.py controller:=pure_pursuit

    # Car, test path from paths/ placed at the car's start pose
    ros2 launch tracking_ros tracking.launch.py controller:=stanley platform:=car \
        path_file:=$HOME/f1tenth-path-tracking/paths/circle_r1.5m.csv path_relative:=true

    # Two laps, with a note saved in the results summary
    ros2 launch tracking_ros tracking.launch.py controller:=lqr platform:=car laps:=2 \
        description:="bench test, wheels off ground"

    # Experiment-style run (as used by the experiments/run_*_tests.py scripts)
    ros2 launch tracking_ros tracking.launch.py controller:=lqg platform:=car \
        path_file:=$HOME/f1tenth-path-tracking/paths/circle_r1.0m.csv path_relative:=true laps:=2 \
        target_speed:=1.0 results_dir:=$HOME/f1tenth-path-tracking/results/campaign/DBM_LQG/Circle \
        run_name:=DBM_LQG_Circle_Vx_1.0mps

The launch ends when the run is complete (the node exits after saving results).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

CONTROLLERS = ("lqr", "lqg", "pure_pursuit", "stanley")


def _node(context, *args, **kwargs):
    controller = LaunchConfiguration("controller").perform(context)
    if controller not in CONTROLLERS:
        raise RuntimeError(f"controller must be one of {CONTROLLERS}, got '{controller}'")
    platform = LaunchConfiguration("platform")
    share = FindPackageShare("tracking_ros")
    # Optional overrides: only passed to the node when given (otherwise the YAML value is used)
    optional = {}
    for name, typ in (("target_speed", float), ("run_name", str), ("results_dir", str)):
        value = LaunchConfiguration(name).perform(context).strip()
        if value:
            optional[name] = typ(value)
    return [
        Node(
            package="tracking_ros",
            executable=f"{controller}_node",
            name=f"{controller}_node",
            output="screen",
            parameters=[
                PathJoinSubstitution([share, "config", [platform, ".yaml"]]),
                PathJoinSubstitution([share, "config", f"{controller}.yaml"]),
                {
                    "platform": ParameterValue(platform, value_type=str),
                    "path_file": ParameterValue(LaunchConfiguration("path_file"), value_type=str),
                    "path_relative": ParameterValue(LaunchConfiguration("path_relative"), value_type=bool),
                    "laps": ParameterValue(LaunchConfiguration("laps"), value_type=int),
                    "description": ParameterValue(LaunchConfiguration("description"), value_type=str),
                    **optional,
                },
            ],
            on_exit=Shutdown(reason="run finished"),  # end the launch when the run is done
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "controller", default_value="lqr", description="lqr, lqg, pure_pursuit or stanley"
            ),
            DeclareLaunchArgument(
                "platform", default_value="sim", description="sim or car (selects config/<platform>.yaml)"
            ),
            DeclareLaunchArgument(
                "path_file", default_value="",
                description="CSV waypoint file (absolute path); empty = synthetic path_type from the config",
            ),
            DeclareLaunchArgument(
                "path_relative", default_value="false",
                description="true if path_file is in the car's start frame (e.g. files in paths/)",
            ),
            DeclareLaunchArgument(
                "laps", default_value="1", description="laps of a closed path (circle, figure eight) per run"
            ),
            DeclareLaunchArgument(
                "description", default_value="", description="short note saved with the run results"
            ),
            DeclareLaunchArgument(
                "target_speed", default_value="", description="speed [m/s]; empty = target_speed from the config"
            ),
            DeclareLaunchArgument(
                "run_name", default_value="", description="run folder / file prefix; empty = <time>_<controller>_<path>"
            ),
            DeclareLaunchArgument(
                "results_dir", default_value="", description="parent folder of the run; empty = <repository>/results"
            ),
            OpaqueFunction(function=_node),
        ]
    )
