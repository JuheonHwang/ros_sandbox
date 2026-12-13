"""SLAM (slam_toolbox online_async) + Nav2 navigation stack — IMPLEMENTATION_PLAN.md [O-1].

    ros2 launch dt_navigation navigation.launch.py [use_sim_time:=true] [slam:=true]
        [params_file:=<nav2_params.yaml>] [slam_params_file:=<slam_toolbox_params.yaml>]
        [autostart:=true] [use_composition:=False] [use_respawn:=False] [log_level:=info]

* slam_toolbox is started through its own ``online_async_launch.py``.  On Jazzy
  that file creates a *lifecycle* node and emits configure -> activate itself
  (``autostart:=true``, ``use_lifecycle_manager:=false``); including it (instead
  of a hand-written Node) keeps us correct whichever slam_toolbox release is
  installed.
* Nav2 is started through ``nav2_bringup/launch/navigation_launch.py`` (controller,
  smoother, planner, behavior, bt_navigator, waypoint_follower, velocity_smoother,
  collision_monitor, docking_server [+ route_server on newer 1.3.x] and
  ``lifecycle_manager_navigation``).  No AMCL / map_server: slam_toolbox provides
  ``map -> odom`` and ``/map``.  Costmaps wait for the ``map -> base_footprint``
  TF on activation, so both stacks can start together (as nav2_bringup's own
  ``slam:=True`` bringup does).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg = get_package_share_directory("dt_navigation")
    slam_pkg = get_package_share_directory("slam_toolbox")
    nav2_pkg = get_package_share_directory("nav2_bringup")

    use_sim_time = LaunchConfiguration("use_sim_time")
    slam = LaunchConfiguration("slam")
    params_file = LaunchConfiguration("params_file")
    slam_params_file = LaunchConfiguration("slam_params_file")
    autostart = LaunchConfiguration("autostart")
    use_composition = LaunchConfiguration("use_composition")
    use_respawn = LaunchConfiguration("use_respawn")
    log_level = LaunchConfiguration("log_level")

    args = [
        DeclareLaunchArgument("use_sim_time", default_value="true",
                              description="Use the Gazebo /clock"),
        DeclareLaunchArgument("slam", default_value="true",
                              description="Start slam_toolbox (online_async)"),
        DeclareLaunchArgument("params_file",
                              default_value=os.path.join(pkg, "config", "nav2_params.yaml"),
                              description="Nav2 parameter file"),
        DeclareLaunchArgument("slam_params_file",
                              default_value=os.path.join(pkg, "config",
                                                         "slam_toolbox_params.yaml"),
                              description="slam_toolbox parameter file"),
        DeclareLaunchArgument("autostart", default_value="true",
                              description="Configure/activate the lifecycle nodes automatically"),
        DeclareLaunchArgument("use_composition", default_value="False",
                              description="Nav2: load nodes into a component container"),
        DeclareLaunchArgument("use_respawn", default_value="False",
                              description="Nav2: respawn crashed nodes (no composition)"),
        DeclareLaunchArgument("log_level", default_value="info", description="Nav2 log level"),
    ]

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_pkg, "launch", "online_async_launch.py")),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "slam_params_file": slam_params_file,
            "autostart": autostart,
            "use_lifecycle_manager": "false",
        }.items(),
        condition=IfCondition(slam),
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_pkg, "launch", "navigation_launch.py")),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "params_file": params_file,
            "autostart": autostart,
            "use_composition": use_composition,
            "use_respawn": use_respawn,
            "log_level": log_level,
        }.items(),
    )

    return LaunchDescription(args + [
        LogInfo(msg=["dt_navigation: slam_toolbox (", slam, ") + Nav2, params ", params_file]),
        slam_launch,
        nav2_launch,
    ])
