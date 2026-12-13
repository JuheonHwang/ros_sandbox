"""Autonomous exploration: navigation.launch.py + explore_lite + exploration_monitor.

    ros2 launch dt_navigation exploration.launch.py [use_sim_time:=true] [explore:=true]
        [monitor:=<explore>] [finalize_on_complete:=true] [params_file:=...]
        [slam_params_file:=...] [explore_params_file:=...] [nav2_ready_timeout:=0.0]
        [idle_timeout_sec:=20.0] [log_level:=info]

Sequencing (no blind sleep): a one-shot ``exploration_monitor.py --wait-for-nav2``
process ("nav2_ready_gate") polls ``/lifecycle_manager_navigation/is_active``,
the ``map -> base_footprint`` TF and ``/map``; when it exits with code 0 the
explore_lite node (``explore_lite``/``explore``, node name ``explore_node``) and
the ``exploration_monitor`` node are started.  A non-zero exit (timeout or
Ctrl-C) starts nothing.  Both nodes are also robust to starting early
(explore_lite waits for the map, TF and the action server; the monitor never
declares completion before the map arrives and its grace period passes).

``explore:=false`` brings up SLAM + Nav2 only (``monitor`` defaults to ``explore``),
e.g. for manual goals / teleop.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory("dt_navigation")

    use_sim_time = LaunchConfiguration("use_sim_time")
    explore = LaunchConfiguration("explore")
    monitor = LaunchConfiguration("monitor")
    finalize_on_complete = LaunchConfiguration("finalize_on_complete")
    explore_params_file = LaunchConfiguration("explore_params_file")
    nav2_ready_timeout = LaunchConfiguration("nav2_ready_timeout")
    idle_timeout_sec = LaunchConfiguration("idle_timeout_sec")
    sim_time_param = {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}

    args = [
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("explore", default_value="true",
                              description="Start explore_lite after Nav2 is active"),
        # Defaults to `explore`: without explore_lite the monitor would see "no goal +
        # stationary" during manual driving and finalize the capture session by itself.
        DeclareLaunchArgument("monitor", default_value=explore,
                              description="Start exploration_monitor (/exploration/complete); "
                                          "defaults to the value of `explore`"),
        DeclareLaunchArgument("finalize_on_complete", default_value="true",
                              description="Monitor calls /keyframe_capture/finalize on completion"),
        DeclareLaunchArgument("explore_params_file",
                              default_value=os.path.join(pkg, "config", "explore_params.yaml")),
        DeclareLaunchArgument("params_file",
                              default_value=os.path.join(pkg, "config", "nav2_params.yaml")),
        DeclareLaunchArgument("slam_params_file",
                              default_value=os.path.join(pkg, "config",
                                                         "slam_toolbox_params.yaml")),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument("log_level", default_value="info"),
        DeclareLaunchArgument("nav2_ready_timeout", default_value="0.0",
                              description="Gate timeout in wall seconds (0 = wait forever)"),
        DeclareLaunchArgument("idle_timeout_sec", default_value="20.0",
                              description="Monitor fallback: idle seconds before 'complete'"),
    ]

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, "launch", "navigation.launch.py")),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "params_file": LaunchConfiguration("params_file"),
            "slam_params_file": LaunchConfiguration("slam_params_file"),
            "autostart": LaunchConfiguration("autostart"),
            "log_level": LaunchConfiguration("log_level"),
        }.items(),
    )

    gate = Node(
        package="dt_navigation",
        executable="exploration_monitor.py",
        name="nav2_ready_gate",
        arguments=["--wait-for-nav2", "--timeout", nav2_ready_timeout],
        parameters=[sim_time_param],
        output="screen",
    )

    explore_node = Node(
        package="explore_lite",
        executable="explore",
        name="explore_node",
        parameters=[explore_params_file, sim_time_param],
        output="screen",
        condition=IfCondition(explore),
    )

    monitor_node = Node(
        package="dt_navigation",
        executable="exploration_monitor.py",
        name="exploration_monitor",
        parameters=[sim_time_param, {
            "call_finalize": ParameterValue(finalize_on_complete, value_type=bool),
            "idle_timeout_sec": ParameterValue(idle_timeout_sec, value_type=float),
        }],
        output="screen",
        condition=IfCondition(monitor),
    )

    def _after_gate(event, _context):
        if event.returncode == 0:
            return [LogInfo(msg="dt_navigation: Nav2 ready -> starting explore_lite + monitor"),
                    explore_node, monitor_node]
        return [LogInfo(msg=f"dt_navigation: nav2_ready_gate exited with {event.returncode}; "
                            "explore_lite / exploration_monitor not started")]

    return LaunchDescription(args + [
        navigation,
        gate,
        RegisterEventHandler(OnProcessExit(target_action=gate, on_exit=_after_gate)),
    ])
