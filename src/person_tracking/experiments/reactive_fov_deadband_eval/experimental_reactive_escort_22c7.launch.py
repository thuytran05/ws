#!/usr/bin/env python3
"""Independent Gazebo Escort launch mirroring escort_navigation_real.launch.py (is_sim=True)
and predictive_fov_gazebo_map_eval/experimental_escort_22c7.launch.py for fair comparison
of reactive deadband configs vs PRED_OFF, PRED_LEGACY, and PRED_NEW on airport_22_10_c7.sdf."""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetRemap
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    this_dir = os.path.dirname(os.path.abspath(__file__))
    guard_script = os.path.join(this_dir, "experimental_reactive_guard_wrapper.py")

    pkg_nav2 = FindPackageShare("nav2_bringup")
    nav2_launch = PathJoinSubstitution([pkg_nav2, "launch", "bringup_launch.py"])

    return LaunchDescription([
        DeclareLaunchArgument("map"),
        DeclareLaunchArgument("params_file"),
        DeclareLaunchArgument("eval_mode", default_value="reactive"),
        DeclareLaunchArgument("trim_law", default_value="continuous"),
        DeclareLaunchArgument("deadband", default_value="0.30"),
        DeclareLaunchArgument("trim_kp", default_value="0.35"),
        DeclareLaunchArgument("trim_angular_max", default_value="0.20"),
        DeclareLaunchArgument("near_edge_threshold", default_value="0.70"),
        DeclareLaunchArgument("near_edge_linear_scale", default_value="0.50"),
        DeclareLaunchArgument("w1", default_value="0.15"),
        DeclareLaunchArgument("w2", default_value="0.50"),
        DeclareLaunchArgument("w3", default_value="0.35"),

        # 1. Production Nav2 MPPI Omni + Collision Monitor stack (sole /cmd_vel publisher)
        GroupAction(actions=[
            SetRemap(src="docking_server:cmd_vel", dst="/cmd_vel_docking"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(nav2_launch),
                launch_arguments={
                    "map": LaunchConfiguration("map"),
                    "use_sim_time": "true",
                    "params_file": LaunchConfiguration("params_file"),
                    "autostart": "true",
                }.items(),
            ),
        ]),

        # 2. Production Escort Tracking Manager
        Node(
            package="person_tracking",
            executable="tracking_manager",
            name="escort_tracking_manager",
            output="screen",
            parameters=[{"use_sim_time": True}],
        ),

        # 3. Experimental Reactive/Baseline Velocity Guard Wrapper (exact real-robot limits)
        ExecuteProcess(
            cmd=[
                "python3", guard_script,
                "--mode", LaunchConfiguration("eval_mode"),
                "--trim-law", LaunchConfiguration("trim_law"),
                "--deadband", LaunchConfiguration("deadband"),
                "--trim-kp", LaunchConfiguration("trim_kp"),
                "--trim-angular-max", LaunchConfiguration("trim_angular_max"),
                "--near-edge-threshold", LaunchConfiguration("near_edge_threshold"),
                "--near-edge-linear-scale", LaunchConfiguration("near_edge_linear_scale"),
                "--w1", LaunchConfiguration("w1"),
                "--w2", LaunchConfiguration("w2"),
                "--w3", LaunchConfiguration("w3"),
                "--ros-args",
                "-p", "use_sim_time:=true",
                "-p", "cmd_vel_in_topic:=/cmd_vel_smoothed",
                "-p", "cmd_vel_out_topic:=/tracking/cmd_vel_guarded",
                "-p", "session_state_topic:=/tracking/session_state",
                "-p", "observation_topic:=/tracking/observation",
                "-p", "max_linear_x:=0.30",
                "-p", "max_linear_y:=0.20",
                "-p", "allow_lateral_y:=true",
                "-p", "max_angular_z:=0.20",
                "-p", "camera_hfov_deg:=60.0",
                "-p", "camera_x_offset:=0.20",
            ],
            output="screen",
        ),

        # 4. Production Escort Velocity Watchdog (independent 20 Hz active zeroing)
        Node(
            package="person_tracking",
            executable="velocity_watchdog",
            name="escort_velocity_watchdog",
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "cmd_vel_in_topic": "/tracking/cmd_vel_guarded",
                "cmd_vel_out_topic": "/tracking/cmd_vel_watchdog",
                "timeout_sec": 0.15,
                "control_rate_hz": 20.0,
                "max_linear_x": 0.30,
                "max_linear_y": 0.20,
                "max_angular_z": 0.20,
            }],
        ),
    ])
