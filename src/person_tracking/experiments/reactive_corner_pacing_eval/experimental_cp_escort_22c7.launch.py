#!/usr/bin/env python3
"""Independent Gazebo Escort launch for corner-pacing evaluation on airport_22_10_c7.sdf."""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetRemap
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    this_dir = os.path.dirname(os.path.abspath(__file__))
    guard_script = os.path.join(this_dir, "experimental_cp_guard_wrapper.py")

    pkg_nav2 = FindPackageShare("nav2_bringup")
    nav2_launch = PathJoinSubstitution([pkg_nav2, "launch", "bringup_launch.py"])

    return LaunchDescription([
        DeclareLaunchArgument("map"),
        DeclareLaunchArgument("params_file"),
        DeclareLaunchArgument("eval_mode", default_value="reactive_cp"),
        DeclareLaunchArgument("pacing_mode", default_value="existing"),
        DeclareLaunchArgument("d_start", default_value="1.65"),
        DeclareLaunchArgument("d_ramp_span", default_value="0.60"),
        DeclareLaunchArgument("w_thresh", default_value="0.10"),
        DeclareLaunchArgument("w_ramp_span", default_value="0.10"),
        DeclareLaunchArgument("min_scale", default_value="0.25"),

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

        Node(
            package="person_tracking",
            executable="tracking_manager",
            name="escort_tracking_manager",
            output="screen",
            parameters=[{"use_sim_time": True}],
        ),

        ExecuteProcess(
            cmd=[
                "python3", guard_script,
                "--mode", LaunchConfiguration("eval_mode"),
                "--pacing-mode", LaunchConfiguration("pacing_mode"),
                "--d-start", LaunchConfiguration("d_start"),
                "--d-ramp-span", LaunchConfiguration("d_ramp_span"),
                "--w-thresh", LaunchConfiguration("w_thresh"),
                "--w-ramp-span", LaunchConfiguration("w_ramp_span"),
                "--min-scale", LaunchConfiguration("min_scale"),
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
