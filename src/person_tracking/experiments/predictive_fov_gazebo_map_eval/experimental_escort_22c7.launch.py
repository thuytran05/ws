#!/usr/bin/env python3
"""Independent Gazebo Escort launch mirroring escort_navigation_real.launch.py (is_sim=True)
for fair comparison of PRED_OFF, PRED_LEGACY, PRED_NEW (0.15,0.50,0.35), and PRED_CURRENT_ONLY
on the full 22_10_c7 Gazebo World without modifying any production file."""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetRemap
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    this_dir = os.path.dirname(os.path.abspath(__file__))
    guard_script = os.path.join(this_dir, "experimental_guard_wrapper.py")

    pkg_nav2 = FindPackageShare("nav2_bringup")
    nav2_launch = PathJoinSubstitution([pkg_nav2, "launch", "bringup_launch.py"])

    map_path = LaunchConfiguration("map")
    params_file = LaunchConfiguration("params_file")
    eval_mode = LaunchConfiguration("eval_mode")
    w1 = LaunchConfiguration("w1")
    w2 = LaunchConfiguration("w2")
    w3 = LaunchConfiguration("w3")

    return LaunchDescription([
        DeclareLaunchArgument("map"),
        DeclareLaunchArgument("params_file"),
        DeclareLaunchArgument("eval_mode", default_value="pred_new"),
        DeclareLaunchArgument("w1", default_value="0.15"),
        DeclareLaunchArgument("w2", default_value="0.50"),
        DeclareLaunchArgument("w3", default_value="0.35"),

        # 1. Production Nav2 MPPI Omni + Collision Monitor stack (with docking_server remap)
        GroupAction(actions=[
            SetRemap(src="docking_server:cmd_vel", dst="/cmd_vel_docking"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(nav2_launch),
                launch_arguments={
                    "map": map_path,
                    "use_sim_time": "true",
                    "params_file": params_file,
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

        # 3. Experimental Velocity Guard Wrapper (exact real-robot limits 0.30/0.20/0.20)
        ExecuteProcess(
            cmd=[
                "python3", guard_script,
                "--mode", eval_mode,
                "--w1", w1, "--w2", w2, "--w3", w3,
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
