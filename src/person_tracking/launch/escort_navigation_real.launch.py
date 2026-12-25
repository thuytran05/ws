# Copyright (c) 2026 Airport Robot Escort Project
# Phase 11 Real Robot Hardware Escort Navigation Launch
# Chained Pipeline:
# Nav2 smoother -> /cmd_vel_smoothed -> Velocity Guard -> /tracking/cmd_vel_guarded
#   -> Velocity Watchdog -> /tracking/cmd_vel_watchdog -> Collision Monitor -> /cmd_vel -> Base Firmware

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetRemap
from launch_ros.descriptions import ParameterFile
from launch_ros.substitutions import FindPackageShare
from launch.conditions import IfCondition
from nav2_common.launch import RewrittenYaml


def setup_escort_navigation(context, *args, **kwargs):
    pkg_tracking = FindPackageShare('person_tracking')
    pkg_linorobot2_nav = FindPackageShare('linorobot2_navigation')
    pkg_nav2_bringup = FindPackageShare('nav2_bringup')

    nav2_launch_path = PathJoinSubstitution([pkg_nav2_bringup, 'launch', 'bringup_launch.py'])
    nav2_loc_launch_path = PathJoinSubstitution([pkg_nav2_bringup, 'launch', 'localization_launch.py'])
    nav2_nav_launch_path = PathJoinSubstitution([pkg_nav2_bringup, 'launch', 'navigation_launch.py'])
    default_test_map_path = PathJoinSubstitution([pkg_linorobot2_nav, 'maps', 'turtlebot3_world.yaml'])
    guard_nav_params_path = PathJoinSubstitution([pkg_tracking, 'config', 'navigation_guard.yaml'])

    use_sim_time_str = LaunchConfiguration('use_sim_time').perform(context).lower()
    is_sim = use_sim_time_str in ('true', '1')

    map_str = LaunchConfiguration('map').perform(context).strip()
    params_file = LaunchConfiguration('params_file')
    enable_watchdog = LaunchConfiguration('enable_watchdog')
    max_linear_x = LaunchConfiguration('max_linear_x')
    max_linear_y = LaunchConfiguration('max_linear_y')
    allow_lateral_y = LaunchConfiguration('allow_lateral_y')
    max_angular_z = LaunchConfiguration('max_angular_z')
    predictive_fov_enabled = LaunchConfiguration('predictive_fov_enabled')
    camera_hfov_deg = LaunchConfiguration('camera_hfov_deg')
    camera_x_offset = LaunchConfiguration('camera_x_offset')
    wait_for_loc_str = LaunchConfiguration('wait_for_localization').perform(context).lower()
    wait_for_localization = wait_for_loc_str in ('true', '1')

    # Map Validation: Strict fail-closed policy
    if is_sim:
        if not map_str:
            map_str = default_test_map_path.perform(context)
        elif not os.path.isfile(map_str):
            raise FileNotFoundError(f"Simulation map file not found: '{map_str}'")
    else:
        # Real robot mode (use_sim_time=false)
        if not map_str:
            raise RuntimeError(
                "BLOCKED: 'map' argument is mandatory in real robot mode (use_sim_time=false). "
                "You must explicitly provide an actual facility map via map:=/path/to/airport_map.yaml. "
                "Simulation map turtlebot3_world is strictly prohibited on real hardware."
            )
        if "turtlebot3_world" in os.path.basename(map_str):
            raise RuntimeError(
                f"BLOCKED: Simulation map '{map_str}' cannot be used on physical robot (use_sim_time=false). "
                "Please provide an actual facility/airport map."
            )
        if not os.path.isfile(map_str):
            raise FileNotFoundError(f"Specified physical map file does not exist: '{map_str}'")

    nav2_params_file = (
        params_file
        if is_sim
        else RewrittenYaml(
            source_file=params_file,
            param_rewrites={
                'amcl.ros__parameters.set_initial_pose': 'false',
                'controller_server.ros__parameters.use_sim_time': 'false',
            },
            convert_types=True,
        )
    )

    if is_sim or not wait_for_localization:
        # Simulation mode (Gazebo) or immediate startup: keep bringup_launch.py unchanged
        nav2_group_actions = [
            SetRemap(src='docking_server:cmd_vel', dst='/cmd_vel_docking'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(nav2_launch_path),
                launch_arguments={
                    'map': map_str,
                    'use_sim_time': 'true' if is_sim else 'false',
                    'params_file': nav2_params_file,
                    'autostart': 'true',
                }.items()
            ),
        ]
    else:
        # Real robot staged startup:
        # 1) Start map_server + amcl (autostart=true) with set_initial_pose=false so RViz displays map & accepts 2D Pose Estimate.
        # 2) Load navigation nodes (autostart=false) under lifecycle_manager_navigation so planner_server does NOT fail waiting for map->base_link.
        # 3) Once TF map -> base_link is available (after 2D Pose Estimate), nav2_localization_gate calls STARTUP on lifecycle_manager_navigation.
        configured_container_params = ParameterFile(nav2_params_file, allow_substs=True)
        nav2_remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
        nav2_group_actions = [
            SetRemap(src='docking_server:cmd_vel', dst='/cmd_vel_docking'),
            Node(
                name='nav2_container',
                package='rclcpp_components',
                executable='component_container_isolated',
                parameters=[configured_container_params],
                remappings=nav2_remappings,
                output='screen',
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(nav2_loc_launch_path),
                launch_arguments={
                    'map': map_str,
                    'use_sim_time': 'false',
                    'autostart': 'true',
                    'params_file': nav2_params_file,
                    'use_composition': 'True',
                    'container_name': 'nav2_container',
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(nav2_nav_launch_path),
                launch_arguments={
                    'use_sim_time': 'false',
                    'autostart': 'false',
                    'params_file': nav2_params_file,
                    'use_composition': 'True',
                    'container_name': 'nav2_container',
                }.items(),
            ),
            Node(
                package='person_tracking',
                executable='nav2_localization_gate',
                name='nav2_localization_gate',
                output='screen',
                parameters=[{
                    'use_sim_time': False,
                    'global_frame': 'map',
                    'base_frame': 'base_link',
                    'lifecycle_manager_service': '/lifecycle_manager_navigation/manage_nodes',
                }],
            ),
        ]

    actions = [
        # 1. Nav2 Stack with Guard Navigation Params Overlay (Collision Monitor input: /tracking/cmd_vel_watchdog)
        GroupAction(actions=nav2_group_actions),

        # 2. Escort Tracking Manager Node (Session state & gesture lock)
        Node(
            package='person_tracking',
            executable='tracking_manager',
            name='escort_tracking_manager',
            output='screen',
            parameters=[{'use_sim_time': is_sim}]
        ),

        # 3. Escort Velocity Guard Node (Safe envelope: in: /cmd_vel_smoothed, out: /tracking/cmd_vel_guarded)
        Node(
            package='person_tracking',
            executable='velocity_guard',
            name='escort_velocity_guard',
            output='screen',
            parameters=[{
                'use_sim_time': is_sim,
                'cmd_vel_in_topic': '/cmd_vel_smoothed',
                'cmd_vel_out_topic': '/tracking/cmd_vel_guarded',
                'session_state_topic': '/tracking/session_state',
                'observation_topic': '/tracking/observation',
                'max_linear_x': max_linear_x,
                'max_linear_y': max_linear_y,
                'allow_lateral_y': allow_lateral_y,
                'max_angular_z': max_angular_z,
                'predictive_fov_enabled': predictive_fov_enabled,
                'camera_hfov_deg': camera_hfov_deg,
                'camera_x_offset': camera_x_offset,
            }]
        ),

        # 4. Escort Velocity Watchdog Node (Independent Active Zeroing: in: /tracking/cmd_vel_guarded, out: /tracking/cmd_vel_watchdog)
        Node(
            package='person_tracking',
            executable='velocity_watchdog',
            name='escort_velocity_watchdog',
            output='screen',
            parameters=[{
                'use_sim_time': is_sim,
                'cmd_vel_in_topic': '/tracking/cmd_vel_guarded',
                'cmd_vel_out_topic': '/tracking/cmd_vel_watchdog',
                'timeout_sec': 0.15,
                'control_rate_hz': 20.0,
                'max_linear_x': max_linear_x,
                'max_linear_y': max_linear_y,
                'max_angular_z': max_angular_z,
            }],
            condition=IfCondition(enable_watchdog)
        ),
    ]

    return actions


def generate_launch_description():
    pkg_tracking = FindPackageShare('person_tracking')
    guard_nav_params_path = PathJoinSubstitution([pkg_tracking, 'config', 'navigation_guard.yaml'])

    return LaunchDescription([
        # Launch Arguments
        DeclareLaunchArgument(
            name='use_sim_time',
            default_value='false',
            description='Use simulation (Gazebo) clock if true, wall clock if false'
        ),
        DeclareLaunchArgument(
            name='map',
            default_value='',
            description='Full path to map yaml file (Mandatory when use_sim_time:=false; defaults to turtlebot3_world in simulation mode)'
        ),
        DeclareLaunchArgument(
            name='params_file',
            default_value=guard_nav_params_path,
            description='Full path to ROS 2 parameters file with Collision Monitor overlay'
        ),
        DeclareLaunchArgument(
            name='allow_lateral_y',
            default_value='true',
            description='Allow bounded lateral linear.y in Escort Omni mode (Config B)'
        ),
        DeclareLaunchArgument(
            name='max_linear_y',
            default_value='0.20',
            description='Maximum lateral linear.y velocity (m/s) when allow_lateral_y=true'
        ),
        DeclareLaunchArgument(
            name='max_linear_x',
            default_value='0.30',
            description='Safe linear speed limit for physical hardware testing (m/s)'
        ),
        DeclareLaunchArgument(
            name='max_angular_z',
            default_value='0.20',
            description='Safe angular speed limit for physical hardware testing (rad/s)'
        ),
        DeclareLaunchArgument(
            name='predictive_fov_enabled',
            default_value='false',
            description='Enable legacy predictive rear-camera FOV regulation (disabled by default; reactive continuous deadband + corner pacing active)'
        ),
        DeclareLaunchArgument(
            name='camera_hfov_deg',
            default_value='60.0',
            description='Rear camera horizontal field of view in degrees'
        ),
        DeclareLaunchArgument(
            name='camera_x_offset',
            default_value='0.20',
            description='Rear camera x offset in base_link frame in meters (+0.20m forward of robot center, rear-facing)'
        ),
        DeclareLaunchArgument(
            name='enable_watchdog',
            default_value='true',
            description='Enable independent velocity watchdog node'
        ),
        DeclareLaunchArgument(
            name='wait_for_localization',
            default_value='true',
            description='On real robot (use_sim_time:=false), delay lifecycle_manager_navigation STARTUP until TF map->base_link is available after RViz 2D Pose Estimate'
        ),

        OpaqueFunction(function=setup_escort_navigation),
    ])
