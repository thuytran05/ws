import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


SCENARIOS = {
    'turtlebot3_world': {
        'world_name': 'turtlebot3_world',
        'world_path': None,  # default gazebo_sim_base world
        'map_path': None,    # default turtlebot3_world.yaml
        'places_file': ('airport_robot_voice', 'config', 'places_sim.json'),
        'spawn_x': '-1.0',
        'spawn_y': '-0.5',
        'spawn_yaw': '0.0',
    },
    'corridor_turns': {
        'world_name': 'corridor_turns',
        'world_path': ('person_tracking', 'worlds', 'corridor_turns.sdf'),
        'map_path': ('person_tracking', 'maps', 'corridor_turns.yaml'),
        'places_file': ('airport_robot_voice', 'config', 'places_corridor.json'),
        'spawn_x': '0.0',
        'spawn_y': '0.0',
        'spawn_yaw': '0.0',
    },
}


def _launch_setup(context, *args, **kwargs):
    scenario = LaunchConfiguration('scenario').perform(context).strip()
    if scenario not in SCENARIOS:
        raise RuntimeError(
            f"Unsupported scenario '{scenario}'. Valid options: {', '.join(sorted(SCENARIOS.keys()))}."
        )

    cfg = SCENARIOS[scenario]
    pkg_voice = get_package_share_directory('airport_robot_voice')
    pkg_tracking = get_package_share_directory('person_tracking')
    pkg_map = {'airport_robot_voice': pkg_voice, 'person_tracking': pkg_tracking}

    gui = LaunchConfiguration('gui')
    launch_rviz = LaunchConfiguration('launch_rviz')
    tts_engine = LaunchConfiguration('tts_engine')
    launch_stt = LaunchConfiguration('launch_stt')
    stt_mode = LaunchConfiguration('stt_mode')
    stt_backend = LaunchConfiguration('stt_backend')
    stt_device = LaunchConfiguration('stt_device')

    gz_args = {
        'sim': 'true',
        'gui': gui,
        'world_name': cfg['world_name'],
        'spawn_x': cfg['spawn_x'],
        'spawn_y': cfg['spawn_y'],
        'spawn_yaw': cfg['spawn_yaw'],
    }
    if cfg['world_path'] is not None:
        gz_args['world_path'] = os.path.join(pkg_map[cfg['world_path'][0]], *cfg['world_path'][1:])

    nav_args = {'use_sim_time': 'true'}
    if cfg['map_path'] is not None:
        nav_args['map'] = os.path.join(pkg_map[cfg['map_path'][0]], *cfg['map_path'][1:])

    places_file = os.path.join(pkg_map[cfg['places_file'][0]], *cfg['places_file'][1:])

    return [
        # 1. Isolated Gazebo Base (world, robot spawn, ros_gz_bridge, EKF /odom)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_tracking, 'launch', 'gazebo_sim_base.launch.py')
            ),
            launch_arguments=gz_args.items(),
        ),
        # 2. Escort Navigation (MPPI Omni) + Guard -> Watchdog -> Collision Monitor -> /cmd_vel
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_tracking, 'launch', 'escort_navigation_real.launch.py')
            ),
            launch_arguments=nav_args.items(),
        ),
        # 3. Real Voice System (intent_node + tts_node + nav_command_node with scenario catalog)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_voice, 'launch', 'voice_system.launch.py')
            ),
            launch_arguments={
                'use_sim_time': 'true',
                'launch_stt': launch_stt,
                'mode': stt_mode,
                'stt_backend': stt_backend,
                'device': stt_device,
                'tts_engine': tts_engine,
                'enable_escort': 'true',
                'places_file': places_file,
                'map_id': scenario,
                'launch_rviz': launch_rviz,
            }.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'scenario',
            default_value='turtlebot3_world',
            description='Demo scenario: turtlebot3_world | corridor_turns',
        ),
        DeclareLaunchArgument('gui', default_value='false', description='Enable Gazebo GUI'),
        DeclareLaunchArgument('launch_rviz', default_value='false', description='Enable Voice RViz2'),
        DeclareLaunchArgument('tts_engine', default_value='log', description='TTS engine (log for headless demo)'),
        DeclareLaunchArgument('launch_stt', default_value='true', description='Launch stt_node (on_demand for web mic trigger)'),
        DeclareLaunchArgument('stt_mode', default_value='on_demand', description='STT mode: on_demand | keyboard | mic | wav'),
        DeclareLaunchArgument('stt_backend', default_value='faster_whisper', description='STT backend: faster_whisper | vosk'),
        DeclareLaunchArgument('stt_device', default_value='9', description='ALSA/sounddevice input device index (ThinkPad mic=9)'),
        OpaqueFunction(function=_launch_setup),
    ])
