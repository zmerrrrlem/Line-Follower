#!/usr/bin/env python3
"""
Spawn the Line_Follower robot into a Gazebo Sim world (ROS 2 Humble).

Expected layout (the launch file lives in Line_Follower/launch/):

    Line_Follower/
    ├── Untitled.urdf
    ├── meshes/            (base_*.stl, left_wheel_1.stl, right_wheel_1.stl)
    ├── worlds/
    │   ├── Arena_KRPY_Separuh/    (default arena)
    │   │   ├── arena_krpy_merah.sdf
    │   │   └── assets/            (arena_floor.dae, arena_track.png)
    │   └── line_track.sdf         (optional stadium track)
    ├── config/
    │   ├── twist_mux.yaml
    │   └── line_pid.yaml
    ├── scripts/
    │   ├── line_sensor_node.py
    │   ├── line_pid.py
    │   └── turn_node.py
    └── launch/
        └── spawn_line_follower.launch.py

How it works:
  * robot_state_publisher publishes /robot_description and TF from the URDF.
  * The relative mesh paths in the URDF are rewritten to absolute file:// URIs,
    so Gazebo finds the STL files no matter where it is started from.
  * The same URDF string is sent to Gazebo through the ros_gz_sim `create`
    node (Gazebo converts URDF -> SDF itself), so there is no intermediate
    .sdf file that can go stale or race with the spawn.
  * /clock, /cmd_vel, /odom, /joint_states, /tf and /world/<world>/dynamic_pose/info
    are bridged between Gazebo and ROS.
  * line_sensor_node.py samples the arena floor texture across the 16 virtual IR
    channel positions (reflectance_model.py) and publishes /line_sensors,
    /ir_reflectance, /line_position, /krpy_ir/pose, and /krpy_ir/state.
  * Velocity sources never publish to /cmd_vel directly. twist_mux chooses one:
        /cmd_vel_turn   (turn_node.py,   priority 100, only while turning)
        /cmd_vel_manual (teleop,         priority  50)
        /cmd_vel_line   (line_pid.py,    priority  10)
    and publishes the winner on /cmd_vel (see config/twist_mux.yaml).

Usage:
    source /opt/ros/humble/setup.bash
    ros2 launch /full/path/to/spawn_line_follower.launch.py
    ros2 launch /full/path/to/spawn_line_follower.launch.py line_pid:=false turn_node:=false

Requires:  sudo apt install ros-humble-twist-mux

Arguments:
    world       : World file for Gazebo
                  (default: worlds/Arena_KRPY_Separuh/arena_krpy_merah.sdf).
                  Can be a file name Gazebo knows about or an absolute path to
                  your own world.
                  NOTE: the world needs the Sensors system for the line camera.
    world_name  : Name of the <world> inside that file (default: arena_krpy_merah).
                  Must match the name in the SDF, otherwise spawning fails.
    robot_name  : Name of the spawned entity (default: line_follower)
    x, y, z     : Spawn position (default: 1.135 1.541 0.02, red START line of the arena)
    yaw         : Spawn yaw in radians (default: 3.141593, facing -x)
    line_sensors    : start scripts/line_sensor_node.py (default: true)
    line_pid        : start scripts/line_pid.py (default: true; it waits for /line_follow_enable)
    turn_node       : start scripts/turn_node.py (default: true; it is silent until /turn_deg)
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression, TextSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    # ------------------------------------------------------------------
    # Paths (relative to this file, so the folder can be moved freely)
    # ------------------------------------------------------------------
    launch_dir = os.path.dirname(os.path.abspath(__file__))
    robot_dir = os.path.dirname(launch_dir)  # Line_Follower/
    urdf_file = os.path.join(robot_dir, 'Untitled.urdf')
    scripts_dir = os.path.join(robot_dir, 'scripts')
    config_dir = os.path.join(robot_dir, 'config')
    sensor_file = os.path.join(scripts_dir, 'line_sensor_node.py')
    reflectance_file = os.path.join(scripts_dir, 'reflectance_model.py')
    pid_file = os.path.join(scripts_dir, 'line_pid.py')
    time_attack_file = os.path.join(scripts_dir, 'time_attack.py')
    turn_file = os.path.join(scripts_dir, 'turn_node.py')
    mux_config = os.path.join(config_dir, 'twist_mux.yaml')
    pid_config = os.path.join(config_dir, 'line_pid.yaml')
    default_plan = os.path.join(config_dir, 'krpy_pid_plan.yaml')
    worlds_dir = os.path.join(robot_dir, 'worlds')
    arena_dir = os.path.join(worlds_dir, 'Arena_KRPY_Separuh')
    arena_assets_dir = os.path.join(arena_dir, 'assets')
    # Default world: <project>/worlds/Arena_KRPY_Separuh/arena_krpy_merah.sdf
    # On the host this is /home/zmerrr/Line-Follower/worlds/Arena_KRPY_Separuh/arena_krpy_merah.sdf;
    # in the container it follows wherever the project is mounted.
    default_world = os.path.join(arena_dir, 'arena_krpy_merah.sdf')
    default_texture = os.path.join(arena_assets_dir, 'arena_track.png')

    # Let Gazebo find the arena mesh/texture (and anything else in worlds/).
    # GZ_SIM_RESOURCE_PATH is used by Gazebo Harmonic; IGN_GAZEBO_RESOURCE_PATH
    # is kept as a fallback for older Ignition/Gazebo releases.
    resource_path = os.pathsep.join(
        [p for p in [
            arena_dir,
            arena_assets_dir,
            worlds_dir,
            robot_dir,
            os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
            os.environ.get('IGN_GAZEBO_RESOURCE_PATH', ''),
        ] if p]
    )
    set_gz_resource_path = SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource_path)
    set_ign_resource_path = SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', resource_path)

    if not os.path.isfile(urdf_file):
        raise FileNotFoundError(f'URDF not found: {urdf_file}')
    if not os.path.isdir(os.path.join(robot_dir, 'meshes')):
        raise FileNotFoundError(f'meshes/ folder not found in: {robot_dir}')
    for required in (sensor_file, reflectance_file, pid_file, time_attack_file, turn_file, mux_config, pid_config):
        if not os.path.isfile(required):
            raise FileNotFoundError(f'Missing file: {required}')
    if not os.path.isfile(default_world):
        raise FileNotFoundError(f'Default world not found: {default_world}')
    if not os.path.isfile(default_texture):
        raise FileNotFoundError(f'Default arena texture not found: {default_texture}')

    # Read the URDF and make the mesh paths absolute.
    with open(urdf_file, 'r') as f:
        robot_description = f.read()
    robot_description = robot_description.replace(
        'filename="meshes/', f'filename="file://{robot_dir}/meshes/'
    )

    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    gz_sim_launch = os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')

    # ------------------------------------------------------------------
    # Launch arguments
    # ------------------------------------------------------------------
    args = [
        DeclareLaunchArgument('world', default_value=default_world,
                              description='Gazebo world file (name or absolute path)'),
        DeclareLaunchArgument('world_name', default_value='arena_krpy_merah',
                              description='Name of the <world> element inside the world file'),
        DeclareLaunchArgument('robot_name', default_value='line_follower',
                              description='Name of the spawned robot entity'),
        DeclareLaunchArgument('x', default_value='1.2939', description='Spawn X position'),
        DeclareLaunchArgument('y', default_value='1.5412', description='Spawn Y position'),
        DeclareLaunchArgument('z', default_value='0.02', description='Spawn Z position'),
        DeclareLaunchArgument('yaw', default_value='3.141593', description='Spawn yaw (rad)'),
        DeclareLaunchArgument('line_sensors', default_value='true',
                              description='Start 16-channel virtual IR line_sensor_node.py'),
        DeclareLaunchArgument('arena_texture', default_value=default_texture,
                              description='Floor texture PNG sampled by virtual IR channels'),
        DeclareLaunchArgument('floor_width', default_value='3.3',
                              description='Arena floor width in metres (X span)'),
        DeclareLaunchArgument('floor_height', default_value='4.4',
                              description='Arena floor height in metres (Y span)'),
        DeclareLaunchArgument('line_mode', default_value='dark',
                              description='Line polarity for IR sensor: dark or bright'),
        DeclareLaunchArgument('line_pid', default_value='true',
                              description='Start line-following controller (waits for /line_follow_enable)'),
        DeclareLaunchArgument('controller', default_value='pid',
                              choices=['pid', 'time_attack'],
                              description='Controller mode: pid (pure 16-IR + odom PID) or time_attack'),
        DeclareLaunchArgument('plan_file', default_value=default_plan,
                              description='Mission plan YAML for line_pid.py (empty string = reactive PID)'),
        DeclareLaunchArgument('pace', default_value='sprint',
                              choices=['stabil', 'cepat', 'sprint'],
                              description='Time Attack speed profile (stabil, cepat, sprint)'),
        DeclareLaunchArgument('coil', default_value='lurus',
                              choices=['lurus', 'pola'],
                              description='Time Attack coil route mode (lurus or pola)'),
        DeclareLaunchArgument('countdown_sec', default_value='0.0',
                              description='Optional countdown seconds after /line_follow_enable true'),
        DeclareLaunchArgument('turn_node', default_value='true',
                              description='Start turn_node.py (silent until /turn_deg)'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run Gazebo server-only (-s) without GUI'),
    ]

    # ------------------------------------------------------------------
    # Gazebo Sim (-r = start running, -v 3 = info-level logging)
    # ------------------------------------------------------------------
    gz_flags = PythonExpression([
        "' -s -r -v 3' if '", LaunchConfiguration('headless'), "' == 'true' else ' -r -v 3'"
    ])
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_sim_launch),
        launch_arguments={
            'gz_args': [LaunchConfiguration('world'), gz_flags],
        }.items(),
    )

    # ------------------------------------------------------------------
    # ROS side: robot_description + TF, and the simulation clock
    # ------------------------------------------------------------------
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {'robot_description': robot_description},
            {'use_sim_time': True},
        ],
    )

    # Gazebo <-> ROS bridge: clock, drive command, odometry, joint states, TF
    #   '['  = Gazebo -> ROS,   ']' = ROS -> Gazebo
    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_bridge',
        output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
            '/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU',
            '/joint_states@sensor_msgs/msg/JointState[ignition.msgs.Model',
            '/tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
            ['/world/', LaunchConfiguration('world_name'),
             '/dynamic_pose/info@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V'],
        ],
    )

    # ------------------------------------------------------------------
    # Spawn the robot (URDF string -> Gazebo converts it to SDF)
    # ------------------------------------------------------------------
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_line_follower',
        output='screen',
        arguments=[
            '-world', LaunchConfiguration('world_name'),
            '-string', robot_description,
            '-name', LaunchConfiguration('robot_name'),
            '-allow_renaming', 'true',
            '-x', LaunchConfiguration('x'),
            '-y', LaunchConfiguration('y'),
            '-z', LaunchConfiguration('z'),
            '-Y', LaunchConfiguration('yaw'),
        ],
    )

    # Give Gazebo a few seconds to bring up the world before spawning.
    delayed_spawn = TimerAction(period=4.0, actions=[spawn_robot])

    # ------------------------------------------------------------------
    # twist_mux: /cmd_vel_turn, /cmd_vel_manual, /cmd_vel_line -> /cmd_vel
    # ------------------------------------------------------------------
    twist_mux = Node(
        package='twist_mux',
        executable='twist_mux',
        name='twist_mux',
        output='screen',
        parameters=[mux_config],
        remappings=[('cmd_vel_out', '/cmd_vel')],
    )

    # ------------------------------------------------------------------
    # Behaviour nodes (they publish to their own topic, never to /cmd_vel)
    # ------------------------------------------------------------------
    turn_node = ExecuteProcess(
        cmd=['python3', turn_file, '--ros-args', '-p', 'use_sim_time:=true'],
        output='screen',
        condition=IfCondition(LaunchConfiguration('turn_node')),
    )
    line_pid = ExecuteProcess(
        cmd=[
            'python3', pid_file, '--ros-args',
            '--params-file', pid_config,
            '-p', ['plan_file:=', LaunchConfiguration('plan_file')],
        ],
        output='screen',
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('line_pid'), "' == 'true' and '",
            LaunchConfiguration('controller'), "' == 'pid'",
        ])),
    )
    time_attack_node = ExecuteProcess(
        cmd=[
            'python3', time_attack_file, '--ros-args',
            '-p', 'use_sim_time:=true',
            '-p', ['pace:=', LaunchConfiguration('pace')],
            '-p', ['coil:=', LaunchConfiguration('coil')],
            '-p', ['world_name:=', LaunchConfiguration('world_name')],
            '-p', ['robot_name:=', LaunchConfiguration('robot_name')],
            '-p', ['countdown_sec:=', LaunchConfiguration('countdown_sec')],
            '-p', 'auto_start:=false',
        ],
        output='screen',
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('line_pid'), "' == 'true' and '",
            LaunchConfiguration('controller'), "' == 'time_attack'",
        ])),
    )
    delayed_behaviours = TimerAction(period=8.0, actions=[turn_node, line_pid, time_attack_node])

    # ------------------------------------------------------------------
    # Line sensor array: 16 virtual IR channels -> /line_sensors, /ir_reflectance,
    # /line_position, /krpy_ir/pose, /krpy_ir/state
    # Disable with:  line_sensors:=false
    # ------------------------------------------------------------------
    line_sensor_node = ExecuteProcess(
        cmd=[
            'python3', sensor_file, '--ros-args',
            '-p', 'use_sim_time:=true',
            '-p', ['arena_texture:=', LaunchConfiguration('arena_texture')],
            '-p', ['floor_width:=', LaunchConfiguration('floor_width')],
            '-p', ['floor_height:=', LaunchConfiguration('floor_height')],
            '-p', ['robot_name:=', LaunchConfiguration('robot_name')],
            '-p', ['pose_topic:=/world/', LaunchConfiguration('world_name'), '/dynamic_pose/info'],
            '-p', ['line_mode:=', LaunchConfiguration('line_mode')],
        ],
        output='screen',
        condition=IfCondition(LaunchConfiguration('line_sensors')),
    )
    delayed_sensors = TimerAction(period=6.0, actions=[line_sensor_node])

    return LaunchDescription(
        [set_gz_resource_path, set_ign_resource_path]
        + args
        + [gazebo, robot_state_publisher, clock_bridge, twist_mux, delayed_spawn,
           delayed_sensors, delayed_behaviours]
    )
