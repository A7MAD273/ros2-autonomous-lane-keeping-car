"""Launch Gazebo Harmonic with the course world, spawn the AMR and start its controllers.

    ros2 launch amr_ackermann_sim vehicle.launch.py            # Task 2 start (right lane)
    ros2 launch amr_ackermann_sim vehicle.launch.py task:=1    # Task 1 start
    ros2 launch amr_ackermann_sim vehicle.launch.py world:=<path>/track.sdf   # old outdoor world
"""
import importlib.util
import os
import subprocess

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'amr_ackermann_sim'

# Start lanes: Task 1 lane centre, or the Task 2 right lane centre (half a lane right of the
# centre tape at y = 0). The start line is at x = 0; the car is placed so its front bumper is
# `start_line_gap` (parameters.yaml) behind the line.
def start_lane_y(task, params):
    return params['task1_lane_centre_y'] if task == '1' else -params['lane_width'] / 2.0


def build_hall(share, params):
    """Build the indoor test hall from parameters.yaml (worlds/hall_world.py) into
    ~/.cache/amr_ackermann_sim/hall and return the .sdf path."""
    spec = importlib.util.spec_from_file_location(
        'hall_world', os.path.join(share, 'worlds', 'hall_world.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    out = os.path.join(os.path.expanduser('~'), '.cache', PKG, 'hall')
    return mod.build_world(params, out)


def load_params(path):
    with open(path, 'r') as f:
        return yaml.safe_load(f)['/**']['ros__parameters']


REQUIRED_PACKAGES = {
    'ros_gz_sim': 'ros-jazzy-ros-gz',
    'ros_gz_bridge': 'ros-jazzy-ros-gz',
    'gz_ros2_control': 'ros-jazzy-gz-ros2-control',
    'controller_manager': 'ros-jazzy-ros2-control',
    'forward_command_controller': 'ros-jazzy-ros2-controllers',
    'joint_state_broadcaster': 'ros-jazzy-ros2-controllers',
    'robot_state_publisher': 'ros-jazzy-robot-state-publisher',
}


def check_dependencies():
    missing = set()
    for pkg, apt in REQUIRED_PACKAGES.items():
        try:
            get_package_share_directory(pkg)
        except Exception:
            missing.add(apt)
    if missing:
        raise RuntimeError('Missing ROS packages, install them with:\n  sudo apt install '
                           + ' '.join(sorted(missing)))


def check_no_running_gazebo():
    """A Gazebo left over from an earlier run (e.g. after Ctrl+C or closing the window)
    steals the robot spawn and its controller_manager answers instead of the new one,
    so the car never moves. Refuse to start until it is closed."""
    out = subprocess.run(['pgrep', '-af', 'gz sim'], capture_output=True, text=True).stdout
    mine = os.environ.get('GZ_PARTITION', '')
    procs = []
    for line in out.splitlines():
        if 'pgrep' in line:
            continue
        # Only a Gazebo in the same partition interferes with this launch.
        try:
            with open(f'/proc/{line.split()[0]}/environ', 'rb') as f:
                env = dict(e.split(b'=', 1) for e in f.read().split(b'\0') if b'=' in e)
            if env.get(b'GZ_PARTITION', b'').decode() != mine:
                continue
        except OSError:
            pass
        procs.append(line)
    if procs:
        raise RuntimeError(
            'Gazebo is already running from an earlier launch:\n  ' + '\n  '.join(procs)
            + '\nClose it first, then launch again:\n  pkill -f "gz sim"')


def launch_setup(context):
    check_dependencies()
    check_no_running_gazebo()
    share = get_package_share_directory(PKG)
    params_path = os.path.join(share, 'config', 'parameters.yaml')
    params = load_params(params_path)
    obstacle = LaunchConfiguration('obstacle').perform(context)
    if obstacle:
        params['obstacle_type'] = obstacle          # Task 2 obstacles: box or bag

    # The xacro reads config/parameters.yaml itself.
    robot_description = xacro.process_file(os.path.join(share, 'model', 'vehicle.xacro')).toxml()

    task = LaunchConfiguration('task').perform(context)
    if task not in ('1', '2'):
        raise RuntimeError("task must be 1 or 2")
    # base_link is the rear-axle centre: the front bumper is wheelbase + front_overhang ahead.
    x = -(params['wheelbase'] + params['front_overhang'] + params['start_line_gap'])
    y = start_lane_y(task, params)
    z = params['wheel_radius'] + 0.005
    world = LaunchConfiguration('world').perform(context)
    if world == 'hall':
        world = build_hall(share, params)
    server_only = '-s ' if LaunchConfiguration('headless').perform(context) == 'true' else ''

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-r -v 3 {server_only}{world}',
                          'on_exit_shutdown': 'true'}.items())

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen')

    spawn = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-name', 'amr_ackermann', '-topic', 'robot_description',
                   '-x', str(x), '-y', str(y), '-z', str(z), '-Y', '0.0'],
        output='screen')

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        parameters=[{'config_file': os.path.join(share, 'config', 'ros_gz_bridge.yaml')}],
        output='screen')

    def spawner(name):
        return Node(package='controller_manager', executable='spawner',
                    arguments=[name, '--controller-manager', '/controller_manager',
                               '--controller-manager-timeout', '120'],
                    output='screen')

    jsb = spawner('joint_state_broadcaster')
    controllers = [spawner('forward_velocity_controller'),
                   spawner('forward_position_controller')]

    vehicle_controller = Node(
        package=PKG, executable='vehicle_controller',
        parameters=[params_path, {'use_sim_time': True}], output='screen')

    # Sensors (5.2), perception (5.3) and localization (5.4). All run on simulation time.
    def py_node(name):
        return Node(package=PKG, executable=name,
                    parameters=[params_path, {'use_sim_time': True}], output='screen')

    sensing = [py_node('ultrasonic_sensor'), py_node('imu_sensor'), py_node('wheel_encoders'),
               py_node('obstacle_detector'), py_node('lane_detector'),
               py_node('ekf_localization'),
               py_node('node_monitor')]     # CPU / memory panel in the Gazebo window
    # Control (5.5): drives Task 1 / Task 2 by itself when a Start button is pressed
    # (task_panel window). autonomous:=false -> drive with keyboard_teleop instead.
    if LaunchConfiguration('autonomous').perform(context) == 'true':
        sensing.append(py_node('autonomous_driver'))
        show_window = LaunchConfiguration('headless').perform(context) != 'true'
        sensing.append(Node(package=PKG, executable='task_panel',
                            parameters=[params_path, {'use_sim_time': True,
                                                      'show_window': show_window}],
                            output='screen'))
    # Environment representation (5.3) in RViz: path, lane lines, obstacles as perceived
    if LaunchConfiguration('rviz').perform(context) == 'true':
        sensing.append(py_node('environment_map'))
        sensing.append(Node(package='rviz2', executable='rviz2', output='log',
                            arguments=['-d', os.path.join(share, 'rviz', 'environment.rviz')],
                            parameters=[{'use_sim_time': True}]))

    return [
        gazebo, robot_state_publisher, spawn, bridge, vehicle_controller, *sensing,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=controllers)),
    ]


def generate_launch_description():
    share = get_package_share_directory(PKG)
    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='2',
                              description='Start pose: 1 = Task 1 lane, 2 = Task 2 right lane'),
        DeclareLaunchArgument('world', default_value='hall',
                              description='hall = indoor test hall built from parameters.yaml; '
                                          'or a path, e.g. the old outdoor '
                              + os.path.join(share, 'worlds', 'track.sdf')),
        DeclareLaunchArgument('autonomous', default_value='true',
                              description='true = Start buttons, the car drives the task '
                                          'by itself; false = drive it with keyboard_teleop'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='true = run the Gazebo server without the GUI'),
        DeclareLaunchArgument('obstacle', default_value='',
                              description='Task 2 obstacles: box or bag (default: '
                                          'obstacle_type in parameters.yaml)'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='true = RViz with the perceived environment '
                                          '(path, lane lines, obstacles)'),
        OpaqueFunction(function=launch_setup),
    ])
