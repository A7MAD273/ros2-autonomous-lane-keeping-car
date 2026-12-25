"""Real car: every node that runs on the Raspberry Pi 5.

    ros2 launch amr_ackermann_hw robot.launch.py

The perception, localization and driving nodes are the SAME nodes as in the simulation
(package amr_ackermann_sim), with the same topics and the same parameter file. Only what
Gazebo stood in for is replaced:
    Gazebo camera            -> camera_ros (Pi Camera v1.3, OV5647, libcamera)
    Gazebo car + ros2_control, vehicle_controller, wheel_encoders, ultrasonic_sensor
                             -> esp32_bridge (ESP32 over USB: motors, servo, encoders,
                                MPU6050, HC-SR04)
    task_panel (sim window)  -> web_gui (browser: http://10.42.0.1:8080)

Parameters: amr_ackermann_sim/config/parameters.yaml, then config/hardware.yaml of this
package (real-car values win), then the GUI calibration (~/.amr/calibration.yaml, read by
esp32_bridge).

Arguments
    camera:=false     run without the camera node (bench tests of the ESP32 link)
    autonomous:=false no lane detector / EKF / driver: manual driving from the GUI only
    port:=/dev/ttyUSB0  ESP32 serial port (default: serial_port in hardware.yaml, 'auto')
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch_ros.actions import Node


def nodes(context):
    sim_params = os.path.join(get_package_share_directory('amr_ackermann_sim'),
                              'config', 'parameters.yaml')
    hw_params = os.path.join(get_package_share_directory('amr_ackermann_hw'),
                             'config', 'hardware.yaml')
    params = [sim_params, hw_params]
    camera = context.launch_configurations['camera'] == 'true'
    autonomous = context.launch_configurations['autonomous'] == 'true'
    port = context.launch_configurations['port']
    bridge_params = params + ([{'serial_port': port}] if port else [])

    out = [
        Node(package='amr_ackermann_hw', executable='esp32_bridge', parameters=bridge_params,
             output='screen', respawn=True, respawn_delay=2.0),
        Node(package='amr_ackermann_hw', executable='web_gui', parameters=params,
             output='screen', respawn=True, respawn_delay=2.0),
    ]
    if camera:
        import yaml
        with open(hw_params) as f:
            hw = yaml.safe_load(f)['/**']['ros__parameters']
        with open(sim_params) as f:
            sim = yaml.safe_load(f)['/**']['ros__parameters']
        frame_us = int(round(1e6 / float(sim['camera_rate'])))
        out.append(Node(
            package='camera_ros', executable='camera_node', name='camera', output='screen',
            respawn=True, respawn_delay=2.0,
            parameters=[{
                'camera': 0,
                'width': int(sim['camera_image_width']),     # 640 x 480 as in the simulation
                'height': int(sim['camera_image_height']),
                'format': 'BGR888',
                'role': 'video',
                # full-view 2x2 binned mode, scaled to 640 x 480 by the ISP. Without it
                # libcamera picks a cropped 640 x 480 mode: a narrower view than the
                # camera_hfov_deg (54 deg) the lane detector assumes
                'sensor_mode': '1296:972',
                'orientation': int(hw['camera_orientation']),
                'FrameDurationLimits': [frame_us, frame_us],  # 30 Hz
                'frame_id': 'camera_link',
            }]))
    if autonomous:
        for name in ('lane_detector', 'obstacle_detector', 'ekf_localization',
                     'autonomous_driver'):
            # the car stops by itself without camera results; a restarted lane detector lets
            # the next run work without starting everything again
            out.append(Node(package='amr_ackermann_sim', executable=name,
                            parameters=params, output='screen',
                            respawn=name == 'lane_detector', respawn_delay=1.0))
    return out


def generate_launch_description():
    return LaunchDescription([
        # numpy's BLAS threads busy-wait on the EKF's tiny 5x5 matrices and burn a whole
        # core on the Pi: one thread per node is faster here
        SetEnvironmentVariable('OPENBLAS_NUM_THREADS', '1'),
        SetEnvironmentVariable('OMP_NUM_THREADS', '1'),
        SetEnvironmentVariable('MKL_NUM_THREADS', '1'),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('autonomous', default_value='true'),
        DeclareLaunchArgument('port', default_value=''),
        OpaqueFunction(function=nodes),
    ])
