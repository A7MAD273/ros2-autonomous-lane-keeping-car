#!/usr/bin/env python3
"""The "AMR tasks" window: Start / Stop buttons, disturbance switches, live noise values.

Pressing Start (any time, also after a task is finished):
  1. /task/start = 0      the car brakes to a stop
  2. the car is put back on its start pose (Gazebo set_pose service), front bumper
     `start_line_gap` behind the start line, in the lane of that task
  3. /task/start = N      the driver (and the lane detector) start a new run of Task N

Only the simulation needs step 2; on the real car you put it on the start line by hand
and press its start button, which sends the same /task/start.
The same can be done without the window:  ros2 topic pub --once /task/request
std_msgs/Int32 "{data: 2}"   (0 = stop), and the speeds:  ros2 topic pub --once
/task/speed_request std_msgs/Float64MultiArray "{data: [3.0, 1.5]}".

Disturbances (all OFF at launch, switched on and off while the simulation runs):
  sent as a number on /disturbance/<name> (SI units, fractions instead of %), 0 = off, and used by
    servo_offset, steering_ratio, steering_play, weak_servo, weak_battery  vehicle_controller
    wheel_mismatch    vehicle_controller + wheel_encoders
    vibration         imu_sensor + wheel_encoders
    ultrasonic_yaw    ultrasonic_sensor
    camera_tilt, camera_yaw, camera_roll, camera_delay                     lane_detector
  friction_patch  a thin slippery film is put on / taken off the floor in Gazebo
  crooked_start   the car is put back turned, from the next Start on
The values are repeated twice a second, so a node that starts later gets them too.
The robot's code is never told what is switched on. What it finds out by itself is shown as
"found" (/compensation/steering_offset, /compensation/camera_tilt, _roll, _yaw).
"Disable extras" gives the normal simulation back: every disturbance off and the camera
calibration forgotten (it may have been made with a crooked camera).
"Random disturbances" makes up a new mix with every click: any number of them, any size up to
`disturbance_random_*` in parameters.yaml, in any direction.
"Calibrate camera" puts the car straight in the middle of its lane and lets the camera measure
its own mounting (/camera/calibrate); on the real car you put it there by hand.
Without the window:  ros2 topic pub --once /disturbance/request std_msgs/String
"{data: 'servo_offset on'}"   ('... off', '... 2.0' = new size, 'all off' = Disable extras,
'random' = Random disturbances, 'calibrate' = Calibrate camera); the state of all of them is on
/disturbance/status (text).
"""
import json
import math
import os
import random
import subprocess
import threading
import time
from collections import deque
from statistics import pstdev

import cv2
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Vector3, Vector3Stamped
from sensor_msgs.msg import Imu, JointState, LaserScan, Range
from std_msgs.msg import Bool, Float64, Float64MultiArray, Int32, String

MODEL = 'amr_ackermann'     # name given to the car when it is spawned (launch file)
PATCH = 'friction_patch'    # name of the slippery film in Gazebo
PICTURES = 'pictures'       # name of the wrestlers and the arena in Gazebo
UP = math.pi / 2.0          # turn a flat picture up

# key, label, unit, size parameter in parameters.yaml, lowest / highest / step in the window,
# and what one unit is in the message (None: not a message)
DEG, PCT = math.radians(1.0), 0.01
DISTURBANCES = (
    ('servo_offset', 'Servo offset', '°', 'disturbance_servo_offset_deg', -5.0, 5.0, 0.5, DEG),
    ('steering_ratio', 'Steering ratio wrong', '%', 'disturbance_steering_ratio_pct',
     -30.0, 30.0, 5.0, PCT),
    ('steering_play', 'Steering play', '°', 'disturbance_steering_play_deg', 0.0, 6.0, 0.5, DEG),
    ('weak_servo', 'Weak servo', '%', 'disturbance_weak_servo_pct', 0.0, 70.0, 5.0, PCT),
    ('weak_battery', 'Weak battery', '%', 'disturbance_weak_battery_pct', 0.0, 70.0, 5.0, PCT),
    ('wheel_mismatch', 'Wheel diameter mismatch', '%', 'disturbance_wheel_mismatch_pct',
     -10.0, 10.0, 0.5, PCT),
    ('vibration', 'Vibration, wobbling wheels', '%', 'disturbance_vibration_pct',
     0.0, 20.0, 1.0, PCT),
    ('camera_tilt', 'Camera tilted up / down', '°', 'disturbance_camera_tilt_deg',
     -5.0, 5.0, 0.5, DEG),
    ('camera_yaw', 'Camera turned left / right', '°', 'disturbance_camera_yaw_deg',
     -15.0, 15.0, 0.5, DEG),
    ('camera_roll', 'Camera leaning to its side', '°', 'disturbance_camera_roll_deg',
     -15.0, 15.0, 0.5, DEG),
    ('camera_delay', 'Slow camera pictures', 'ms', 'disturbance_camera_delay_ms',
     0.0, 400.0, 20.0, 0.001),
    ('ultrasonic_yaw', 'Ultrasonic pointing sideways', '°', 'disturbance_ultrasonic_yaw_deg',
     -15.0, 15.0, 0.5, DEG),
    ('friction_patch', 'Friction patch', 'μ', 'disturbance_patch_friction', 0.05, 1.0, 0.05,
     None),
    ('crooked_start', 'Crooked start', '°', 'disturbance_crooked_start_deg', -30.0, 30.0, 1.0,
     None),
)


def param(node, name):
    """Read a parameter that must come from config/parameters.yaml (no defaults in code)."""
    if not node.has_parameter(name):
        node.declare_parameter(name, descriptor=ParameterDescriptor(dynamic_typing=True))
    value = node.get_parameter(name).value
    if value is None:
        raise RuntimeError(f"Parameter '{name}' is missing: set it in config/parameters.yaml")
    return value


class TaskPanel(Node):
    def __init__(self):
        super().__init__('task_panel')
        p = lambda name: float(param(self, name))                  # noqa: E731
        # body from the rear axle: rear bumper, front bumper, half the width over the wheels
        self.body = (-p('rear_overhang'), p('wheelbase') + p('front_overhang'),
                     (p('track_width') + p('wheel_width')) / 2.0)
        self.start_gap = p('start_line_gap')
        self.start_z = p('wheel_radius') + 0.005
        self.box_z = 0.15                   # half the 30 cm box
        lane = p('lane_width')
        self.start_y = {1: p('task1_lane_centre_y'), 2: -lane / 2.0}
        # Task 2 boxes: (name, x, y, yaw), put back at every start in case the car moved one
        yaw = math.radians(p('obstacle_yaw_deg'))
        self.boxes = [('obstacle_1_right_lane_4m', p('obstacle_1_x'), -lane / 2.0, yaw),
                      ('obstacle_2_left_lane_8m', p('obstacle_2_x'), lane / 2.0, -yaw)]
        # speeds (sliders in the window)
        self.speeds = {1: p('task1_speed'), 2: p('task2_speed')}
        self.search_speed = p('task2_search_speed')     # Task 2, until both boxes are passed
        self.max_speed = p('max_velocity')
        self.chase = [p('camera_chase_back'), p('camera_chase_up'), p('camera_chase_gain')]
        self.setup_disturbances(p, lane)
        self.setup_pictures(p)
        self.speed = 0.0
        self.state = 'IDLE'
        self.busy = False
        self.last_task = 2                  # its lane is used for the camera calibration
        self.start_pub = self.create_publisher(Int32, '/task/start', 10)
        self.speed_pub = self.create_publisher(Float64MultiArray, '/task/speeds', 10)
        self.create_subscription(Odometry, '/odom/wheel', self.on_wheel, 10)
        self.create_subscription(String, '/driver/state', self.on_state, 10)
        self.create_subscription(Int32, '/task/request', lambda m: self.request(m.data), 10)
        self.create_subscription(Float64MultiArray, '/task/speed_request', self.on_speeds, 10)

    # ------------------------------------------------------------------ pictures
    def setup_pictures(self, p):
        """The wrestlers: one flat picture on top of each box and one behind the end of Task 1;
        the arena: banners on the walls, ring ropes around the track.
        Only for the eye: they have no collision, and the car camera and the ultrasonic do not
        see them (visibility flag 2, see model/vehicle.xacro). Off = they are not in Gazebo."""
        self.pictures = False                                      # what the button says
        self.shapes = 0                                            # for their names
        top, h = 2.0 * self.box_z, p('picture_box_height')
        # (file, x, y, height of its feet, its height)
        self.picture_places = [
            (f'box_{i}.png', x, y, top, h) for i, (_, x, y, _) in enumerate(self.boxes, 1)]
        self.picture_places.append(
            ('finish.png', p('picture_finish_x'), self.start_y[1], 0.0,
             p('picture_finish_height')))
        self.arena = {n: p('arena_' + n) for n in (
            'banner_width', 'banner_z', 'banner_gap', 'wall_gap', 'rope_gap', 'rope_radius')}
        self.rope_heights = list(param(self, 'arena_rope_heights'))
        self.hall = [p('hall_x_min'), p('hall_x_max'), p('hall_y_min'), p('hall_y_max')]
        self.create_subscription(Bool, '/pictures/show', self.on_pictures, 10)
        threading.Thread(target=self.picture_loop, daemon=True).start()

    def on_pictures(self, m):
        self.pictures = m.data

    def picture_loop(self):
        """Put the pictures into Gazebo / take them out, the way the button says."""
        shown = False
        while rclpy.ok():
            want = self.pictures
            if want != shown:
                done = (self.gz_call('create', 'gz.msgs.EntityFactory',
                                     f'sdf: {json.dumps(self.picture_sdf())}, '
                                     'allow_renaming: false') if want else
                        self.gz_call('remove', 'gz.msgs.Entity',
                                     f'name: "{PICTURES}", type: MODEL'))
                if done:
                    shown = want
            time.sleep(0.3)

    def picture_sdf(self):
        """Everything the button shows, as one model."""
        parts = [self.picture(name, h, (x, y, z + h / 2), (UP, 0, -UP))
                 for name, x, y, z, h in self.picture_places]       # they face the start line
        parts += self.banners() + self.ropes()
        return (f"<sdf version='1.9'><model name='{PICTURES}'><static>true</static>"
                f"<link name='link'>{''.join(parts)}</link></model></sdf>")

    def banners(self):
        """The files banner_*.png one after the other along the four walls."""
        x0, x1, y0, y1 = self.hall
        w, off = self.arena['banner_width'], self.arena['wall_gap']
        step, z = w + self.arena['banner_gap'], self.arena['banner_z']
        places = []                         # east wall first: the car drives towards it
        for length, at, yaw in (
                (y1 - y0, lambda s: (x1 - off, (y0 + y1) / 2 - s), -UP),
                (x1 - x0, lambda s: ((x0 + x1) / 2 + s, y1 - off), 0.0),
                (x1 - x0, lambda s: ((x0 + x1) / 2 - s, y0 + off), math.pi),
                (y1 - y0, lambda s: (x0 + off, (y0 + y1) / 2 + s), UP)):
            n = int((length - 2 * off + self.arena['banner_gap']) / step)
            places += [(*at((i - (n - 1) / 2) * step), yaw) for i in range(n)]
        names = sorted(f for f in os.listdir(self.picture_folder()) if f.startswith('banner_'))
        return [self.picture(names[i % len(names)], None, (x, y, z), (UP, 0, yaw), w)
                for i, (x, y, yaw) in enumerate(places)] if names else []

    def ropes(self):
        """Three ropes around the whole track and a post with a pad in each corner."""
        gap, r = self.arena['rope_gap'], self.arena['rope_radius']
        x0, x1, y0, y1 = (a + s * gap for a, s in zip(self.hall, (1, -1, 1, -1)))
        parts, top = [], max(self.rope_heights)
        for z, colour in zip(self.rope_heights, ('0.8 0.05 0.05', '0.95 0.95 0.95',
                                                 '0.05 0.15 0.8')):
            for y in (y0, y1):
                parts.append(self.shape(f'<cylinder><radius>{r}</radius><length>{x1 - x0}'
                                        '</length></cylinder>',
                                        ((x0 + x1) / 2, y, z), (0, UP, 0), colour))
            for x in (x0, x1):
                parts.append(self.shape(f'<cylinder><radius>{r}</radius><length>{y1 - y0}'
                                        '</length></cylinder>',
                                        (x, (y0 + y1) / 2, z), (UP, 0, 0), colour))
        for x in (x0, x1):
            for y in (y0, y1):
                parts.append(self.shape(f'<cylinder><radius>{2 * r}</radius><length>{top + gap}'
                                        '</length></cylinder>',
                                        (x, y, (top + gap) / 2), (0, 0, 0), '0.15 0.15 0.15'))
                parts.append(self.shape(f'<box><size>{8 * r} {8 * r} {top - gap}</size></box>',
                                        (x, y, (top + gap) / 2), (0, 0, UP / 2),
                                        '0.8 0.05 0.05'))
        return parts

    @staticmethod
    def picture_folder():
        return os.path.join(get_package_share_directory('amr_ackermann_sim'),
                            'worlds', 'pictures')

    def picture(self, name, h, place, turn, w=None):
        """A flat picture, given its height or its width. The transparent part is not drawn."""
        path = os.path.join(self.picture_folder(), name)
        pixels = cv2.imread(path)
        if pixels is None:
            self.get_logger().error(f'No picture {path}')
            return ''
        if w is None:
            w = h * pixels.shape[1] / pixels.shape[0]
        else:
            h = w * pixels.shape[0] / pixels.shape[1]
        return self.shape(
            f'<plane><normal>0 0 1</normal><size>{w} {h}</size></plane>', place, turn, '1 1 1',
            f'<pbr><metal><albedo_map>{path}</albedo_map><metalness>0</metalness>'
            '<roughness>1</roughness></metal></pbr>')

    def shape(self, geometry, place, turn, colour, extra=''):
        """One thing that only the Gazebo window shows: visibility flag 2, no shadow."""
        self.shapes += 1
        x, y, z = place
        roll, pitch, yaw = turn
        return (f"<visual name='v{self.shapes}'><pose>{x} {y} {z} {roll} {pitch} {yaw}</pose>"
                f'<geometry>{geometry}</geometry><visibility_flags>2</visibility_flags>'
                '<cast_shadows>false</cast_shadows><material><double_sided>true</double_sided>'
                f'<ambient>{colour} 1</ambient><diffuse>{colour} 1</diffuse>'
                f'<specular>0 0 0 1</specular>{extra}</material></visual>')

    # ------------------------------------------------------------------ disturbances
    def setup_disturbances(self, p, lane):
        self.on = {d[0]: False for d in DISTURBANCES}              # all off at launch
        self.size = {d[0]: p(d[3]) for d in DISTURBANCES}
        self.own_size = None                # the sizes before the first random mix
        self.random_max = {d[0]: p(d[3].replace('disturbance_', 'disturbance_random_'))
                           for d in DISTURBANCES}
        self.random_friction_max = p('disturbance_random_patch_friction_max')
        self.random_least = p('disturbance_random_least')
        self.start_yaw = 0.0                                       # of the last Start [deg]
        half = p('disturbance_patch_length') / 2.0
        self.patch_height = p('disturbance_patch_height')
        x1, x2 = p('disturbance_patch_task1_x'), p('disturbance_patch_task2_x')
        # (x from, x to, y centre, width): the Task 1 lane, and both lanes of Task 2
        self.patches = [(x1 - half, x1 + half, self.start_y[1], lane),
                        (x2 - half, x2 + half, 0.0, 2.0 * lane)]
        self.patch_mu = None                # friction of the patch now in Gazebo, None = none
        # what is configured (for the window) and what is measured while it runs
        self.wheelbase, self.kingpin = p('wheelbase'), p('kingpin_spacing')
        self.wheel_radius, self.pitch = p('wheel_radius'), p('camera_pitch_deg')
        self.floor_mu = p('floor_friction')
        self.noise = {n: p(n) for n in (
            'camera_noise_std', 'camera_k1', 'imu_gyro_noise_std', 'imu_gyro_bias',
            'encoder_resolution', 'ultrasonic_noise_rel', 'ultrasonic_ghost_prob')}
        self.us_worst = bool(param(self, 'ultrasonic_worst_case'))
        self.truth = None                   # Gazebo's own x, y, forward speed
        self.steer_asked = 0.0
        self.steer_real = None
        self.found = {n: 0.0 for n in ('steering_offset', 'camera_tilt', 'camera_yaw',
                                       'camera_roll')}
        # above: by the car itself [deg]; here: by the button [rad, rad, m]
        self.calibration = (0.0, 0.0, 0.0)
        self.beam = math.radians(p('ultrasonic_fov_deg')) / 2.0
        self.max_wheel = p('max_steering_angle')
        self.reach_loss = p('disturbance_servo_reach_loss')
        self.camera_rate = p('camera_rate')
        self.gyro = 0.0
        self.gyro_still = deque(maxlen=200)     # gyro readings while the car stands (2 s)
        self.lane_seen = deque(maxlen=60)       # last 2 s of camera results
        self.lane_result = None
        self.us_true = math.inf
        self.us_read = math.inf
        self.us_lost = deque(maxlen=80)         # last echoes that should have come back

        self.unit = {d[0]: d[7] for d in DISTURBANCES if d[7] is not None}
        self.fault_pub = {k: self.create_publisher(Float64, f'/disturbance/{k}', 10)
                          for k in self.unit}
        self.calibrate_pub = self.create_publisher(Bool, '/camera/calibrate', 10)
        self.create_subscription(Vector3, '/camera/calibration', self.on_calibration, 10)
        self.status_pub = self.create_publisher(String, '/disturbance/status', 10)
        self.create_subscription(String, '/disturbance/request', self.on_request, 50)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_truth, 10)
        self.create_subscription(Float64, '/steering_angle', self.on_steer_asked, 10)
        for name in self.found:
            self.create_subscription(
                Float64, f'/compensation/{name}',
                lambda m, n=name: self.found.update({n: math.degrees(m.data)}), 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(Imu, '/imu/data_raw', self.on_imu, 10)
        self.create_subscription(LaserScan, '/ultrasonic/scan', self.on_scan, 10)
        self.create_subscription(Range, '/ultrasonic/range', self.on_range, 10)
        self.create_subscription(Bool, '/lane/valid', lambda m: self.lane_seen.append(m.data), 10)
        self.create_subscription(Vector3Stamped, '/lane/measurement', self.on_lane, 10)
        threading.Thread(target=self.patch_loop, daemon=True).start()
        threading.Thread(target=self.repeat_loop, daemon=True).start()

    def set_disturbance(self, key, on=None, size=None):
        """Switch a disturbance on / off and / or change its size, effective at once."""
        if size is not None:
            low, high = next((d[4], d[5]) for d in DISTURBANCES if d[0] == key)
            self.size[key] = max(low, min(high, float(size)))
        if on is not None and on != self.on[key]:
            self.on[key] = on
            self.get_logger().info(
                f'Disturbance {key}: ' + (f'ON ({self.size[key]:g})' if on else 'off'))
        self.publish_disturbances()

    def publish_disturbances(self):
        """0 = off. (friction_patch is done by patch_loop, crooked_start by run.)"""
        for k, unit in self.unit.items():
            self.fault_pub[k].publish(Float64(data=unit * self.size[k] if self.on[k] else 0.0))
        self.status_pub.publish(String(data=', '.join(
            f'{k}={self.size[k]:g}' if self.on[k] else f'{k}=off' for k in self.on)))

    def repeat_loop(self):
        while rclpy.ok():
            try:
                self.publish_disturbances()
            except Exception:
                if rclpy.ok():
                    raise
                return                                             # shutting down
            time.sleep(0.5)

    def on_request(self, m):
        """'<name> on', '<name> off', '<name> <size>', 'all off', 'random', 'calibrate'."""
        words = m.data.split()
        if words == ['all', 'off']:
            self.disable_extras()
            return
        if words == ['random']:
            self.randomize()
            return
        if words == ['calibrate']:
            self.calibrate()
            return
        try:
            key, value = words
            if key not in self.on:
                raise ValueError
            if value in ('on', 'off'):
                self.set_disturbance(key, on=value == 'on')
            else:
                self.set_disturbance(key, size=float(value))
        except ValueError:
            self.get_logger().error(f"Unknown request '{m.data}'. Use: <{' | '.join(self.on)}> "
                                    "<on | off | size>, or: all off, random, calibrate")

    def disable_extras(self):
        """The normal simulation: no disturbance, no camera calibration, and the sizes that were
        there before the random mixes."""
        for key in self.on:
            self.set_disturbance(key, on=False)
        if self.own_size is not None:
            self.size, self.own_size = self.own_size, None
        self.calibrate_pub.publish(Bool(data=False))

    def random_mix(self):
        """{disturbance: size}: any number of them together, any size up to `random_max`. Those
        with a direction go both ways. The friction patch: a smaller number is worse."""
        mix = {}
        for key, _, _, _, low, *_ in random.sample(DISTURBANCES,
                                                   random.randint(1, len(DISTURBANCES))):
            most = self.random_max[key]
            if key == 'friction_patch':
                mix[key] = round(random.uniform(most, self.random_friction_max), 2)
            else:
                sign = random.choice((-1, 1)) if low < 0.0 else 1
                mix[key] = round(sign * random.uniform(self.random_least, 1.0) * most, 1)
        return mix

    def randomize(self):
        """Button: a new random mix instead of what is switched on now."""
        own = dict(self.own_size or self.size)
        self.disable_extras()
        self.own_size = own
        mix = self.random_mix()
        for key, size in mix.items():
            self.set_disturbance(key, on=True, size=size)
        # written like this it can be driven again with tools/scenario_test.py
        self.get_logger().info('Random disturbances: '
                               + ','.join(f'{k}={v:g}' for k, v in mix.items()))

    def calibrate(self):
        """Button: the car is put straight in the middle of its lane, then the camera measures
        its own mounting there."""
        if not self.busy:
            self.busy = True
            threading.Thread(target=self.run_calibration, daemon=True).start()

    def run_calibration(self):
        try:
            self.stop_car()
            self.place_car(*self.start_pose(self.last_task, 0.0))
            time.sleep(1.0)            # let it settle and the camera see the new place
            self.calibrate_pub.publish(Bool(data=True))
            time.sleep(2.0)
        finally:
            self.busy = False

    def on_calibration(self, m):
        self.calibration = (m.x, m.y, m.z)

    def live_calibration(self):
        tilt, yaw, side = self.calibration
        if not any(self.calibration):
            return 'not calibrated: the car finds the errors while it drives'
        return (f'tilt {math.degrees(tilt):+.1f}°, turned {math.degrees(yaw):+.1f}°, '
                f'side {100 * side:+.1f} cm')

    def patch_loop(self):
        """Keep the film on the floor of Gazebo the way the switch says. Its own thread,
        because one Gazebo service call takes about half a second."""
        while rclpy.ok():
            want = self.size['friction_patch'] if self.on['friction_patch'] else None
            if want != self.patch_mu:
                if self.patch_mu is not None:
                    if not self.gz_call('remove', 'gz.msgs.Entity',
                                        f'name: "{PATCH}", type: MODEL'):
                        time.sleep(1.0)
                        continue
                    self.patch_mu = None
                    time.sleep(0.2)        # let Gazebo take it away before a new one comes
                if want is not None:
                    if not self.gz_call('create', 'gz.msgs.EntityFactory',
                                        f'sdf: {json.dumps(self.patch_sdf(want))}, '
                                        'allow_renaming: false'):
                        time.sleep(1.0)
                        continue
                    self.patch_mu = want
            time.sleep(0.1)

    def patch_sdf(self, mu):
        """A flat box that stands `patch_height` out of the floor. Its picture is a pale blue
        film that only the Gazebo window shows: the car camera must not see it, so that only
        the friction changes."""
        h, parts = 0.02, ''
        for i, (x0, x1, y, width) in enumerate(self.patches):
            pose = f'<pose>{(x0 + x1) / 2} {y} {self.patch_height - h / 2} 0 0 0</pose>'
            size = f'<geometry><box><size>{x1 - x0} {width} {h}</size></box></geometry>'
            parts += (
                f"<collision name='c{i}'>{pose}{size}<surface><friction><ode><mu>{mu}</mu>"
                f"<mu2>{mu}</mu2></ode></friction></surface></collision>"
                f"<visual name='v{i}'>{pose}{size}<visibility_flags>2</visibility_flags>"
                '<cast_shadows>false</cast_shadows><transparency>0.6</transparency><material>'
                '<ambient>0.2 0.6 1 1</ambient><diffuse>0.2 0.6 1 1</diffuse></material></visual>')
        return (f"<sdf version='1.9'><model name='{PATCH}'><static>true</static>"
                f"<link name='link'>{parts}</link></model></sdf>")

    # ---------------- live values ----------------
    def on_truth(self, m):
        p = m.pose.pose.position
        self.truth = (p.x, p.y, m.twist.twist.linear.x)

    def on_steer_asked(self, m):
        self.steer_asked = math.degrees(m.data)

    def on_joints(self, m):
        """Centre steering angle from the two front wheels as they really stand."""
        try:
            left, right = (m.position[m.name.index(f'front_{s}_steering_joint')]
                           for s in ('left', 'right'))
        except ValueError:
            return
        mean = (left + right) / 2.0
        if abs(left) > 1e-3 and abs(right) > 1e-3 and left * right > 0.0:
            mean = math.atan(2.0 / (1.0 / math.tan(left) + 1.0 / math.tan(right)))
        self.steer_real = math.degrees(mean)

    def on_imu(self, m):
        self.gyro = m.angular_velocity.z
        if abs(self.speed) < 0.01 and self.state in ('IDLE', 'DONE') and not self.busy:
            self.gyro_still.append(self.gyro)
        else:
            self.gyro_still.clear()

    def on_scan(self, m):
        yaw = DEG * self.size['ultrasonic_yaw'] if self.on['ultrasonic_yaw'] else 0.0
        hits = [r for i, r in enumerate(m.ranges) if m.range_min <= r < m.range_max
                and abs(m.angle_min + i * m.angle_increment - yaw) < self.beam + 1e-3]
        self.us_true = min(hits) if hits else math.inf

    def on_range(self, m):
        self.us_read = m.range
        if math.isfinite(self.us_true):
            self.us_lost.append(not math.isfinite(m.range))
        else:
            self.us_lost.clear()

    def on_lane(self, m):
        self.lane_result = (100.0 * m.vector.x, math.degrees(m.vector.y), 100.0 * m.vector.z)

    def on_patch(self):
        """Is any wheel of the car on the slippery film?"""
        if self.truth is None:
            return False
        x, y, _ = self.truth
        return any(x0 - self.wheelbase <= x <= x1 and abs(y - yc) <= w / 2.0
                   for x0, x1, yc, w in self.patches)

    def live_disturbance(self, key):
        """What the disturbance does to the car right now, on or off."""
        size = self.size[key] if self.on[key] else 0.0
        if key == 'servo_offset':
            if self.steer_real is None:
                return 'waiting for the car'
            return (f'asked {self.steer_asked:+.1f}°, wheels at {self.steer_real:+.1f}°, '
                    f'found {self.found["steering_offset"]:+.1f}°')
        if key == 'steering_ratio':
            return f'asked 10°, gets {10.0 * (1 + size / 100):.1f}°'
        if key == 'steering_play':
            return f'wheels move freely by {size:.1f}°' if size else 'no play'
        if key == 'weak_servo':
            return (f'{100 - size:.0f} % of its speed, largest angle '
                    f'{math.degrees(self.max_wheel) * (1 - self.reach_loss * size / 100):.1f}°')
        if key == 'weak_battery':
            return f'top speed {self.max_speed * (1 - size / 100):.1f} m/s'
        if key == 'wheel_mismatch':
            d = 2000.0 * self.wheel_radius
            left, right = d * (1 + min(size, 0.0) / 100), d * (1 - max(size, 0.0) / 100)
            return f'left {left:.1f} mm, right {right:.1f} mm'
        if key == 'vibration':
            return (f'gyro reads {math.degrees(self.gyro):+.0f} °/s, '
                    f'wheels {self.speed:.2f} m/s')
        if key == 'camera_tilt':
            return (f'camera at {self.pitch + size:.1f}°, '
                    f'found {self.pitch + self.found["camera_tilt"]:.1f}°')
        if key == 'camera_yaw':
            found = self.found['camera_yaw'] + math.degrees(self.calibration[1])
            return f'camera at {size:+.1f}°, found {found:+.1f}°'
        if key == 'camera_roll':
            return f'camera leans {size:+.1f}°, found {self.found["camera_roll"]:+.1f}°'
        if key == 'camera_delay':
            return f'{1.0 / max(size / 1000, 1 / self.camera_rate):.0f} pictures/s'
        if key == 'ultrasonic_yaw':
            half = math.degrees(self.beam)
            return f'beam from {size - half:+.1f}° to {size + half:+.1f}°'
        if key == 'friction_patch':
            want = self.size[key] if self.on[key] else None
            if want != self.patch_mu:
                return 'changing the floor...'
            if want is None:
                return f'floor μ {self.floor_mu:g} everywhere'
            return f'μ {want:g}, car is {"ON the patch" if self.on_patch() else "not on it"}'
        text = f'last start {self.start_yaw:+.0f}°'
        return text + (f', next start {size:+.0f}°' if size != self.start_yaw else '')

    def live_noise(self):
        """(what, configured, measured now) for the noise that is always in the simulation."""
        n = self.noise
        wheel = f'encoder {self.speed:.2f} m/s'
        if self.truth is not None:
            slip = self.speed - self.truth[2]
            wheel += f', real {self.truth[2]:.2f}, slip {slip:+.2f}'
        gyro = f'yaw rate {self.gyro:+.4f} rad/s'
        if len(self.gyro_still) >= 50:
            gyro += (f', noise {pstdev(self.gyro_still):.4f}, '
                     f'bias {sum(self.gyro_still) / len(self.gyro_still):+.4f}')
        camera = 'no picture yet'
        if self.lane_seen:
            camera = f'lane seen {100 * sum(self.lane_seen) / len(self.lane_seen):.0f} %'
            if self.lane_result is not None and self.lane_seen[-1]:
                camera += (f', offset {self.lane_result[0]:+.1f} cm, '
                           f'width {self.lane_result[2]:.1f} cm')
        metres = lambda r: f'{r:.2f} m' if math.isfinite(r) else 'no echo'   # noqa: E731
        sonar = f'reads {metres(self.us_read)}, real {metres(self.us_true)}'
        if self.us_lost:
            sonar += f', lost {100 * sum(self.us_lost) / len(self.us_lost):.0f} %'
        return (
            ('Camera', f'pixel noise {100 * n["camera_noise_std"]:.1f} %, '
                       f'lens k1 {n["camera_k1"]:g}', camera),
            ('Ultrasonic', (f'noise {100 * n["ultrasonic_noise_rel"]:g} %, ghosts '
                            f'{100 * n["ultrasonic_ghost_prob"]:g} %, lost echoes')
             if self.us_worst else 'worst case off', sonar),
            ('IMU gyro', f'noise {n["imu_gyro_noise_std"]:g}, bias {n["imu_gyro_bias"]:g} rad/s',
             gyro),
            ('Encoders', f'{1000 * n["encoder_resolution"]:g} mm per count', wheel))

    # ------------------------------------------------------------------ tasks
    def on_speeds(self, m):
        """Set the speeds without the window: [Task 1, Task 2] in m/s."""
        if len(m.data) == 2:
            self.speeds = {1: float(m.data[0]), 2: float(m.data[1])}

    def on_wheel(self, m):
        self.speed = m.twist.twist.linear.x

    def on_state(self, m):
        self.state = m.data

    def request(self, task):
        """Button pressed (0 = stop). Runs in a thread so the window stays responsive."""
        if self.busy:
            return
        self.busy = True
        threading.Thread(target=self.run, args=(task,), daemon=True).start()

    def run(self, task):
        try:
            self.stop_car()                                        # 1. stop
            if task in (1, 2):
                self.last_task = task
                self.start_yaw = (self.size['crooked_start']
                                  if self.on['crooked_start'] else 0.0)
                self.place_car(*self.start_pose(task, math.radians(self.start_yaw)))   # 2.
                for name, x, y, yaw in self.boxes:                 # and the boxes too
                    self.place(name, x, y, self.box_z, yaw)
                time.sleep(1.0)        # let it settle and the camera see the new place
                self.speed_pub.publish(Float64MultiArray(data=[self.speeds[1], self.speeds[2]]))
                time.sleep(0.1)
                self.start_pub.publish(Int32(data=task))           # 3. go
        finally:
            self.busy = False

    def stop_car(self):
        self.start_pub.publish(Int32(data=0))
        t0 = time.time()
        while abs(self.speed) > 0.02 and time.time() - t0 < 5.0:
            time.sleep(0.05)

    def camera(self, chase):
        """View camera of the Gazebo window (its CameraTracking plugin).
        Chase: behind the car and turning with it.  Free: moved with the mouse only."""
        if chase:
            back, up, gain = self.chase
            cmd = ['gz', 'topic', '-t', '/gui/track', '-m', 'gz.msgs.CameraTrack', '-p',
                   f'track_mode: FOLLOW, follow_target: {{name: "{MODEL}"}}, '
                   f'follow_offset: {{x: {-back}, y: 0, z: {up}}}, '
                   f'follow_pgain: {gain}, track_pgain: {gain}']
        else:
            cmd = ['gz', 'service', '-s', '/gui/follow', '--reqtype', 'gz.msgs.StringMsg',
                   '--reptype', 'gz.msgs.Boolean', '--timeout', '2000', '--req', 'data: ""']
        threading.Thread(target=subprocess.run, args=(cmd,),
                         kwargs={'capture_output': True}, daemon=True).start()

    def start_pose(self, task, yaw):
        """Rear axle x, y and yaw at the start: the middle of the car is in the middle of the
        lane and its front-most corner is `start_line_gap` behind the start line. (Straight:
        the same pose as in the launch file.)"""
        rear, front, half_width = self.body
        middle = (rear + front) / 2.0
        reach = (front - rear) / 2.0 * math.cos(yaw) + half_width * abs(math.sin(yaw))
        return (-self.start_gap - reach - middle * math.cos(yaw),
                self.start_y[task] - middle * math.sin(yaw), yaw)

    def place_car(self, x, y, yaw=0.0):
        self.place(MODEL, x, y, self.start_z, yaw)
        self.get_logger().info(
            f'Car put back at x={x:.3f} y={y:.3f} yaw={math.degrees(yaw):.1f} deg')

    def place(self, name, x, y, z, yaw):
        """Move a model in Gazebo."""
        self.gz_call('set_pose', 'gz.msgs.Pose',
                     f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, '
                     f'orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')

    def gz_call(self, service, reqtype, request):
        """Call a service of the Gazebo world (set_pose, create, remove). True = done."""
        services = subprocess.run(['gz', 'service', '-l'], capture_output=True, text=True).stdout
        world = [s for s in services.split() if s.startswith('/world/') and
                 s.endswith('/' + service)]
        if not world:
            self.get_logger().error(f'Gazebo {service} service not found')
            return False
        out = subprocess.run(['gz', 'service', '-s', world[0], '--reqtype', reqtype,
                              '--reptype', 'gz.msgs.Boolean', '--timeout', '3000',
                              '--req', request], capture_output=True, text=True)
        if 'data: true' not in out.stdout:
            self.get_logger().error(
                f'Gazebo {service} failed: {(out.stdout + out.stderr).strip()}')
            return False
        return True


def disturbance_table(node, parent):
    """Switch, size and live effect of each disturbance. Returns the function that refreshes
    it (the node owns the values: they can also be changed over /disturbance/request)."""
    import tkinter as tk
    small = ('Helvetica', 10)
    box = tk.LabelFrame(parent, text='Disturbances (all off at launch)',
                        font=('Helvetica', 11, 'bold'))
    box.pack(fill='x', padx=10, pady=(8, 4))
    rows = {}
    for r, (key, label, unit, _, low, high, step, _) in enumerate(DISTURBANCES):
        switch = tk.Button(box, width=4, font=('Helvetica', 10, 'bold'), fg='white',
                           command=lambda k=key: node.set_disturbance(k, on=not node.on[k]))
        switch.grid(row=r, column=0, padx=(8, 6), pady=3)
        tk.Label(box, text=label, font=small, anchor='w').grid(row=r, column=1, sticky='w')
        size = tk.StringVar(value=f'{node.size[key]:g}')
        spin = tk.Spinbox(box, textvariable=size, from_=low, to=high, increment=step, width=5,
                          format='%.2f' if step < 0.1 else '%.1f', font=small)
        spin.grid(row=r, column=2, padx=(8, 2))
        tk.Label(box, text=unit, font=small).grid(row=r, column=3, sticky='w')

        def typed(_event=None, k=key, v=size):
            try:
                node.set_disturbance(k, size=float(v.get()))
            except ValueError:
                pass
            v.set(f'{node.size[k]:g}')            # what was really set
        spin.config(command=typed)
        spin.bind('<Return>', typed)
        spin.bind('<FocusOut>', typed)
        live = tk.Label(box, font=small, width=44, anchor='w')
        live.grid(row=r, column=4, padx=8, sticky='w')
        rows[key] = (switch, size, spin, live)
    bottom = tk.Frame(box)
    bottom.grid(row=len(rows), column=0, columnspan=5, padx=8, pady=(4, 6), sticky='w')
    tk.Button(bottom, text='Disable extras', font=('Helvetica', 10, 'bold'), bg='#455a64',
              fg='white', command=node.disable_extras).pack(side='left')
    tk.Button(bottom, text='Random disturbances', font=('Helvetica', 10, 'bold'), bg='#6a1b9a',
              fg='white', command=node.randomize).pack(side='left', padx=(10, 0))
    tk.Button(bottom, text='Calibrate camera', font=small,
              command=node.calibrate).pack(side='left', padx=(16, 6))
    calibration = tk.Label(bottom, font=small, anchor='w')
    calibration.pack(side='left')

    def refresh():
        for key, (switch, size, spin, live) in rows.items():
            on = node.on[key]
            colour = '#d84315' if on else '#9e9e9e'
            switch.config(text='ON' if on else 'OFF', bg=colour, activebackground=colour,
                          activeforeground='white')
            live.config(text=node.live_disturbance(key), fg='#bf360c' if on else '#616161')
            if spin.focus_get() is not spin:
                size.set(f'{node.size[key]:g}')
        calibration.config(text=node.live_calibration())
    return refresh


def noise_table(node, parent):
    """The noise that is always in the simulation: configured (parameters.yaml) and live."""
    import tkinter as tk
    small = ('Helvetica', 10)
    box = tk.LabelFrame(parent, text='Noise already in the simulation (always on)',
                        font=('Helvetica', 11, 'bold'))
    box.pack(fill='x', padx=10, pady=(4, 10))
    live = []
    for r, (what, configured, _) in enumerate(node.live_noise()):
        tk.Label(box, text=what, font=('Helvetica', 10, 'bold'), anchor='w').grid(
            row=r, column=0, padx=8, pady=3, sticky='w')
        tk.Label(box, text=configured, font=small, fg='#616161', anchor='w').grid(
            row=r, column=1, sticky='w')
        live.append(tk.Label(box, font=small, width=46, anchor='w'))
        live[-1].grid(row=r, column=2, padx=8, sticky='w')

    def refresh():
        for label, (_, _, now) in zip(live, node.live_noise()):
            label.config(text=now)
    return refresh


def window(node):
    """The panel. Left: a speed slider and a Start button per task, Stop, and the car's
    state. Right: the disturbance switches and the noise, with live values."""
    import tkinter as tk
    root = tk.Tk()
    root.title('AMR tasks')
    root.attributes('-topmost', True)
    tasks, right = tk.Frame(root), tk.Frame(root)
    tasks.pack(side='left', anchor='n')
    right.pack(side='left', anchor='n')
    font = ('Helvetica', 14, 'bold')
    warn = tk.Label(tasks, font=('Helvetica', 10), fg='#c62828', wraplength=260, justify='left')

    def task_row(task, colour):
        def set_speed(value):
            node.speeds[task] = float(value)
            fast = task == 2 and node.speeds[2] > node.search_speed + 1e-6
            warn.config(text=(f'Until both boxes are passed the car drives '
                              f'{node.search_speed:.1f} m/s: faster, the ultrasonic would see '
                              'them too late') if fast else '')
        slider = tk.Scale(tasks, label=f'Task {task} speed [m/s]', from_=0.3, to=node.max_speed,
                          resolution=0.1, orient='horizontal', length=260, command=set_speed)
        slider.set(node.speeds[task])
        slider.pack(padx=10, pady=(8, 0))
        tk.Button(tasks, text=f'Start Task {task}', font=font, width=14, bg=colour, fg='white',
                  command=lambda: node.request(task)).pack(padx=10, pady=4)

    task_row(1, '#4caf50')
    task_row(2, '#2196f3')
    warn.pack(padx=10)
    tk.Button(tasks, text='Stop', font=font, width=14, bg='#f44336', fg='white',
              command=lambda: node.request(0)).pack(padx=10, pady=4)
    view = tk.Frame(tasks)
    view.pack(padx=10, pady=(8, 0))
    tk.Label(view, text='Camera:').pack(side='left')
    tk.Button(view, text='Chase', width=8, command=lambda: node.camera(True)).pack(side='left')
    tk.Button(view, text='Free', width=8, command=lambda: node.camera(False)).pack(side='left')
    pictures = tk.Button(tasks, width=22, font=('Helvetica', 10, 'bold'), fg='white',
                         command=lambda: setattr(node, 'pictures', not node.pictures))
    pictures.pack(padx=10, pady=(8, 0))
    status = tk.Label(tasks, font=('Helvetica', 12), width=22)
    status.pack(padx=10, pady=(4, 10))

    refresh = (disturbance_table(node, right), noise_table(node, right))

    def update():
        for r in refresh:
            r()
        on = node.pictures
        colour = '#00897b' if on else '#9e9e9e'
        pictures.config(text='Wrestlers: ON' if on else 'Wrestlers: OFF', bg=colour,
                        activebackground=colour, activeforeground='white')
        status.config(text=('Placing the car...' if node.busy else f'Car: {node.state}')
                      + f'   {node.speed:.2f} m/s')
        root.after(200, update)
    update()
    root.protocol('WM_DELETE_WINDOW', root.destroy)
    root.mainloop()


def main():
    rclpy.init()
    node = TaskPanel()
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()
    try:
        if bool(node.declare_parameter('show_window', True).value):
            window(node)
        else:
            while rclpy.ok():
                time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
