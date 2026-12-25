#!/usr/bin/env python3
"""ROS 2 driver of the real car: the link between the ROS 2 nodes and the ESP32 (section 6).

On the real car this node takes the place of the three simulation-only parts:
  * vehicle_controller (C++, sim)  ->  the same bicycle -> wheel conversion is done here:
        rear wheels: electronic differential for the two motors (same formulas)
        steering:    the centre (bicycle) angle goes to the single MG996R servo
  * wheel_encoders (sim)           ->  /wheel_encoders and /odom/wheel from the real counts
                                       (same message, same dead-reckoning formulas)
  * Gazebo IMU / ultrasonic        ->  /imu/data_raw and /ultrasonic/range from the ESP32

Topics
  in   /velocity, /steering_angle      (std_msgs/Float64)   autonomous_driver, as in the sim
       /manual/cmd   (Float64MultiArray [speed m/s, steering rad])   GUI manual driving
       /hw/test      (Float64MultiArray [duty left, duty right, steering rad])  GUI motor test
       /hw/mode      (String: auto | manual | test | estop)
       /hw/config_update (String, JSON {name: value, ..., "save": true})   GUI calibration
  out  /odom/wheel (nav_msgs/Odometry)   /wheel_encoders (Int64MultiArray [left, right])
       /imu/data_raw (sensor_msgs/Imu)   /ultrasonic/range (sensor_msgs/Range, +inf = no echo)
       /hw/status (String, JSON, 10 Hz)  for the GUI

Safety: /velocity is used only if it is newer than command_timeout (as vehicle_controller);
manual / test commands only if newer than 0.5 s; the ESP32 itself brakes if this node goes
silent for esp_cmd_timeout_ms. "estop" brakes until another mode is chosen.
"""
import glob
import json
import math
import os
import threading
import time
from collections import deque

import rclpy
import serial
import yaml
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Imu, Range
from std_msgs.msg import Float64, Float64MultiArray, Int64MultiArray, String

from amr_ackermann_hw import protocol as P

GYRO_MAX_BIAS = 0.35       # [rad/s] the MPU6050's worst case; this one shows ~0.15
CALIBRATION_FILE = os.path.expanduser('~/.amr/calibration.yaml')

# hardware settings the GUI may change (and save to CALIBRATION_FILE)
CALIBRATABLE = ('encoder_resolution', 'enc_sign_left', 'enc_sign_right', 'motor_sign_left',
                'motor_sign_right', 'wheel_kff', 'wheel_kp', 'wheel_ki', 'wheel_max_duty',
                'servo_center_us', 'servo_us_per_rad', 'servo_min_us', 'servo_max_us',
                'imu_forward_axis', 'imu_left_axis')

GYRO_LSB = 65.5          # LSB per deg/s at +-500 deg/s
ACCEL_LSB = 8192.0       # LSB per g at +-4 g
G = 9.80665
MANUAL_TIMEOUT = 0.5     # s


def param(node, name):
    """Read a parameter that must come from the yaml files (no defaults in code)."""
    node.declare_parameter(name, descriptor=ParameterDescriptor(dynamic_typing=True))
    value = node.get_parameter(name).value
    if value is None:
        raise RuntimeError(f"Parameter '{name}' is missing: set it in config/hardware.yaml "
                           "or amr_ackermann_sim/config/parameters.yaml")
    return value


def axis_vector(spec):
    """'+x' -> (1, 0, 0), '-z' -> (0, 0, -1)"""
    spec = spec.strip().lower()
    sign = -1.0 if spec.startswith('-') else 1.0
    idx = 'xyz'.index(spec[-1])
    v = [0.0, 0.0, 0.0]
    v[idx] = sign
    return v


def imu_rotation(forward, left):
    """Rows: the car's x (front), y (left), z (up) axes in chip coordinates."""
    f, l = axis_vector(forward), axis_vector(left)
    if abs(sum(a * b for a, b in zip(f, l))) > 0.5:
        raise ValueError(f'IMU axes {forward} and {left} are not perpendicular')
    u = [f[1] * l[2] - f[2] * l[1], f[2] * l[0] - f[0] * l[2], f[0] * l[1] - f[1] * l[0]]
    return [f, l, u]


def rotate(R, v):
    return [sum(R[i][k] * v[k] for k in range(3)) for i in range(3)]


def find_port():
    by_id = sorted(glob.glob('/dev/serial/by-id/*'))
    for p in by_id:
        name = os.path.basename(p).lower()
        if any(k in name for k in ('cp210', 'ch34', '1a86', 'silicon_labs', 'esp')):
            return p
    if by_id:
        return by_id[0]
    for pattern in ('/dev/ttyUSB*', '/dev/ttyACM*'):
        found = sorted(glob.glob(pattern))
        if found:
            return found[0]
    return None


class Esp32Bridge(Node):
    def __init__(self):
        super().__init__('esp32_bridge')
        p = lambda name: param(self, name)                       # noqa: E731
        self.wheelbase = float(p('wheelbase'))
        self.track = float(p('track_width'))
        kingpin = float(p('kingpin_spacing'))
        max_wheel_angle = float(p('max_steering_angle'))
        self.max_velocity = float(p('max_velocity'))
        self.cmd_timeout = float(p('command_timeout'))
        # same limit as vehicle_controller: the inner wheel reaches max_steering_angle
        self.max_center = math.atan(self.wheelbase / (
            self.wheelbase / math.tan(max_wheel_angle) + kingpin / 2.0))
        self.speed_window = int(p('encoder_speed_window'))
        self.us_fov = math.radians(float(p('ultrasonic_fov_deg')))
        self.us_min = float(p('ultrasonic_min_range'))
        self.us_max = float(p('ultrasonic_max_range'))
        self.gyro_var = float(p('imu_gyro_noise_std')) ** 2
        self.accel_var = float(p('imu_accel_noise_std')) ** 2
        # gyro bias: re-learned whenever the car stands still (it drifts as the chip warms up)
        self.still_time = float(p('gyro_still_time'))
        self.gyro_bias_tau = float(p('gyro_bias_tau'))
        self.gyro_still_range = float(p('gyro_still_range'))
        self.gyro_bias = [0.0, 0.0, 0.0]
        self.gyro_bias_n = 0
        self.gyro_recent = deque(maxlen=25)
        self.gyro_off_n = 0             # quiet samples in a row that do not fit the known bias
        self.quiet_n = 0
        self.gyro_ok = False
        self.last_move_t = -math.inf
        self.prev_counts = None
        self.port_param = str(p('serial_port'))
        self.baud = int(p('serial_baud'))
        self.esp_timeout_ms = int(p('esp_cmd_timeout_ms'))
        rate = float(p('command_rate'))

        self.cal = {name: p(name) for name in CALIBRATABLE}
        self.load_calibration()
        self.apply_calibration()

        # inputs
        self.lock = threading.Lock()
        self.mode = 'auto'
        self.auto_v = self.auto_steer = 0.0
        self.auto_v_t = self.auto_s_t = 0.0
        self.manual = (0.0, 0.0, 0.0)          # speed, steering, time
        self.test = (0.0, 0.0, 0.0, 0.0)       # duty L, duty R, steering, time
        self.last_cmd = (0.0, 0.0, 0.0, P.MODE_BRAKE)
        self.create_subscription(Float64, '/velocity', self.on_velocity, 10)
        self.create_subscription(Float64, '/steering_angle', self.on_steering, 10)
        self.create_subscription(Float64MultiArray, '/manual/cmd', self.on_manual, 10)
        self.create_subscription(Float64MultiArray, '/hw/test', self.on_test, 10)
        self.create_subscription(String, '/hw/mode', self.on_mode, 10)
        self.create_subscription(String, '/hw/config_update', self.on_config_update, 10)

        # outputs
        self.enc_pub = self.create_publisher(Int64MultiArray, '/wheel_encoders', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom/wheel', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data_raw', 50)
        self.range_pub = self.create_publisher(Range, '/ultrasonic/range', 10)
        self.status_pub = self.create_publisher(String, '/hw/status', 10)

        # odometry state (same as the sim's wheel_encoders node)
        self.prev = None
        self.window = deque(maxlen=self.speed_window)
        self.x = self.y = self.yaw = 0.0
        self.v = self.w = 0.0
        self.v_left = self.v_right = 0.0

        # link state
        self.ser = None
        self.port = None
        self.write_lock = threading.Lock()
        self.reader = P.FrameReader()
        self.last_tm = None
        self.last_tm_time = 0.0
        self.reset_time = 0.0
        self.tm_count = 0
        self.tm_rate = 0.0
        self.lost_frames = 0
        self.last_seq = None
        self.last_us_seq = None
        self.us_range = float('inf')
        self.imu_car = ([0.0] * 3, [0.0] * 3)
        self.esp_log = deque(maxlen=8)
        self.last_config_sent = 0.0
        self.esp_epoch = None                  # unwrapping of the 32-bit microsecond clock
        self.esp_prev_us = None
        self.offsets = deque(maxlen=200)       # (pi time - esp time) samples [ns]

        self.running = True
        self.thread = threading.Thread(target=self.serial_loop, daemon=True)
        self.thread.start()
        self.create_timer(1.0 / rate, self.send_command)
        self.create_timer(0.1, self.publish_status)
        self.create_timer(1.0, self.update_rate)
        self.get_logger().info(
            f'ESP32 bridge: max centre steering {math.degrees(self.max_center):.1f} deg, '
            f'{self.cal["encoder_resolution"] * 1000:.3f} mm/count, port {self.port_param}')

    # ---------------- calibration ----------------
    def load_calibration(self):
        try:
            with open(CALIBRATION_FILE) as f:
                saved = yaml.safe_load(f) or {}
        except FileNotFoundError:
            return
        for k, v in saved.items():
            if k in CALIBRATABLE:
                self.cal[k] = v
        self.get_logger().info(f'Calibration loaded from {CALIBRATION_FILE}')

    def save_calibration(self):
        os.makedirs(os.path.dirname(CALIBRATION_FILE), exist_ok=True)
        with open(CALIBRATION_FILE, 'w') as f:
            yaml.safe_dump(dict(self.cal), f, sort_keys=True)
        self.get_logger().info(f'Calibration saved to {CALIBRATION_FILE}')

    def apply_calibration(self):
        self.res = float(self.cal['encoder_resolution'])
        self.R = imu_rotation(str(self.cal['imu_forward_axis']), str(self.cal['imu_left_axis']))

    def esp_config(self):
        c = self.cal
        return {
            'm_per_count': float(c['encoder_resolution']),
            'enc_sign_left': int(c['enc_sign_left']), 'enc_sign_right': int(c['enc_sign_right']),
            'motor_sign_left': int(c['motor_sign_left']),
            'motor_sign_right': int(c['motor_sign_right']),
            'kp': float(c['wheel_kp']), 'ki': float(c['wheel_ki']), 'kff': float(c['wheel_kff']),
            'max_duty': float(c['wheel_max_duty']),
            'servo_center_us': float(c['servo_center_us']),
            'servo_us_per_rad': float(c['servo_us_per_rad']),
            'servo_min_us': float(c['servo_min_us']), 'servo_max_us': float(c['servo_max_us']),
            'max_steer_rad': float(self.max_center),
            'speed_window_s': 0.02,
            'cmd_timeout_ms': self.esp_timeout_ms,
        }

    def on_config_update(self, msg):
        try:
            update = json.loads(msg.data)
        except ValueError:
            self.get_logger().warn('Bad /hw/config_update (not JSON)')
            return
        with self.lock:
            for k, v in update.items():
                if k in CALIBRATABLE:
                    old = self.cal[k]
                    self.cal[k] = type(old)(v) if not isinstance(old, str) else str(v)
            try:
                self.apply_calibration()
            except ValueError as e:
                self.get_logger().error(str(e))
                return
        self.send_config()
        if update.get('save'):
            self.save_calibration()

    # ---------------- inputs ----------------
    def on_velocity(self, m):
        self.auto_v = max(-self.max_velocity, min(self.max_velocity, m.data))
        self.auto_v_t = time.monotonic()

    def on_steering(self, m):
        self.auto_steer = max(-self.max_center, min(self.max_center, m.data))
        self.auto_s_t = time.monotonic()

    def on_manual(self, m):
        if len(m.data) >= 2:
            self.manual = (float(m.data[0]), float(m.data[1]), time.monotonic())

    def on_test(self, m):
        if len(m.data) >= 3:
            self.test = (float(m.data[0]), float(m.data[1]), float(m.data[2]), time.monotonic())

    def on_mode(self, m):
        if m.data in ('auto', 'manual', 'test', 'estop'):
            if m.data != self.mode:
                self.get_logger().info(f'Mode: {m.data}')
            self.mode = m.data

    # ---------------- bicycle -> wheels (same as vehicle_controller) ----------------
    def rear_wheel_speeds(self, v, delta):
        left = right = v
        if abs(delta) >= 1e-4:
            R = self.wheelbase / math.tan(abs(delta))
            omega = v / R
            inner = omega * (R - self.track / 2.0)
            outer = omega * (R + self.track / 2.0)
            left, right = (inner, outer) if delta > 0.0 else (outer, inner)
            peak = max(abs(left), abs(right))
            if peak > self.max_velocity:
                left *= self.max_velocity / peak
                right *= self.max_velocity / peak
        return left, right

    def send_command(self):
        now = time.monotonic()
        mode = self.mode
        if mode == 'auto':
            v = self.auto_v if now - self.auto_v_t < self.cmd_timeout else 0.0
            s = self.auto_steer if now - self.auto_s_t < self.cmd_timeout else 0.0
            left, right = self.rear_wheel_speeds(v, s)
            cmd = (left, right, s, P.MODE_SPEED)
        elif mode == 'manual' and now - self.manual[2] < MANUAL_TIMEOUT:
            v = max(-self.max_velocity, min(self.max_velocity, self.manual[0]))
            s = max(-self.max_center, min(self.max_center, self.manual[1]))
            left, right = self.rear_wheel_speeds(v, s)
            cmd = (left, right, s, P.MODE_SPEED)
        elif mode == 'test' and now - self.test[3] < MANUAL_TIMEOUT:
            cmd = (self.test[0], self.test[1],
                   max(-self.max_center, min(self.max_center, self.test[2])), P.MODE_PWM_TEST)
        else:                                        # estop, or manual / test gone quiet
            cmd = (0.0, 0.0, 0.0, P.MODE_BRAKE)
        self.last_cmd = cmd
        self.write(P.encode_command(*cmd))

    # ---------------- serial ----------------
    def write(self, frame):
        with self.write_lock:
            if self.ser is None:
                return
            try:
                self.ser.write(frame)
            except (serial.SerialException, OSError):
                pass                                 # the reader thread reconnects

    def send_config(self):
        self.last_config_sent = time.monotonic()
        with self.lock:
            frame = P.encode_config(self.esp_config())
        self.write(frame)

    @staticmethod
    def pulse_reset(ser):
        """ESP32 DevKit auto-reset circuit: RTS drives EN, DTR drives IO0.
        Keep IO0 high (DTR off) and pulse EN low, so it boots its own program."""
        try:
            ser.dtr = False
            ser.rts = True
            time.sleep(0.1)
            ser.rts = False
        except (serial.SerialException, OSError):
            return                                   # no modem lines (e.g. a test pty)
        time.sleep(0.6)                              # boot time
        ser.reset_input_buffer()

    def open_and_reset(self, port):
        # DTR/RTS are set BEFORE the port opens, otherwise opening it can put the
        # ESP32 into download mode (no program running, garbage on the link)
        ser = serial.Serial()
        ser.port = port
        ser.baudrate = self.baud
        ser.timeout = 0.02
        ser.dtr = False
        ser.rts = False
        ser.open()
        self.pulse_reset(ser)
        return ser

    def serial_loop(self):
        while self.running:
            if self.ser is None:
                port = self.port_param if self.port_param != 'auto' else find_port()
                if port is None:
                    time.sleep(1.0)
                    continue
                try:
                    ser = self.open_and_reset(port)
                except (serial.SerialException, OSError) as e:
                    self.get_logger().warn(f'Cannot open {port}: {e}', throttle_duration_sec=10)
                    time.sleep(1.0)
                    continue
                with self.write_lock:
                    self.ser = ser
                self.port = port
                self.reader = P.FrameReader()
                self.esp_epoch = self.esp_prev_us = None
                self.offsets.clear()
                self.get_logger().info(f'ESP32 connected on {port}')
                self.send_config()
                self.reset_time = time.monotonic()
            elif (time.monotonic() - self.reset_time > 3.0
                  and time.monotonic() - self.last_tm_time > 3.0):
                # port open but no valid telemetry: the ESP32 is stuck (e.g. it booted
                # into download mode at power-up). Reset it into its normal program.
                # close and reopen the port (as a fresh start does: this is what
                # recovers the link after a Pi boot; a reset alone did not)
                self.get_logger().warn('No telemetry from ESP32 for 3 s: reopening the port')
                with self.write_lock:
                    try:
                        self.ser.close()
                    except Exception:                # noqa: BLE001
                        pass
                    self.ser = None
                self.last_tm = None
                time.sleep(0.5)
                continue
            try:
                data = self.ser.read(max(1, self.ser.in_waiting))
            except (serial.SerialException, OSError) as e:
                self.get_logger().error(f'ESP32 link lost: {e}')
                with self.write_lock:
                    try:
                        self.ser.close()
                    except Exception:                # noqa: BLE001
                        pass
                    self.ser = None
                self.last_tm = None
                time.sleep(0.5)
                continue
            if not data:
                continue
            recv_ns = self.get_clock().now().nanoseconds
            for msg_type, payload in self.reader.feed(data):
                if msg_type == P.MSG_TELEMETRY:
                    tm = P.decode_telemetry(payload)
                    if tm is not None:
                        self.on_telemetry(tm, recv_ns)
                elif msg_type == P.MSG_TEXT:
                    text = payload.decode('utf-8', 'replace')
                    self.esp_log.append(text)
                    self.get_logger().info(f'ESP32: {text}')

    def esp_time_to_ros(self, t_us, recv_ns):
        """ESP32 microsecond clock -> ROS time. The offset is the smallest (Pi - ESP)
        difference seen recently: the frame that arrived fastest."""
        if self.esp_prev_us is not None and t_us < self.esp_prev_us - 2**31:
            self.esp_epoch += 2**32                  # 32-bit microsecond counter wrapped
        if self.esp_epoch is None:
            self.esp_epoch = 0
        self.esp_prev_us = t_us
        esp_ns = (self.esp_epoch + t_us) * 1000
        self.offsets.append(recv_ns - esp_ns)
        return Time(nanoseconds=esp_ns + min(self.offsets)).to_msg()

    def on_telemetry(self, tm, recv_ns):
        stamp = self.esp_time_to_ros(tm['t_us'], recv_ns)
        if self.last_seq is not None:
            self.lost_frames += (tm['seq'] - self.last_seq - 1) % 256
        self.last_seq = tm['seq']
        self.last_tm = tm
        self.last_tm_time = time.monotonic()
        self.tm_count += 1
        if not tm['flags'] & P.FLAG_CONFIGURED and time.monotonic() - self.last_config_sent > 0.5:
            self.send_config()                       # the ESP32 was reset

        self.publish_odometry(tm, stamp)
        if tm['flags'] & P.FLAG_IMU_OK:
            self.publish_imu(tm, stamp)
        if tm['us_seq'] != self.last_us_seq:
            self.last_us_seq = tm['us_seq']
            self.publish_range(tm, stamp)

    def publish_odometry(self, tm, stamp):
        """Same dead reckoning as the simulation's wheel_encoders node."""
        left, right = tm['enc_left'], tm['enc_right']
        if self.prev_counts != (left, right):
            self.prev_counts = (left, right)
            self.last_move_t = time.monotonic()
        self.enc_pub.publish(Int64MultiArray(data=[left, right]))
        # ESP32 clock: the ROS stamp shifts when the Pi is busy, which doubled the speed at times
        t = (self.esp_epoch + tm['t_us']) * 1e-6
        if self.prev is None:
            self.prev = (t, left, right)
            return
        dt = t - self.prev[0]
        if dt <= 0.0:                                # the ESP32 was reset
            self.prev = (t, left, right)
            self.window.clear()
            return
        dl = (left - self.prev[1]) * self.res
        dr = (right - self.prev[2]) * self.res
        self.prev = (t, left, right)
        ds = (dl + dr) / 2.0
        dyaw = (dr - dl) / self.track
        self.x += ds * math.cos(self.yaw + dyaw / 2.0)
        self.y += ds * math.sin(self.yaw + dyaw / 2.0)
        self.yaw = math.atan2(math.sin(self.yaw + dyaw), math.cos(self.yaw + dyaw))

        self.window.append((t, left, right))
        t0, l0, r0 = self.window[0]
        span = t - t0
        if span <= 0.0:
            return
        self.v_left = (left - l0) * self.res / span
        self.v_right = (right - r0) * self.res / span
        self.v = (self.v_left + self.v_right) / 2.0
        self.w = (self.v_right - self.v_left) / self.track

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        odom.twist.twist.linear.x = self.v
        odom.twist.twist.angular.z = self.w
        sv = self.res / span                         # one count over the window
        odom.twist.covariance[0] = sv * sv
        odom.twist.covariance[35] = (2 * sv / self.track) ** 2
        self.odom_pub.publish(odom)

    def remove_gyro_bias(self, gyro):
        """Learn the gyro's zero while the car stands and take it off.
        Still = no encoder counts AND a quiet, plausible yaw gyro (a car turned or carried by
        hand has no counts either: that rotation must not be learned). The first bias needs a
        whole quiet second. A known bias that does not fit for 1.5 quiet seconds is wrong (the
        car was handled during start-up) and is learned again. gyro_ok = the zero can be trusted."""
        self.gyro_recent.append(gyro[2])            # yaw axis: the one the EKF uses
        quiet = (time.monotonic() - self.last_move_t > self.still_time
                 and len(self.gyro_recent) == self.gyro_recent.maxlen
                 and max(self.gyro_recent) - min(self.gyro_recent) < self.gyro_still_range
                 and abs(gyro[2]) < GYRO_MAX_BIAS)
        self.quiet_n = self.quiet_n + 1 if quiet else 0
        rate = max(self.tm_rate, 50.0)
        learn = quiet and (self.gyro_bias_n > 0 or self.quiet_n > rate)
        if quiet and self.gyro_bias_n > 100:
            if abs(gyro[2] - self.gyro_bias[2]) < self.gyro_still_range:
                self.gyro_off_n = 0
            else:
                self.gyro_off_n += 1
                learn = self.gyro_off_n > 1.5 * rate
                if learn:
                    self.get_logger().warn(f'Gyro bias learned again: {self.gyro_bias[2]:+.3f} '
                                           f'-> {gyro[2]:+.3f} rad/s')
                    self.gyro_off_n = self.gyro_bias_n = 0
        elif not quiet:
            self.gyro_off_n = 0
        self.gyro_ok = self.gyro_bias_n > 50 and self.gyro_off_n < 30
        if not learn:
            return [g - b for g, b in zip(gyro, self.gyro_bias)]
        self.gyro_bias_n += 1
        a = max(1.0 / self.gyro_bias_n, 1.0 / (self.gyro_bias_tau * rate))
        self.gyro_bias = [b + a * (g - b) for b, g in zip(self.gyro_bias, gyro)]
        return [0.0, 0.0, 0.0]

    def publish_imu(self, tm, stamp):
        gyro = rotate(self.R, [math.radians(tm[k] / GYRO_LSB) for k in ('gx', 'gy', 'gz')])
        gyro = self.remove_gyro_bias(gyro)
        acc = rotate(self.R, [tm[k] / ACCEL_LSB * G for k in ('ax', 'ay', 'az')])
        self.imu_car = (gyro, acc)
        m = Imu()
        m.header.stamp = stamp
        m.header.frame_id = 'imu_link'
        m.orientation_covariance[0] = -1.0           # no orientation from a raw MPU6050
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = gyro
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = acc
        for i in (0, 4, 8):
            m.angular_velocity_covariance[i] = self.gyro_var
            m.linear_acceleration_covariance[i] = self.accel_var
        self.imu_pub.publish(m)

    def publish_range(self, tm, stamp):
        r = Range()
        r.header.stamp = stamp
        r.header.frame_id = 'ultrasonic_link'
        r.radiation_type = Range.ULTRASOUND
        r.field_of_view = self.us_fov
        r.min_range = self.us_min
        r.max_range = self.us_max
        dist = float('inf') if tm['us_mm'] == 0xFFFF else tm['us_mm'] / 1000.0
        if dist > self.us_max:
            dist = float('inf')
        r.range = dist
        self.us_range = dist
        self.range_pub.publish(r)

    # ---------------- status for the GUI ----------------
    def update_rate(self):
        self.tm_rate = self.tm_count
        self.tm_count = 0

    def publish_status(self):
        tm = self.last_tm
        connected = tm is not None and time.monotonic() - self.last_tm_time < 0.5
        gyro, acc = self.imu_car
        status = {
            'connected': connected, 'port': self.port, 'mode': self.mode,
            'rate_hz': self.tm_rate, 'lost_frames': self.lost_frames,
            'bad_frames': self.reader.bad_frames,
            'cmd': {'left': self.last_cmd[0], 'right': self.last_cmd[1],
                    'steer': self.last_cmd[2], 'mode': self.last_cmd[3]},
            'v_left': self.v_left, 'v_right': self.v_right, 'v': self.v, 'w': self.w,
            'odom': [self.x, self.y, self.yaw],
            'gyro': gyro, 'accel': acc,
            'ultrasonic': None if math.isinf(self.us_range) else self.us_range,
            'calibration': dict(self.cal),
            'max_center_deg': math.degrees(self.max_center),
            'esp_log': list(self.esp_log),
        }
        if tm is not None:
            status.update({
                'enc_left': tm['enc_left'], 'enc_right': tm['enc_right'],
                'pwm_left': tm['pwm_left'] / 1000.0, 'pwm_right': tm['pwm_right'] / 1000.0,
                'servo_us': tm['servo_us'], 'esp_cpu': tm['cpu_load'],
                'imu_ok': bool(tm['flags'] & P.FLAG_IMU_OK),
                'gyro_ok': self.gyro_ok,
                'esp_timeout': bool(tm['flags'] & P.FLAG_CMD_TIMEOUT),
                'motors_on': bool(tm['flags'] & P.FLAG_MOTORS_ON),
                'configured': bool(tm['flags'] & P.FLAG_CONFIGURED),
            })
        self.status_pub.publish(String(data=json.dumps(status)))

    def destroy_node(self):
        self.running = False
        try:
            self.write(P.encode_command(0.0, 0.0, 0.0, P.MODE_BRAKE))
        finally:
            super().destroy_node()


def main():
    rclpy.init()
    node = Esp32Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
