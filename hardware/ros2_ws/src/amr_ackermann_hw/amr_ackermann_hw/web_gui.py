#!/usr/bin/env python3
"""Web GUI of the real car: full control from a laptop or phone browser.

Open  http://10.42.0.1:8080  while connected to the car's Wi-Fi "AMR-CAR".

The page (web/index.html) talks to this node over plain HTTP:
  GET  /                    the page
  GET  /api/state           everything the page shows, as JSON (polled ~10 times a second)
  GET  /stream/camera       MJPEG of /camera/image_raw
  GET  /stream/lane         MJPEG of /lane/debug_image (what the lane detector sees)
  POST /api/task            {"task": 1 | 2 | 0}   -> /task/start  (same as the sim's Start buttons)
  POST /api/speeds          {"t1": m/s, "t2": m/s} -> /task/speeds
  POST /api/sure_echo       {"d": m} -> /task/sure_echo
  POST /api/echo_first      {"on": true/false} -> /task/echo_first
  POST /api/mode            {"mode": "auto" | "manual" | "test" | "estop"} -> /hw/mode
  POST /api/manual          {"v": m/s, "steer": rad}               -> /manual/cmd
  POST /api/test            {"left": duty, "right": duty, "steer": rad} -> /hw/test
  POST /api/config          {name: value, ..., "save": true}        -> /hw/config_update
  POST /api/log             {"on": true | false}  CSV log of the run in ~/amr_logs
  POST /api/shutdown        {"confirm": "shutdown"}  shuts the Raspberry Pi down (not in a run)
  GET  /api/logs, /logs/<file>   list / download the CSV logs

It is a ROS 2 node like the others: it only publishes and subscribes topics. The image
topics are subscribed only while a browser shows them (the lane detector draws its debug
image only when someone subscribes, which costs CPU).
"""
import csv
import json
import math
import os
import subprocess
import threading
import time
from collections import deque
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import unquote

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import Bool, Float64, Float64MultiArray, Int32, String

LOG_DIR = os.path.expanduser('~/amr_logs')
TRACK_FILE = os.path.expanduser('~/.amr/track.json')    # the track chosen last
LEARNED = ('steering_offset', 'camera_yaw', 'camera_tilt', 'camera_roll')   # /compensation/...


def param(node, name):
    node.declare_parameter(name, descriptor=ParameterDescriptor(dynamic_typing=True))
    value = node.get_parameter(name).value
    if value is None:
        raise RuntimeError(f"Parameter '{name}' is missing: set it in config/hardware.yaml")
    return value

GYRO_WAIT = 'NOT STARTED: leave the car still for 3 s (gyro zero)'
SURE_ECHO_MIN, SURE_ECHO_MAX = 0.2, 1.3      # [m] ends of the slider


class Stream:
    """Latest JPEG of one image topic, handed to every browser that watches it."""

    def __init__(self):
        self.cond = threading.Condition()
        self.jpeg = None
        self.clients = 0
        self.last_encode = 0.0
        self.frames = 0
        self.fps = 0.0

    def put(self, jpeg):
        with self.cond:
            self.jpeg = jpeg
            self.frames += 1
            self.cond.notify_all()


class WebGui(Node):
    def __init__(self):
        super().__init__('web_gui')
        p = lambda name: param(self, name)                         # noqa: E731
        self.port = int(p('gui_port'))
        self.stream_period = 1.0 / float(p('gui_stream_fps'))
        self.jpeg_quality = int(p('gui_jpeg_quality'))
        self.log_period = 1.0 / float(p('log_rate'))
        self.sensor_x = float(p('wheelbase')) + float(p('front_overhang'))
        self.merge = float(p('env_obstacle_merge'))
        self.speeds = [float(p('task1_speed')), float(p('task2_speed'))]
        self.max_velocity = float(p('max_velocity'))
        # an obstacle must be heard from further away than this [m]. Not stored: after every
        # start of the car it is the tested value again
        self.sure_echo_default = self.sure_echo = float(p('obstacle_far_echo'))
        # obstacle priority: False = ultrasonic AND camera, True = ultrasonic. Not stored either
        self.echo_first = False
        # name: [length of the tapes, how far past their end to stop, how near to that place an
        # end seen by the camera is believed]
        self.tracks = {'college': [float(p('tape_length')), float(p('finish_overrun')),
                                   float(p('finish_search_window'))],
                       'home': [float(v) for v in p('track_home')]}
        self.track = read_json(TRACK_FILE)
        if self.track not in self.tracks:
            self.track = 'college'
        self.camera_file = os.path.expanduser(str(p('camera_calibration_file')))
        self.camera_calibrated = False
        self.learned = dict.fromkeys(LEARNED)
        self.tape_end = None              # distance, 1 = it ends there
        self.html_path = os.path.join(get_package_share_directory('amr_ackermann_hw'),
                                      'web', 'index.html')

        self.lock = threading.Lock()
        self.hw = {}
        self.driver_state = 'no driver'
        self.lane = None                  # offset, heading, width
        self.lane_valid = False
        self.lane_time = 0.0
        self.obstacle_detected = False
        self.obstacle_distance = None
        self.pose = None                  # x, y, yaw, v, w
        self.path = deque(maxlen=3000)
        self.obstacles = []               # [x, y] in odom
        self.cmd_v = self.cmd_steer = 0.0
        self.run_start = None
        self.run_time = None
        self.task = 0
        self.history = deque(maxlen=200)  # speed plot: t, v target, v measured
        self.camera_rx = 0
        self.camera_fps = 0.0

        self.pub_start = self.create_publisher(Int32, '/task/start', 10)
        self.pub_speeds = self.create_publisher(Float64MultiArray, '/task/speeds', 10)
        self.pub_sure_echo = self.create_publisher(Float64, '/task/sure_echo', 10)
        self.pub_echo_first = self.create_publisher(Bool, '/task/echo_first', 10)
        self.pub_mode = self.create_publisher(String, '/hw/mode', 10)
        self.pub_manual = self.create_publisher(Float64MultiArray, '/manual/cmd', 10)
        self.pub_test = self.create_publisher(Float64MultiArray, '/hw/test', 10)
        self.pub_config = self.create_publisher(String, '/hw/config_update', 10)
        self.pub_track = self.create_publisher(Float64MultiArray, '/task/track', 10)
        self.pub_calibrate = self.create_publisher(Bool, '/camera/calibrate', 10)

        self.create_subscription(String, '/hw/status', self.on_hw, 10)
        self.create_subscription(String, '/driver/state', self.on_state, 10)
        self.create_subscription(Vector3Stamped, '/lane/measurement', self.on_lane, 10)
        self.create_subscription(Bool, '/lane/valid', self.on_lane_valid, 10)
        self.create_subscription(Bool, '/obstacle/detected', self.on_obstacle_detected, 10)
        self.create_subscription(Float64, '/obstacle/distance', self.on_obstacle_distance, 10)
        self.create_subscription(Odometry, '/odom/filtered', self.on_ekf, 20)
        self.create_subscription(Float64, '/velocity', self.on_cmd_v, 10)
        self.create_subscription(Float64, '/steering_angle', self.on_cmd_steer, 10)
        for name in LEARNED:
            self.create_subscription(Float64, f'/compensation/{name}',
                                     lambda m, n=name: self.learned.update({n: m.data}), 10)
        self.create_subscription(Vector3Stamped, '/lane/tape_end', self.on_tape_end, 10)
        self.create_timer(1.0, self.keep_informed)
        # camera frame rate from the small camera_info message (never the 1 MB raw image:
        # deserializing every raw frame in Python starves the HTTP threads)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_camera_count, 1)

        self.streams = {'camera': Stream(), 'lane': Stream()}
        self.image_subs = {'camera': None, 'lane': None}
        # the camera stream uses camera_ros' own JPEG topic: no decoding / encoding here
        self.image_topics = {'camera': ('/camera/image_raw/compressed', CompressedImage),
                             'lane': ('/lane/debug_image', Image)}
        self.create_timer(1.0, self.manage_streams)

        self.log_file = None
        self.log_writer = None
        self.log_name = None
        self.create_timer(self.log_period, self.write_log)

        # tell the driver the slider speeds once everything is up
        self.create_timer(2.0, self.publish_speeds_once)
        self.speeds_sent = False

        handler = make_handler(self)
        ThreadingHTTPServer.request_queue_size = 64
        self.server = ThreadingHTTPServer(('0.0.0.0', self.port), handler)
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.get_logger().info(f'Web GUI on http://<car>:{self.port}  (hotspot: '
                               f'http://10.42.0.1:{self.port})')

    # ---------------- subscriptions ----------------
    def on_hw(self, m):
        try:
            hw = json.loads(m.data)
        except ValueError:
            return
        with self.lock:
            self.hw = hw
            if self.driver_state == GYRO_WAIT and hw.get('gyro_ok'):
                self.driver_state = 'IDLE'
            target = 0.5 * (hw['cmd']['left'] + hw['cmd']['right']) if hw['cmd']['mode'] == 1 \
                else 0.0
            self.history.append((time.time(), target, hw.get('v', 0.0)))

    def on_state(self, m):
        now = time.time()
        with self.lock:
            old = self.driver_state
            self.driver_state = m.data
            state = m.data.split()[0] if m.data else ''
            if old.split()[:1] == ['WAIT'] and state not in ('WAIT', 'IDLE', 'DONE'):
                self.run_start = now                 # the car drives off
                self.run_time = None
            if self.run_start is not None and state in ('DONE', 'IDLE') and self.run_time is None:
                self.run_time = now - self.run_start

    def on_lane(self, m):
        with self.lock:
            self.lane = (m.vector.x, m.vector.y, m.vector.z)
            self.lane_time = time.time()

    def on_tape_end(self, m):
        self.tape_end = m.vector.x, m.vector.y

    def keep_informed(self):
        """Once a second: a driver that was started again must know the speeds and the track."""
        self.pub_speeds.publish(Float64MultiArray(data=list(self.speeds)))
        self.pub_track.publish(Float64MultiArray(data=self.tracks[self.track]))
        self.pub_sure_echo.publish(Float64(data=self.sure_echo))
        self.pub_echo_first.publish(Bool(data=self.echo_first))
        self.camera_calibrated = read_json(self.camera_file) is not None

    def on_lane_valid(self, m):
        self.lane_valid = m.data

    def on_obstacle_detected(self, m):
        self.obstacle_detected = m.data

    def on_obstacle_distance(self, m):
        d = m.data
        with self.lock:
            self.obstacle_distance = None if math.isinf(d) or math.isnan(d) else d
            if self.obstacle_distance is not None and self.pose is not None:
                x, y, yaw = self.pose[:3]
                r = d + self.sensor_x
                ox, oy = x + r * math.cos(yaw), y + r * math.sin(yaw)
                for o in self.obstacles:
                    if math.hypot(o[0] - ox, o[1] - oy) < self.merge:
                        o[0] = 0.8 * o[0] + 0.2 * ox
                        o[1] = 0.8 * o[1] + 0.2 * oy
                        break
                else:
                    self.obstacles.append([ox, oy])

    def on_ekf(self, m):
        q = m.pose.pose.orientation
        yaw = 2.0 * math.atan2(q.z, q.w)
        x, y = m.pose.pose.position.x, m.pose.pose.position.y
        with self.lock:
            self.pose = (x, y, yaw, m.twist.twist.linear.x, m.twist.twist.angular.z)
            if not self.path or math.hypot(x - self.path[-1][0], y - self.path[-1][1]) > 0.02:
                self.path.append((x, y))

    def on_cmd_v(self, m):
        self.cmd_v = m.data

    def on_cmd_steer(self, m):
        self.cmd_steer = m.data

    def on_camera_count(self, _m):
        self.camera_rx += 1

    # ---------------- image streams ----------------
    def manage_streams(self):
        """Once a second: subscribe the image topics only while a browser watches them."""
        self.camera_fps = self.camera_rx
        self.camera_rx = 0
        for name, stream in self.streams.items():
            stream.fps, stream.frames = stream.frames, 0
            want = stream.clients > 0
            sub = self.image_subs[name]
            if want and sub is None:
                topic, msg_type = self.image_topics[name]
                self.image_subs[name] = self.create_subscription(
                    msg_type, topic, lambda m, n=name: self.on_image(n, m), 1)
            elif not want and sub is not None:
                self.destroy_subscription(sub)
                self.image_subs[name] = None

    def on_image(self, name, msg):
        stream = self.streams[name]
        now = time.monotonic()
        if now - stream.last_encode < self.stream_period:
            return
        stream.last_encode = now
        if isinstance(msg, CompressedImage):
            if 'jpeg' in msg.format or 'jpg' in msg.format:
                stream.put(bytes(msg.data))
            return
        if msg.encoding not in ('rgb8', 'bgr8'):
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step // 3, 3)
        img = img[:, :msg.width]
        if msg.encoding == 'rgb8':
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        ok, jpeg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
        if ok:
            stream.put(jpeg.tobytes())

    # ---------------- commands from the page ----------------
    def publish_speeds_once(self):
        if not self.speeds_sent:
            self.pub_speeds.publish(Float64MultiArray(data=list(self.speeds)))
            self.speeds_sent = True

    def handle_post(self, path, body):
        if path == '/api/task':
            task = int(body.get('task', 0))
            if task in (1, 2) and not self.hw.get('gyro_ok', True):
                # the driver would steer against a turn that is not there
                self.driver_state = GYRO_WAIT
                self.get_logger().warn(GYRO_WAIT)
                return True
            if task in (1, 2):
                self.pub_mode.publish(String(data='auto'))
                self.pub_speeds.publish(Float64MultiArray(data=list(self.speeds)))
                with self.lock:
                    self.path.clear()
                    self.obstacles.clear()
                    self.run_start = None
                    self.run_time = None
                    self.task = task
            self.pub_start.publish(Int32(data=task if task in (1, 2) else 0))
        elif path == '/api/speeds':
            self.speeds = [max(0.0, min(self.max_velocity, float(body['t1']))),
                           max(0.0, min(self.max_velocity, float(body['t2'])))]
            self.pub_speeds.publish(Float64MultiArray(data=list(self.speeds)))
        elif path == '/api/sure_echo':
            self.sure_echo = max(SURE_ECHO_MIN, min(SURE_ECHO_MAX, float(body['d'])))
            self.pub_sure_echo.publish(Float64(data=self.sure_echo))
        elif path == '/api/echo_first':
            self.echo_first = body['on'] is True
            self.pub_echo_first.publish(Bool(data=self.echo_first))
        elif path == '/api/mode':
            mode = str(body.get('mode'))
            if mode in ('manual', 'test', 'estop'):
                self.pub_start.publish(Int32(data=0))     # the driver stops (IDLE)
            self.pub_mode.publish(String(data=mode))
        elif path == '/api/estop':
            self.pub_start.publish(Int32(data=0))
            self.pub_mode.publish(String(data='estop'))
        elif path == '/api/manual':
            self.pub_manual.publish(Float64MultiArray(
                data=[float(body.get('v', 0.0)), float(body.get('steer', 0.0))]))
        elif path == '/api/test':
            self.pub_test.publish(Float64MultiArray(
                data=[float(body.get('left', 0.0)), float(body.get('right', 0.0)),
                      float(body.get('steer', 0.0))]))
        elif path == '/api/config':
            self.pub_config.publish(String(data=json.dumps(body)))
        elif path == '/api/track':
            if body['name'] not in self.tracks:
                raise ValueError('unknown track')
            self.track = body['name']
            os.makedirs(os.path.dirname(TRACK_FILE), exist_ok=True)
            with open(TRACK_FILE + '.new', 'w') as f:       # a power cut must not empty it
                json.dump(self.track, f)
                f.flush()
                os.fsync(f.fileno())
            os.replace(TRACK_FILE + '.new', TRACK_FILE)
            self.keep_informed()
        elif path == '/api/calibrate_camera':
            if self.driver_state.split()[:1] not in ([], ['no'], ['IDLE'], ['DONE'], ['NOT']):
                raise ValueError('the car is driving')
            self.pub_calibrate.publish(Bool(data=bool(body.get('on'))))
        elif path == '/api/log':
            self.set_logging(bool(body.get('on')))
        elif path == '/api/shutdown':
            if body.get('confirm') != 'shutdown':
                raise ValueError('not confirmed')
            if (self.driver_state.split()[:1] not in ([], ['no'], ['IDLE'], ['DONE'], ['NOT'])
                    or abs(self.hw.get('v', 0.0)) > 0.02):
                raise ValueError('the car is driving: stop it first')
            off = ['systemctl', 'poweroff']
            if subprocess.run(['sudo', '-n', '-l', *off], stdout=subprocess.DEVNULL,
                              stderr=subprocess.DEVNULL).returncode != 0:
                raise ValueError('no permission to shut down')
            self.pub_start.publish(Int32(data=0))
            self.pub_mode.publish(String(data='estop'))
            self.set_logging(False)
            self.get_logger().warn('Shutdown button: the Raspberry Pi shuts down')
            os.sync()
            # a moment later, so that the page still gets its answer
            threading.Timer(1.0, subprocess.Popen, [['sudo', '-n', *off]],
                            {'start_new_session': True}).start()
        else:
            return False
        return True

    # ---------------- state for the page ----------------
    def state(self):
        with self.lock:
            lane_age = time.time() - self.lane_time
            s = {
                'hw': self.hw,
                'driver_state': self.driver_state,
                'task': self.task,
                'lane': self.lane if lane_age < 0.5 else None,
                'lane_valid': self.lane_valid,
                'obstacle_detected': self.obstacle_detected,
                'obstacle_distance': self.obstacle_distance,
                'pose': self.pose,
                'path': list(self.path)[::2] if len(self.path) > 1500 else list(self.path),
                'obstacles': [list(o) for o in self.obstacles],
                'cmd_v': self.cmd_v,
                'cmd_steer': self.cmd_steer,
                'speeds': self.speeds,
                'max_velocity': self.max_velocity,
                'sure_echo': [self.sure_echo, self.sure_echo_default],
                'echo_first': self.echo_first,
                'track': self.track,
                'tracks': self.tracks,
                'learned': dict(self.learned),
                'camera_calibrated': self.camera_calibrated,
                'run_time': self.run_time if self.run_time is not None else (
                    time.time() - self.run_start if self.run_start else None),
                'run_finished': self.run_time is not None,
                'history': list(self.history)[-150:],
                'camera_fps': self.camera_fps,
                'stream_fps': {k: v.fps for k, v in self.streams.items()},
                'logging': self.log_name,
                'pi': pi_health(),
            }
        return s

    # ---------------- CSV logging ----------------
    def set_logging(self, on):
        if on and self.log_file is None:
            os.makedirs(LOG_DIR, exist_ok=True)
            self.log_name = datetime.now().strftime('run_%Y%m%d_%H%M%S.csv')
            self.log_file = open(os.path.join(LOG_DIR, self.log_name), 'w', newline='')
            self.log_writer = csv.writer(self.log_file)
            self.log_writer.writerow([
                't', 'state', 'x', 'y', 'yaw', 'v_ekf', 'yaw_rate', 'v_cmd', 'steer_cmd',
                'v_left', 'v_right', 'pwm_left', 'pwm_right', 'lane_offset', 'lane_heading',
                'lane_width', 'lane_valid', 'ultrasonic', 'obstacle_distance', 'gyro_z',
                *LEARNED, 'tape_seen', 'tape_ends'])
        elif not on and self.log_file is not None:
            self.log_file.close()
            self.log_file = self.log_writer = self.log_name = None

    def write_log(self):
        if self.log_writer is None:
            return
        with self.lock:
            pose = self.pose or (math.nan,) * 5
            lane = self.lane or (math.nan,) * 3
            hw = self.hw
            self.log_writer.writerow([
                f'{time.time():.3f}', self.driver_state, *[f'{v:.4f}' for v in pose],
                f'{self.cmd_v:.3f}', f'{self.cmd_steer:.4f}',
                f'{hw.get("v_left", math.nan):.3f}', f'{hw.get("v_right", math.nan):.3f}',
                hw.get('pwm_left', ''), hw.get('pwm_right', ''),
                *[f'{v:.4f}' for v in lane], int(self.lane_valid),
                hw.get('ultrasonic', ''), self.obstacle_distance or '',
                f'{(hw.get("gyro") or [0, 0, math.nan])[2]:.4f}',
                *['' if self.learned[n] is None else f'{self.learned[n]:.4f}' for n in LEARNED],
                *(('', '') if self.tape_end is None else
                  (f'{self.tape_end[0]:.3f}', int(self.tape_end[1])))])


def read_json(path):
    """Content of a small json file, None if there is none (or it is broken)."""
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def pi_health():
    out = {'load': os.getloadavg()[0], 'cpus': os.cpu_count()}
    try:
        with open('/sys/class/thermal/thermal_zone0/temp') as f:
            out['temp'] = int(f.read()) / 1000.0
    except OSError:
        out['temp'] = None
    return out


def make_handler(node):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, *args):        # keep the terminal quiet
            pass

        def send_json(self, obj, code=200):
            data = json.dumps(obj, allow_nan=False, default=str).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            path = self.path.split('?')[0]
            if path in ('/', '/index.html'):
                with open(node.html_path, 'rb') as f:
                    data = f.read()
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.send_header('Content-Length', str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            elif path == '/api/state':
                self.send_json(clean(node.state()))
            elif path.startswith('/stream/') and path[8:] in node.streams:
                self.stream(node.streams[path[8:]])
            elif path == '/api/logs':
                files = sorted(os.listdir(LOG_DIR), reverse=True) if os.path.isdir(LOG_DIR) \
                    else []
                self.send_json([{'name': f, 'size': os.path.getsize(os.path.join(LOG_DIR, f))}
                                for f in files if f.endswith('.csv')])
            elif path.startswith('/logs/'):
                name = os.path.basename(unquote(path[6:]))
                full = os.path.join(LOG_DIR, name)
                if not name.endswith('.csv') or not os.path.isfile(full):
                    self.send_error(404)
                    return
                with open(full, 'rb') as f:
                    data = f.read()
                self.send_response(200)
                self.send_header('Content-Type', 'text/csv')
                self.send_header('Content-Disposition', f'attachment; filename="{name}"')
                self.send_header('Content-Length', str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            else:
                self.send_error(404)

        def do_POST(self):
            length = int(self.headers.get('Content-Length', 0))
            try:
                body = json.loads(self.rfile.read(length) or b'{}')
                ok = node.handle_post(self.path, body)
            except (ValueError, KeyError, TypeError) as e:
                self.send_json({'error': str(e)}, 400)
                return
            self.send_json({'ok': True} if ok else {'error': 'unknown'}, 200 if ok else 404)

        def stream(self, stream):
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            with stream.cond:
                stream.clients += 1
            last = None
            try:
                while True:
                    with stream.cond:
                        stream.cond.wait_for(lambda: stream.jpeg is not last, timeout=2.0)
                        jpeg = stream.jpeg
                    if jpeg is None or jpeg is last:
                        continue
                    last = jpeg
                    self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                     + str(len(jpeg)).encode() + b'\r\n\r\n' + jpeg + b'\r\n')
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                with stream.cond:
                    stream.clients -= 1

    return Handler


def clean(obj):
    """JSON has no inf / nan: send them as null."""
    if isinstance(obj, float):
        return obj if math.isfinite(obj) else None
    if isinstance(obj, dict):
        return {k: clean(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [clean(v) for v in obj]
    return obj


def main():
    rclpy.init()
    node = WebGui()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.set_logging(False)
        node.server.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
