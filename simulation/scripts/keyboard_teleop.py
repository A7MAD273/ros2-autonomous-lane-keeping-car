#!/usr/bin/env python3
"""Keyboard teleop for the Ackermann AMR.

Publishes std_msgs/Float64 on /velocity [m/s] and /steering_angle [rad]
(centre / bicycle-model angle, positive = left). Run it in its own terminal.
"""
import math
import os
import select
import sys
import termios
import tty

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_msgs.msg import Float64

HELP = """
Ackermann AMR keyboard teleop
-----------------------------
  w / s  or  Up / Down    : speed up / down (reverse below 0)
  a / d  or  Left / Right : steer left / right
  space : stop (speed = 0)
  c     : centre the steering
  x     : stop and centre
  q     : quit
Works with the English or the Arabic keyboard layout (same physical keys).
Commands are re-sent continuously; the car stops by itself if this node exits.
"""

# Arrow-key escape sequences -> actions
ARROWS = {'\x1b[A': 'w', '\x1b[B': 's', '\x1b[C': 'd', '\x1b[D': 'a',
          '\x1bOA': 'w', '\x1bOB': 's', '\x1bOC': 'd', '\x1bOD': 'a'}

# Arabic layout characters on the same physical keys
ARABIC = {'\u0635': 'w',   # ص
          '\u0633': 's',   # س
          '\u0634': 'a',   # ش
          '\u064a': 'd',   # ي
          '\u0636': 'q',   # ض
          '\u0624': 'c',   # ؤ
          '\u0621': 'x'}   # ء


def parse_keys(text):
    """Split raw terminal input into actions (handles arrow escape sequences)."""
    keys = []
    i = 0
    while i < len(text):
        if text[i] == '\x1b':
            seq = text[i:i + 3]
            if seq in ARROWS:
                keys.append(ARROWS[seq])
            i += 3  # skip the whole escape sequence (unknown ones are ignored)
            continue
        ch = text[i]
        keys.append(ARABIC.get(ch, ch.lower()))
        i += 1
    return keys



class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__('keyboard_teleop')
        # Limits and steps come from config/parameters.yaml (teleop is started with
        # `ros2 run`, so it reads the installed file itself).
        path = os.path.join(get_package_share_directory('amr_ackermann_sim'),
                            'config', 'parameters.yaml')
        with open(path, 'r') as f:
            P = yaml.safe_load(f)['/**']['ros__parameters']
        self.max_speed = float(P['max_velocity'])
        self.speed_step = float(P['teleop_speed_step'])
        self.steer_step = math.radians(float(P['teleop_steering_step_deg']))
        # Centre (bicycle) angle at which the inner wheel reaches its limit, same formula as
        # the vehicle_controller (about 21.9 deg for the current geometry).
        L, kp = float(P['wheelbase']), float(P['kingpin_spacing'])
        self.max_steer = math.atan(L / (L / math.tan(float(P['max_steering_angle'])) + kp / 2.0))

        # Speed and steering are kept as whole numbers of steps, so going back always
        # lands exactly on 0 (no 0.9 deg left over after hitting the limit).
        self.max_speed_steps = int(math.floor(self.max_speed / self.speed_step + 1e-9))
        self.max_steer_steps = int(math.floor(self.max_steer / self.steer_step + 1e-9))
        self.speed_steps = 0
        self.steer_steps = 0
        self.vel_pub = self.create_publisher(Float64, '/velocity', 10)
        self.steer_pub = self.create_publisher(Float64, '/steering_angle', 10)

    @property
    def speed(self):
        return self.speed_steps * self.speed_step

    @property
    def steer(self):
        return self.steer_steps * self.steer_step

    def handle_key(self, key):
        clamp = lambda v, m: max(-m, min(m, v))  # noqa: E731
        if key == 'w':
            self.speed_steps = clamp(self.speed_steps + 1, self.max_speed_steps)
        elif key == 's':
            self.speed_steps = clamp(self.speed_steps - 1, self.max_speed_steps)
        elif key == 'a':
            self.steer_steps = clamp(self.steer_steps + 1, self.max_steer_steps)
        elif key == 'd':
            self.steer_steps = clamp(self.steer_steps - 1, self.max_steer_steps)
        elif key == ' ':
            self.speed_steps = 0
        elif key == 'c':
            self.steer_steps = 0
        elif key == 'x':
            self.speed_steps = 0
            self.steer_steps = 0
        else:
            return False
        return True

    def stop(self):
        self.speed_steps = 0
        self.steer_steps = 0

    def publish(self):
        self.vel_pub.publish(Float64(data=float(self.speed)))
        self.steer_pub.publish(Float64(data=float(self.steer)))

    def status(self):
        sys.stdout.write('\rspeed: %+5.2f m/s   steering: %+5.1f deg      '
                         % (self.speed, math.degrees(self.steer)))
        sys.stdout.flush()


def main():
    if not sys.stdin.isatty():
        print('keyboard_teleop needs an interactive terminal: run it with `ros2 run`.')
        return
    settings = termios.tcgetattr(sys.stdin)
    rclpy.init()
    node = KeyboardTeleop()
    print(HELP)
    print('speed step %.2f m/s (max %.1f m/s), steering step %.1f deg (max %.1f deg)'
          % (node.speed_step, node.max_speed_steps * node.speed_step,
             math.degrees(node.steer_step), math.degrees(node.max_steer_steps * node.steer_step)))
    try:
        tty.setcbreak(sys.stdin.fileno())
        node.status()
        fd = sys.stdin.fileno()
        running = True
        while running and rclpy.ok():
            ready, _, _ = select.select([fd], [], [], 0.05)  # 20 Hz
            if ready:
                raw = os.read(fd, 64).decode('utf-8', errors='ignore')
                for key in parse_keys(raw):
                    if key == 'q':
                        running = False
                        break
                    if node.handle_key(key):
                        node.status()
            node.publish()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.publish()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        print()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
