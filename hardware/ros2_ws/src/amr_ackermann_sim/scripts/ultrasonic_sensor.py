#!/usr/bin/env python3
"""HC-SR04 ultrasonic sensor model (section 5.2).

Gazebo gives a narrow fan of rays (~15 deg) on /ultrasonic/scan. A real HC-SR04 reports
only the nearest echo inside its cone, so this node turns the fan into one
sensor_msgs/Range on /ultrasonic/range (+inf = no echo within 4 m).

Worst-case mode (ultrasonic_worst_case: true) adds what makes a real HC-SR04 unreliable:
  * noise that grows with distance (ultrasonic_noise_rel x distance),
  * lost echoes: the farther the obstacle, the weaker the echo, so the chance of getting no
    reading grows from ultrasonic_dropout_near (close) to ultrasonic_dropout_far (at max range);
  * an obstacle face that is turned away (angled) sends the echo away: the chance of losing it
    grows with the angle between the beam and the face's normal (ultrasonic_dropout_angle x
    sin(angle)); the angle is found from the slope of the hit points across the beam;
  * rare ghost readings (multipath, other echoes) at a random distance.

Simulated fault (task panel switch, /disturbance/ultrasonic_yaw): the sensor is mounted turned
to the side. Gazebo's fan is wider than the beam (by ultrasonic_max_yaw_deg on each side); only
the rays inside the turned beam are used.
"""
import math
import random

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import Float64


def param(node, name):
    """Read a parameter that must come from config/parameters.yaml (no defaults in code)."""
    node.declare_parameter(name, descriptor=ParameterDescriptor(dynamic_typing=True))
    value = node.get_parameter(name).value
    if value is None:
        raise RuntimeError(f"Parameter '{name}' is missing: set it in config/parameters.yaml")
    return value


class UltrasonicSensor(Node):
    def __init__(self):
        super().__init__('ultrasonic_sensor')
        self.min_range = float(param(self, 'ultrasonic_min_range'))
        self.max_range = float(param(self, 'ultrasonic_max_range'))
        self.fov = math.radians(float(param(self, 'ultrasonic_fov_deg')))
        self.worst = bool(param(self, 'ultrasonic_worst_case'))
        self.noise_rel = float(param(self, 'ultrasonic_noise_rel'))
        self.drop_near = float(param(self, 'ultrasonic_dropout_near'))
        self.drop_far = float(param(self, 'ultrasonic_dropout_far'))
        self.drop_angle = float(param(self, 'ultrasonic_dropout_angle'))
        self.ghost = float(param(self, 'ultrasonic_ghost_prob'))
        self.yaw = 0.0              # where the sensor really points [rad], + = left
        self.pub = self.create_publisher(Range, '/ultrasonic/range', 10)
        self.create_subscription(LaserScan, '/ultrasonic/scan', self.callback, 10)
        self.create_subscription(Float64, '/disturbance/ultrasonic_yaw', self.on_yaw, 10)

    def on_yaw(self, m):
        self.yaw = m.data

    def callback(self, scan):
        hits = beam(scan, self.yaw, self.fov, self.min_range, self.max_range)
        r = min(h[0] for h in hits) if hits else math.inf
        if self.worst:
            r = worst_case(r, hits, self)
        msg = Range()
        msg.header = scan.header
        msg.header.frame_id = 'ultrasonic_link'
        msg.radiation_type = Range.ULTRASOUND
        msg.field_of_view = float(self.fov)
        msg.min_range = float(self.min_range)
        msg.max_range = float(self.max_range)
        msg.range = float(r)
        self.pub.publish(msg)


def beam(scan, yaw, fov, min_range, max_range):
    """(distance, angle from the beam axis) of every ray in the beam that hits something."""
    rays = ((r, scan.angle_min + i * scan.angle_increment - yaw)
            for i, r in enumerate(scan.ranges))
    half = fov / 2.0 + scan.angle_increment / 4.0          # with room for rounding
    return [(r, a) for r, a in rays
            if abs(a) <= half and math.isfinite(r) and min_range <= r < max_range]


def face_angle(hits):
    """Angle between the beam axis and the normal of the obstacle face [rad], from a straight
    line through the hit points (x forward, y left). 0 = face square to the sensor."""
    if len(hits) < 2:
        return 0.0
    pts = [(r * math.cos(a), r * math.sin(a)) for r, a in hits]
    n = len(pts)
    my = sum(p[1] for p in pts) / n
    mx = sum(p[0] for p in pts) / n
    syy = sum((p[1] - my) ** 2 for p in pts)
    if syy < 1e-9:
        return 0.0
    slope = sum((p[0] - mx) * (p[1] - my) for p in pts) / syy    # dx / dy along the face
    return abs(math.atan(slope))


def worst_case(r, hits, c):
    """Degrade one reading like a real HC-SR04 in bad conditions (see the top of the file)."""
    if random.random() < c.ghost:
        return random.uniform(c.min_range, c.max_range)
    if not math.isfinite(r):
        return math.inf
    p_lost = (c.drop_near + (c.drop_far - c.drop_near) * (r / c.max_range) ** 2
              + c.drop_angle * math.sin(face_angle(hits)))
    if random.random() < p_lost:
        return math.inf
    return max(c.min_range, r + random.gauss(0.0, c.noise_rel * r))


def main():
    rclpy.init()
    node = UltrasonicSensor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
