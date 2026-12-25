#!/usr/bin/env python3
"""Obstacle detection from the ultrasonic sensor (section 5.3).

An HC-SR04 far from an angled box loses most echoes and sometimes reads a random distance.
Waiting for good readings one after the other would see the box too late. But the box stands
still: distance driven + reading gives the same place on the floor every time, a random reading
does not. So every reading since the last few metres is kept, and for the place of a new echo
the chance that a box really stands there is worked out:
  * each echo from the same place makes it much more likely (random readings hardly ever agree),
  * each reading without an echo from there makes it less likely, the more the nearer it is
    (far away a lost echo is normal).
The box is reported once at least `obstacle_confirm_count` echoes agree and the chance is above
`obstacle_sure`. Two echoes are often enough, so it is seen earlier and the car has more time.

Inputs   /ultrasonic/range   /odom/filtered (distance driven, heading)   /task/start (forget all)
Outputs, for every reading
  /obstacle/detected  std_msgs/Bool     true while a confirmed obstacle is ahead
  /obstacle/distance  std_msgs/Float64  distance to the obstacle [m] when an echo of a confirmed
                                        one just came in, else +inf
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, Float64, Int32


def param(node, name):
    """Read a parameter that must come from config/parameters.yaml (no defaults in code)."""
    node.declare_parameter(name, descriptor=ParameterDescriptor(dynamic_typing=True))
    value = node.get_parameter(name).value
    if value is None:
        raise RuntimeError(f"Parameter '{name}' is missing: set it in config/parameters.yaml")
    return value


class ObstacleFinder:
    """The detection without ROS, so tools/lane_change_planner.py can use it too."""

    def __init__(self, p):
        """p(name) gives a parameter."""
        self.range = float(p('obstacle_detection_range'))
        self.confirm = int(p('obstacle_confirm_count'))
        self.same_place = float(p('obstacle_same_place'))
        self.same_heading = math.radians(float(p('obstacle_same_heading_deg')))
        self.echo_chance = float(p('obstacle_echo_chance'))
        # chance that a random reading falls on one certain place
        self.random_chance = (float(p('obstacle_ghost_chance')) * 2.0 * self.same_place
                              / self.range)
        odds = lambda chance: math.log(chance / (1.0 - chance))              # noqa: E731
        self.before, self.sure = odds(float(p('obstacle_before'))), odds(float(p('obstacle_sure')))
        self.readings = []          # (distance driven, heading, reading)

    def clear(self):
        self.readings.clear()

    def add(self, driven, heading, reading):
        """One reading. Returns the distance to a confirmed obstacle, or inf."""
        if not reading < self.range:
            reading = math.inf
        # what was read while the car pointed elsewhere (start, lane change) says nothing
        self.readings = [r for r in self.readings if driven - r[0] < self.range
                         and abs(math.remainder(r[1] - heading, math.tau)) < self.same_heading]
        self.readings.append((driven, heading, reading))
        if reading == math.inf:
            return math.inf
        place = driven + reading
        score, echoes = self.before, []
        for at, _, r in self.readings:
            away = place - at
            chance = self.echo_chance * (1.0 - (away / self.range) ** 2)
            if away >= self.range or away <= self.same_place or chance <= self.random_chance:
                continue
            if r < away - self.same_place:      # something nearer was heard first: that says
                continue                        # nothing about what is behind it
            if abs(at + r - place) < self.same_place:
                echoes.append(at + r)
                score += math.log(chance / self.random_chance)
            else:
                score += math.log((1.0 - chance) / (1.0 - self.random_chance))
        if len(echoes) < self.confirm or score < self.sure:
            return math.inf
        return sum(echoes) / len(echoes) - driven


class ObstacleDetector(Node):
    def __init__(self):
        super().__init__('obstacle_detector')
        self.finder = ObstacleFinder(lambda name: param(self, name))
        self.driven, self.heading, self.last = 0.0, 0.0, None
        self.place = None           # of the confirmed obstacle, as distance driven
        self.det_pub = self.create_publisher(Bool, '/obstacle/detected', 10)
        self.dist_pub = self.create_publisher(Float64, '/obstacle/distance', 10)
        self.create_subscription(Range, '/ultrasonic/range', self.callback, 10)
        self.create_subscription(Odometry, '/odom/filtered', self.on_ekf, 20)
        self.create_subscription(Int32, '/task/start', self.on_start, 10)

    def on_start(self, _):
        """A new run: the car may have been put back."""
        self.finder.clear()
        self.place = None

    def on_ekf(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        if self.last is not None:
            self.driven += math.dist(self.last, (p.x, p.y))
        self.last = (p.x, p.y)
        self.heading = 2.0 * math.atan2(q.z, q.w)

    def callback(self, msg):
        dist = self.finder.add(self.driven, self.heading, msg.range)
        if math.isfinite(dist):
            if self.place is None:
                self.get_logger().info(f'Obstacle ahead at {dist:.2f} m')
            self.place = self.driven + dist
        elif self.place is not None and self.driven > self.place:
            self.place = None
            self.get_logger().info('Path ahead is clear')
        self.det_pub.publish(Bool(data=self.place is not None))
        self.dist_pub.publish(Float64(data=float(dist)))


def main():
    rclpy.init()
    node = ObstacleDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
