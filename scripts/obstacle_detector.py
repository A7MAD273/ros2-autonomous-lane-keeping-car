#!/usr/bin/env python3
"""Obstacle detection from the ultrasonic sensor (section 5.3).

Subscribes /ultrasonic/range and publishes
  /obstacle/detected  std_msgs/Bool     true when an echo closer than detection_range is
                                        seen in `confirm_count` readings in a row
  /obstacle/distance  std_msgs/Float64  distance to the obstacle ahead [m] (+inf if none),
                                        median of the last readings (rejects single spikes)
"""
import math
from collections import deque
from statistics import median

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, Float64


def param(node, name):
    """Read a parameter that must come from config/parameters.yaml (no defaults in code)."""
    node.declare_parameter(name, descriptor=ParameterDescriptor(dynamic_typing=True))
    value = node.get_parameter(name).value
    if value is None:
        raise RuntimeError(f"Parameter '{name}' is missing: set it in config/parameters.yaml")
    return value


class ObstacleDetector(Node):
    def __init__(self):
        super().__init__('obstacle_detector')
        self.detection_range = float(param(self, 'obstacle_detection_range'))
        self.confirm = int(param(self, 'obstacle_confirm_count'))
        self.window = deque(maxlen=int(param(self, 'obstacle_median_window')))
        self.hits = 0
        self.detected = False
        self.det_pub = self.create_publisher(Bool, '/obstacle/detected', 10)
        self.dist_pub = self.create_publisher(Float64, '/obstacle/distance', 10)
        self.create_subscription(Range, '/ultrasonic/range', self.callback, 10)

    def callback(self, msg):
        r = msg.range if math.isfinite(msg.range) else math.inf
        self.window.append(r)
        dist = median(self.window)
        if dist < self.detection_range:
            self.hits = min(self.hits + 1, self.confirm)
        else:
            self.hits = 0
        detected = self.hits >= self.confirm
        if detected != self.detected:
            self.detected = detected
            if detected:
                self.get_logger().info(f'Obstacle ahead at {dist:.2f} m')
            else:
                self.get_logger().info('Path ahead is clear')
        self.det_pub.publish(Bool(data=detected))
        self.dist_pub.publish(Float64(data=float(dist if detected else math.inf)))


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
