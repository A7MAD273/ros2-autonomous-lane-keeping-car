#!/usr/bin/env python3
"""Rear-wheel encoders and wheel odometry (sections 5.2 and 5.4).

Encoders: the rear wheel joint angles from /joint_states are quantized to encoder counts
with a resolution of `resolution` metres of travel per count (~0.7 mm), like the real
encoders. Published on /wheel_encoders (std_msgs/Int64MultiArray: [left, right] counts).

Wheel odometry: dead reckoning from the counts only, differential model of the rear axle
  v = (d_left + d_right) / 2 / dt,   w = (d_right - d_left) / track / dt
published on /odom/wheel (nav_msgs/Odometry, frame odom -> base_link, starts at 0,0,0).
"""
import math
from collections import deque

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from sensor_msgs.msg import JointState
from std_msgs.msg import Int64MultiArray


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def param(node, name):
    """Read a parameter that must come from config/parameters.yaml (no defaults in code)."""
    node.declare_parameter(name, descriptor=ParameterDescriptor(dynamic_typing=True))
    value = node.get_parameter(name).value
    if value is None:
        raise RuntimeError(f"Parameter '{name}' is missing: set it in config/parameters.yaml")
    return value


class WheelEncoders(Node):
    def __init__(self):
        super().__init__('wheel_encoders')
        self.r = float(param(self, 'wheel_radius'))
        self.track = float(param(self, 'track_width'))
        self.res = float(param(self, 'encoder_resolution'))
        self.left_joint = 'rear_left_wheel_joint'
        self.right_joint = 'rear_right_wheel_joint'

        self.prev = None  # (t, left_count, right_count)
        # Speeds are taken over a short window: one count is 0.7 mm, so a single 10 ms
        # sample would quantize the speed in steps of 0.07 m/s.
        self.window = deque(maxlen=int(param(self, 'encoder_speed_window')))
        self.x = self.y = self.yaw = 0.0
        self.enc_pub = self.create_publisher(Int64MultiArray, '/wheel_encoders', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom/wheel', 10)
        self.create_subscription(JointState, '/joint_states', self.callback, 20)
        self.get_logger().info(
            f'Encoders: {self.res * 1000:.2f} mm/count, '
            f'{2 * math.pi * self.r / self.res:.0f} counts per wheel turn')

    def callback(self, js):
        try:
            il = js.name.index(self.left_joint)
            ir = js.name.index(self.right_joint)
        except ValueError:
            return
        left = math.floor(js.position[il] * self.r / self.res)
        right = math.floor(js.position[ir] * self.r / self.res)
        self.enc_pub.publish(Int64MultiArray(data=[left, right]))

        t = js.header.stamp.sec + js.header.stamp.nanosec * 1e-9
        if self.prev is None:
            self.prev = (t, left, right)
            return
        dt = t - self.prev[0]
        if dt <= 0.0:
            return
        dl = (left - self.prev[1]) * self.res
        dr = (right - self.prev[2]) * self.res
        self.prev = (t, left, right)

        ds = (dl + dr) / 2.0
        dyaw = (dr - dl) / self.track
        self.x += ds * math.cos(self.yaw + dyaw / 2.0)
        self.y += ds * math.sin(self.yaw + dyaw / 2.0)
        self.yaw = math.atan2(math.sin(self.yaw + dyaw), math.cos(self.yaw + dyaw))

        odom = Odometry()
        odom.header.stamp = js.header.stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        q = yaw_to_quat(self.yaw)
        (odom.pose.pose.orientation.x, odom.pose.pose.orientation.y,
         odom.pose.pose.orientation.z, odom.pose.pose.orientation.w) = q
        self.window.append((t, left, right))
        t0, l0, r0 = self.window[0]
        span = t - t0
        if span <= 0.0:
            return
        v = ((left - l0) + (right - r0)) * self.res / 2.0 / span
        w = ((right - r0) - (left - l0)) * self.res / self.track / span
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        # Velocity noise from the count quantization (about one count over the window)
        sv = self.res / span
        odom.twist.covariance[0] = sv * sv
        odom.twist.covariance[35] = (2 * sv / self.track) ** 2
        self.odom_pub.publish(odom)


def main():
    rclpy.init()
    node = WheelEncoders()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
