#!/usr/bin/env python3
"""MPU6050 IMU model, simulation only (section 5.2). The real car has the chip itself.

Gazebo's IMU (with its noise and bias, /imu/gazebo) is passed on to /imu/data_raw, the topic
the robot's nodes read.

Simulated fault (task panel switch, /disturbance/vibration): motors, gears and wheels that are
not round shake the chip. A shaking car goes back and forth around its place, it does not turn
away. So the shake is made as a small random angle (and speed) and the chip reads how fast that
changes: big readings, but they cancel out over time, like on a real car. It grows with the
speed up to `disturbance_vibration_full_speed`.
"""
import math
import random

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64


def param(node, name):
    """Read a parameter that must come from config/parameters.yaml (no defaults in code)."""
    node.declare_parameter(name, descriptor=ParameterDescriptor(dynamic_typing=True))
    value = node.get_parameter(name).value
    if value is None:
        raise RuntimeError(f"Parameter '{name}' is missing: set it in config/parameters.yaml")
    return value


class ImuSensor(Node):
    def __init__(self):
        super().__init__('imu_sensor')
        self.gyro_shake = math.radians(float(param(self, 'disturbance_vibration_gyro_deg')))
        self.accel_shake = float(param(self, 'disturbance_vibration_accel'))
        self.full_speed = float(param(self, 'disturbance_vibration_full_speed'))
        self.vibration = 0.0        # 0 = off, 0.1 = 10 %
        self.speed = 0.0
        self.last = [0.0] * 6       # the shake at the last reading
        self.pub = self.create_publisher(Imu, '/imu/data_raw', 50)
        self.create_subscription(Imu, '/imu/gazebo', self.callback, 50)
        self.create_subscription(Odometry, '/odom/wheel', self.on_wheel, 10)
        self.create_subscription(Float64, '/disturbance/vibration', self.on_vibration, 10)

    def on_vibration(self, m):
        self.vibration = m.data

    def on_wheel(self, m):
        self.speed = abs(m.twist.twist.linear.x)

    def callback(self, m):
        if self.vibration > 0.0 or any(self.last):
            level = 100.0 * self.vibration * min(1.0, self.speed / self.full_speed)
            # difference of two random numbers: sqrt(2) bigger than one of them
            sizes = [level * self.gyro_shake / math.sqrt(2.0)] * 3 + [
                level * self.accel_shake / math.sqrt(2.0)] * 3
            now = [random.gauss(0.0, s) for s in sizes]
            change = [a - b for a, b in zip(now, self.last)]
            self.last = now
            for i, axis in enumerate('xyz'):
                for vector, k in ((m.angular_velocity, i), (m.linear_acceleration, i + 3)):
                    setattr(vector, axis, getattr(vector, axis) + change[k])
        self.pub.publish(m)


def main():
    rclpy.init()
    node = ImuSensor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
