#!/usr/bin/env python3
"""IMU + wheel odometry fusion with an Extended Kalman Filter (section 5.4).

State   x = [px, py, yaw, v, w]   (odom frame; v = forward speed, w = yaw rate)
Model   px += v cos(yaw) dt,  py += v sin(yaw) dt,  yaw += w dt,
        v and w are random walks (process noise = unknown acceleration / yaw acceleration)
Updates wheel odometry (/odom/wheel twist):  z = [v, w]   (w from the wheel speed difference,
                                             trusted less because of tyre slip)
        IMU gyro (/imu/data_raw):            z = w        (low noise, small bias)
        The gyro bias is estimated at start-up while the car is standing still.
Output  /odom/filtered (nav_msgs/Odometry) and the TF odom -> base_link.
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster


def stamp_to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def param(node, name):
    """Read a parameter that must come from config/parameters.yaml (no defaults in code)."""
    node.declare_parameter(name, descriptor=ParameterDescriptor(dynamic_typing=True))
    value = node.get_parameter(name).value
    if value is None:
        raise RuntimeError(f"Parameter '{name}' is missing: set it in config/parameters.yaml")
    return value


class EkfLocalization(Node):
    def __init__(self):
        super().__init__('ekf_localization')
        self.q_acc = float(param(self, 'ekf_process_accel_noise'))
        self.q_yawacc = float(param(self, 'ekf_process_yaw_accel_noise'))
        self.r_v = float(param(self, 'ekf_odom_speed_variance'))
        self.r_w_odom = float(param(self, 'ekf_odom_yaw_rate_variance'))
        self.r_w_imu = float(param(self, 'ekf_imu_yaw_rate_variance'))
        self.bias_samples = int(param(self, 'ekf_gyro_bias_samples'))
        self.publish_tf = bool(param(self, 'ekf_publish_tf'))

        self.x = np.zeros(5)
        self.P = np.diag([1e-6, 1e-6, 1e-6, 1e-2, 1e-2])
        self.t = None
        self.gyro_bias = 0.0
        self.bias_acc = []

        self.odom_pub = self.create_publisher(Odometry, '/odom/filtered', 10)
        self.tf = TransformBroadcaster(self) if self.publish_tf else None
        self.create_subscription(Odometry, '/odom/wheel', self.on_odom, 20)
        self.create_subscription(Imu, '/imu/data_raw', self.on_imu, 50)

    # ---------------- EKF steps ----------------
    def predict(self, t):
        if self.t is None:
            self.t = t
            return
        dt = t - self.t
        if dt <= 0.0:
            return
        self.t = t
        px, py, yaw, v, w = self.x
        c, s = math.cos(yaw), math.sin(yaw)
        self.x = np.array([px + v * c * dt, py + v * s * dt, wrap(yaw + w * dt), v, w])
        F = np.eye(5)
        F[0, 2] = -v * s * dt
        F[0, 3] = c * dt
        F[1, 2] = v * c * dt
        F[1, 3] = s * dt
        F[2, 4] = dt
        Q = np.diag([1e-8, 1e-8, 1e-8, self.q_acc * dt, self.q_yawacc * dt])
        self.P = F @ self.P @ F.T + Q

    def update(self, z, H, R):
        y = z - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.x[2] = wrap(self.x[2])
        self.P = (np.eye(5) - K @ H) @ self.P

    # ---------------- callbacks ----------------
    def on_odom(self, msg):
        t = stamp_to_sec(msg.header.stamp)
        self.predict(t)
        H = np.zeros((2, 5))
        H[0, 3] = 1.0
        H[1, 4] = 1.0
        z = np.array([msg.twist.twist.linear.x, msg.twist.twist.angular.z])
        self.update(z, H, np.diag([self.r_v, self.r_w_odom]))
        self.publish(msg.header.stamp)

    def on_imu(self, msg):
        wz = msg.angular_velocity.z
        if len(self.bias_acc) < self.bias_samples:
            # Car is standing still at start-up: average the gyro to get its bias.
            self.bias_acc.append(wz)
            if len(self.bias_acc) == self.bias_samples:
                self.gyro_bias = float(np.mean(self.bias_acc))
                self.get_logger().info(f'Gyro bias estimated: {self.gyro_bias:+.5f} rad/s')
            return
        t = stamp_to_sec(msg.header.stamp)
        self.predict(t)
        H = np.zeros((1, 5))
        H[0, 4] = 1.0
        self.update(np.array([wz - self.gyro_bias]), H, np.array([[self.r_w_imu]]))

    def publish(self, stamp):
        px, py, yaw, v, w = self.x
        qz, qw = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = float(px)
        odom.pose.pose.position.y = float(py)
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = float(v)
        odom.twist.twist.angular.z = float(w)
        P = self.P
        odom.pose.covariance[0] = P[0, 0]
        odom.pose.covariance[1] = P[0, 1]
        odom.pose.covariance[6] = P[1, 0]
        odom.pose.covariance[7] = P[1, 1]
        odom.pose.covariance[35] = P[2, 2]
        odom.twist.covariance[0] = P[3, 3]
        odom.twist.covariance[35] = P[4, 4]
        self.odom_pub.publish(odom)
        if self.tf:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = 'odom'
            tf.child_frame_id = 'base_link'
            tf.transform.translation.x = float(px)
            tf.transform.translation.y = float(py)
            tf.transform.rotation.z = qz
            tf.transform.rotation.w = qw
            self.tf.sendTransform(tf)


def main():
    rclpy.init()
    node = EkfLocalization()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
