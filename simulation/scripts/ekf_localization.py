#!/usr/bin/env python3
"""IMU + wheel odometry fusion with an Extended Kalman Filter (section 5.4).

State   x = [px, py, yaw, v, w, b]   (odom frame; v = forward speed, w = yaw rate,
                                      b = accelerometer bias)
Model   px += v cos(yaw) dt,  py += v sin(yaw) dt,  yaw += w dt,
        v += (a - b + w^2 imu_x) dt    a = forward acceleration from the IMU (the IMU sits imu_x
                                       ahead of the rear axle, so turning adds -w^2 imu_x to it)
        w and b are random walks
Updates wheel odometry (/odom/wheel twist):  z = v
        (and z = w from the wheel speed difference, only while there is no gyro: the motors
        force that difference on the wheels, so with a servo offset, unequal wheels or slip the
        car turns differently and the yaw would drift)
        Wheel slip: on a slippery patch the driven wheels spin faster than the car moves. The
        accelerometer does not see that, so the more the encoder speed disagrees with it, the
        less the encoders are trusted. Without slip they are trusted fully and also correct
        the accelerometer bias.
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
        self.q_yawacc = float(param(self, 'ekf_process_yaw_accel_noise'))
        self.r_v = float(param(self, 'ekf_odom_speed_variance'))
        self.r_w_odom = float(param(self, 'ekf_odom_yaw_rate_variance'))
        self.r_w_imu = float(param(self, 'ekf_imu_yaw_rate_variance'))
        self.bias_samples = int(param(self, 'ekf_gyro_bias_samples'))
        self.publish_tf = bool(param(self, 'ekf_publish_tf'))
        self.use_accel = bool(param(self, 'ekf_use_accelerometer'))
        self.q_vel = float(param(self, 'ekf_process_accel_error' if self.use_accel
                                 else 'ekf_process_accel_noise'))
        self.q_bias = float(param(self, 'ekf_process_accel_bias'))
        self.slip_gate = float(param(self, 'ekf_slip_gate'))
        self.imu_x = float(param(self, 'imu_x'))

        self.x = np.zeros(6)
        self.P = np.diag([1e-6, 1e-6, 1e-6, 1e-2, 1e-2, 1e-2 if self.use_accel else 0.0])
        self.accel = 0.0            # last accelerometer reading, forward [m/s^2]
        self.t = None
        self.gyro_bias = 0.0
        self.t_gyro = -math.inf     # time of the last gyro reading used
        self.gyro_timeout = float(param(self, 'ekf_gyro_timeout'))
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
        px, py, yaw, v, w, b = self.x
        c, s = math.cos(yaw), math.sin(yaw)
        a = self.accel - b + w * w * self.imu_x if self.use_accel else 0.0
        self.x = np.array([px + v * c * dt, py + v * s * dt, wrap(yaw + w * dt), v + a * dt, w, b])
        F = np.eye(6)
        F[0, 2] = -v * s * dt
        F[0, 3] = c * dt
        F[1, 2] = v * c * dt
        F[1, 3] = s * dt
        F[2, 4] = dt
        if self.use_accel:
            F[3, 5] = -dt
        Q = np.diag([1e-8, 1e-8, 1e-8, self.q_vel * dt, self.q_yawacc * dt,
                     self.q_bias * dt if self.use_accel else 0.0])
        self.P = F @ self.P @ F.T + Q

    def update(self, z, H, R):
        y = z - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.x[2] = wrap(self.x[2])
        self.P = (np.eye(6) - K @ H) @ self.P

    # ---------------- callbacks ----------------
    def on_odom(self, msg):
        t = stamp_to_sec(msg.header.stamp)
        self.predict(t)
        z = np.array([msg.twist.twist.linear.x, msg.twist.twist.angular.z])
        r_v = self.r_v
        if self.use_accel:                        # wheel slip, see the top of the file
            r_v *= 1.0 + ((z[0] - self.x[3]) / self.slip_gate) ** 2
        self.update(z[:1], np.eye(6)[3:4], np.array([[r_v]]))
        if t - self.t_gyro > self.gyro_timeout:
            self.update(z[1:], np.eye(6)[4:5], np.array([[self.r_w_odom]]))
        self.publish(msg.header.stamp)

    def on_imu(self, msg):
        wz = msg.angular_velocity.z
        if len(self.bias_acc) < self.bias_samples:
            # Car is standing still at start-up: average the gyro to get its bias.
            self.bias_acc.append((wz, msg.linear_acceleration.x))
            if len(self.bias_acc) == self.bias_samples:
                self.gyro_bias, self.x[5] = (float(b) for b in np.mean(self.bias_acc, axis=0))
                self.accel = self.x[5]
                self.get_logger().info(f'Gyro bias estimated: {self.gyro_bias:+.5f} rad/s, '
                                       f'accelerometer: {self.x[5]:+.3f} m/s^2')
            return
        t = stamp_to_sec(msg.header.stamp)
        self.predict(t)
        self.t_gyro = t
        self.accel = msg.linear_acceleration.x
        self.update(np.array([wz - self.gyro_bias]), np.eye(6)[4:5], np.array([[self.r_w_imu]]))

    def publish(self, stamp):
        px, py, yaw, v, w, _ = self.x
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
