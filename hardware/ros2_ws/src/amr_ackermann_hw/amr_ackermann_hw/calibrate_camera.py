#!/usr/bin/env python3
"""Camera calibration for the lane detector (run once on the real car).

The lane detector (amr_ackermann_sim/scripts/lane_detector.py) models the camera with:
  * camera_hfov_deg            -> focal length  f = (w/2) / tan(hfov/2), square pixels,
                                  principal point in the image centre
  * camera_k1, k2, k3, p1, p2  -> lens distortion (Brown model)
In the simulation those were set by hand. This tool measures them on the real Pi camera
with the SAME model (fixed centre, fx = fy), so the numbers drop straight in.

Usage (camera node running, e.g. ros2 launch amr_ackermann_hw robot.launch.py):
    ros2 run amr_ackermann_hw calibrate_camera --ros-args -p cols:=9 -p rows:=6
  cols / rows = INNER corners of a printed chessboard (a 10 x 7 squares board has 9 x 6).
  Hold the board in front of the camera and move it: near, far, tilted, in every corner of
  the image. A view is taken every second when the board is found and has moved. After
  `views` views the result is printed and saved to ~/.amr/camera_calibration.yaml.
  Copy the printed lines into config/hardware.yaml and rebuild / relaunch.
"""
import math
import os

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

OUT = os.path.expanduser('~/.amr/camera_calibration.yaml')


class CalibrateCamera(Node):
    def __init__(self):
        super().__init__('calibrate_camera')
        self.cols = int(self.declare_parameter('cols', 9).value)
        self.rows = int(self.declare_parameter('rows', 6).value)
        self.views = int(self.declare_parameter('views', 25).value)
        self.obj = np.zeros((self.cols * self.rows, 3), np.float32)
        self.obj[:, :2] = np.mgrid[0:self.cols, 0:self.rows].T.reshape(-1, 2)
        self.img_points, self.obj_points = [], []
        self.last_t = 0.0
        self.last_centre = None
        self.size = None
        self.done = False
        self.create_subscription(Image, '/camera/image_raw', self.on_image, 1)
        self.get_logger().info(f'Show a chessboard with {self.cols} x {self.rows} inner corners. '
                               f'Collecting {self.views} views...')

    def on_image(self, msg):
        if self.done or msg.encoding not in ('rgb8', 'bgr8'):
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t - self.last_t < 1.0:
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step // 3, 3)
        grey = cv2.cvtColor(img[:, :msg.width], cv2.COLOR_RGB2GRAY)
        found, corners = cv2.findChessboardCorners(
            grey, (self.cols, self.rows), cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_FAST_CHECK)
        if not found:
            return
        centre = corners.reshape(-1, 2).mean(axis=0)
        if self.last_centre is not None and np.linalg.norm(centre - self.last_centre) < 20:
            return                                   # board has not moved: same view
        corners = cv2.cornerSubPix(grey, corners, (5, 5), (-1, -1),
                                   (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3))
        self.img_points.append(corners)
        self.obj_points.append(self.obj)
        self.last_t, self.last_centre = t, centre
        self.size = (msg.width, msg.height)
        self.get_logger().info(f'View {len(self.img_points)} / {self.views}')
        if len(self.img_points) >= self.views:
            self.done = True
            self.solve()

    def solve(self):
        w, h = self.size
        f0 = (w / 2.0) / math.tan(math.radians(27.0))
        K = np.array([[f0, 0, w / 2.0], [0, f0, h / 2.0], [0, 0, 1.0]])
        flags = (cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_PRINCIPAL_POINT
                 | cv2.CALIB_FIX_ASPECT_RATIO)       # the lane detector's camera model
        rms, K, dist, _, _ = cv2.calibrateCamera(self.obj_points, self.img_points, (w, h),
                                                 K, None, flags=flags)
        k1, k2, p1, p2, k3 = [float(v) for v in dist.ravel()[:5]]
        hfov = math.degrees(2.0 * math.atan((w / 2.0) / K[0, 0]))
        text = (f'    camera_hfov_deg: {hfov:.2f}\n    camera_k1: {k1:.5f}\n'
                f'    camera_k2: {k2:.5f}\n    camera_k3: {k3:.5f}\n'
                f'    camera_p1: {p1:.6f}\n    camera_p2: {p2:.6f}\n')
        os.makedirs(os.path.dirname(OUT), exist_ok=True)
        with open(OUT, 'w') as f:
            f.write(f'# reprojection error {rms:.3f} px, image {w} x {h}\n' + text)
        self.get_logger().info(
            f'Done. Reprojection error {rms:.3f} px (good: < 0.5). Copy into '
            f'config/hardware.yaml:\n{text}Saved to {OUT}')


def main():
    rclpy.init()
    node = CalibrateCamera()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
