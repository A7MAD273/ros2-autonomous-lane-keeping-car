#!/usr/bin/env python3
"""Autonomous driving: lane path + Pure Pursuit + PI speed + task logic (section 5.5).

Why it does not depend on the camera alone
  The camera does not steer the car directly. Each camera result is turned into a straight
  LANE LINE fixed on the floor (odom frame) using the EKF position. The controller follows
  that line with the EKF pose. If the camera loses the lane for a moment (glare, a lane
  change), the line is still there and the car keeps going on the EKF; the camera only
  corrects the line when it sees the lane again.

1. Lane path (odom frame)      a line:  points p with  p . n = c,  direction theta
                               (n = left normal).  u = p . d is the distance along it.
                               Camera result (offset, heading at `lane_lookahead`) -> a
                               measured line -> c and theta are pulled towards it
                               (gains path_offset_gain, path_heading_gain).  If the measurement is one lane
                               to the side (the detector switched lane), it is moved back
                               by one measured lane width first.
2. Target path                 the lane line shifted sideways by s(u): 0 = start lane,
                               W = the lane to its left.  A lane change makes s go from one
                               to the other along a smooth S whose curvature starts and ends
                               at 0:  s = s0 + (s1-s0)(t - sin(2 pi t)/(2 pi)), t = 0..1,
                               over a length set for the speed (no slip, within the
                               steering limit, see tools/lane_change_planner.py).
3. Steering                    feed-forward of the planned curve's curvature (the S is
                               known) + Pure Pursuit for the error: goal = `Ld` ahead of the
                               car's point on the curve, along the curve;
                               k = k_curve + 2 y / Ld^2  (y = goal to the side, car frame);
                               steering = atan(wheelbase * k).  Ld = gain * speed, limited.
4. PI speed                    reference ramps at the no-slip acceleration (rear-wheel
                               drive on the granite floor, measured);
                               command = ref + Kp e + Ki integral(e),  e = ref - encoder speed.
5. Task logic (state machine)
     IDLE      stopped, waiting for a start: /task/start = 1 or 2 (the Start buttons);
               /task/start = 0 stops the car at any time
     WAIT      standing: the lane line is set from the median of the first `start_frames`
               camera results (the first frames after a start can be wrong)
     FOLLOW    drive in the lane;  Task 2: obstacle confirmed -> its position on the lane is
               remembered (EKF), so lost echoes do not matter;  when it is
               the lane change start distance ahead of the sensor -> CHANGE
     CHANGE    lane change along the S on the EKF alone, then FOLLOW in the other lane;
               the obstacle just passed is ignored when the sensor sees it from the side
     STOP      brake (at the no-slip deceleration) so the car stops just past the finish
               line; the distance comes from the EKF along the lane
     LOST      no camera lane for `camera_lost_distance` metres -> stop
     DONE      stopped after STOP / LOST: speed 0, wheels straight, nothing else moves
               (steering on a standing car would only follow sensor noise)

Inputs   /task/start (std_msgs/Int32)  /task/speeds (Float64MultiArray, [Task 1, Task 2])  /odom/filtered (EKF)  /odom/wheel (encoder speed)
         /lane/measurement (offset, heading, width + image time)  /obstacle/distance
Outputs  /velocity  /steering_angle  (to vehicle_controller)   /driver/state (text)
"""
import math
from collections import deque
from statistics import median

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rcl_interfaces.msg import ParameterDescriptor
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64, Float64MultiArray, Int32, String
from geometry_msgs.msg import Vector3Stamped


def param(node, name):
    """Read a parameter that must come from config/parameters.yaml (no defaults in code)."""
    node.declare_parameter(name, descriptor=ParameterDescriptor(dynamic_typing=True))
    value = node.get_parameter(name).value
    if value is None:
        raise RuntimeError(f"Parameter '{name}' is missing: set it in config/parameters.yaml")
    return value


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class LanePath:
    """The lane centre line on the floor (odom frame), kept up to date by the camera."""

    def __init__(self, offset_gain, heading_gain, max_angle):
        self.offset_gain = offset_gain     # small gains: one camera frame moves the line a little,
        self.heading_gain = heading_gain   # so camera noise and delay do not shake the car
        self.max_angle = max_angle         # a result turned more than this is not a lane line
        self.theta = None   # direction of the lane
        self.c = 0.0        # sideways position of the line (along the left normal)
        self.width = None   # lane width measured by the camera

    def d(self):
        return math.cos(self.theta), math.sin(self.theta)

    def n(self):
        return -math.sin(self.theta), math.cos(self.theta)

    def along(self, x, y):
        dx, dy = self.d()
        return x * dx + y * dy

    def side(self, x, y):
        """How far left of the lane line the point is."""
        nx, ny = self.n()
        return x * nx + y * ny - self.c

    def update(self, pose, offset, heading, lookahead):
        """Camera: lane centre `offset` to the left at `lookahead` ahead, at angle `heading`.
        Returns False if the result does not fit the lane line and was not used."""
        x, y, yaw = pose
        px = x + lookahead * math.cos(yaw) - offset * math.sin(yaw)
        py = y + lookahead * math.sin(yaw) + offset * math.cos(yaw)
        theta = wrap(yaw + heading)
        if self.theta is None:
            self.theta = theta
            nx, ny = self.n()
            self.c = px * nx + py * ny
            return True
        if abs(wrap(theta - self.theta)) > self.max_angle:
            return False     # e.g. the tape ends or the finish line: not the lane direction
        e = self.side(px, py)
        lanes = round(e / self.width)          # the camera may see the lane next to it
        e -= lanes * self.width
        if abs(e) > self.width / 4.0:
            return False     # halfway between two lanes: cannot tell which one
        self.c += self.offset_gain * e
        self.theta = wrap(self.theta + self.heading_gain * wrap(theta - self.theta))
        return True

    def point(self, u, shift):
        """Point at distance u along the lane, `shift` metres left of the line."""
        dx, dy = self.d()
        nx, ny = self.n()
        return u * dx + (self.c + shift) * nx, u * dy + (self.c + shift) * ny


class LaneChange:
    """Smooth S from shift s0 to s1 between u0 and u0 + length.
    Its curvature is one sine period: 0 at the start, left, right, 0 at the end, so the
    steering moves smoothly and the car leaves the S already straight in the new lane:
        t = (u - u0) / length,   s = s0 + (s1 - s0) (t - sin(2 pi t) / (2 pi))"""

    def __init__(self, u0, length, s0, s1):
        self.u0, self.length, self.s0, self.s1 = u0, length, s0, s1

    def shift(self, u):
        """Sideways position s, its slope ds/du and the curve's curvature at u."""
        t = (u - self.u0) / self.length
        if t <= 0.0 or t >= 1.0:
            return (self.s0 if t <= 0.0 else self.s1), 0.0, 0.0
        d, w = self.s1 - self.s0, 2.0 * math.pi
        s = self.s0 + d * (t - math.sin(w * t) / w)
        slope = d / self.length * (1.0 - math.cos(w * t))
        d2s = d * w / self.length ** 2 * math.sin(w * t)
        return s, slope, d2s / (1.0 + slope * slope) ** 1.5

    def done(self, u):
        return u >= self.u0 + self.length


class SpeedPI:
    """PI speed control on the encoder speed, with a reference that never asks the tyres for
    more acceleration than `accel` (no wheel spin, no skidding when braking)."""

    def __init__(self, kp, ki, accel, vmax):
        self.kp, self.ki, self.accel, self.vmax = kp, ki, accel, vmax
        self.lead = accel * 0.1      # wheel speed at most 0.1 s of acceleration above the car
        self.ref = 0.0
        self.integral = 0.0

    def step(self, target, measured, dt):
        step = self.accel * dt
        self.ref += max(-step, min(step, target - self.ref))
        # if the car lags (start-up, a bump) do not run away from it: the wheels would spin
        self.ref = min(self.ref, max(measured, 0.0) + self.lead)
        if self.ref <= 0.0 and target <= 0.0:
            self.integral = 0.0
            return 0.0
        e = self.ref - measured
        if self.ref == target:          # integrate only at constant speed: no overshoot
            self.integral = max(-0.2, min(0.2, self.integral + e * dt))  # anti wind-up
        command = self.ref + self.kp * e + self.ki * self.integral
        command = min(command, max(measured, 0.0) + self.lead)          # no wheel spin
        return max(0.0, min(self.vmax, command))


class AutonomousDriver(Node):
    def __init__(self):
        super().__init__('autonomous_driver')
        p = lambda name: param(self, name)                         # noqa: E731
        self.wheelbase = float(p('wheelbase'))
        front_overhang = float(p('front_overhang'))
        self.sensor_x = self.wheelbase + front_overhang      # ultrasonic at the front bumper
        self.max_steer = math.atan(self.wheelbase / (self.wheelbase / math.tan(
            float(p('max_steering_angle'))) + float(p('kingpin_spacing')) / 2.0))
        self.lookahead_cam = float(p('lane_lookahead'))
        self.task_speed = {1: float(p('task1_speed')), 2: float(p('task2_speed'))}
        self.pp_gain = float(p('pp_lookahead_gain'))
        self.pp_min = float(p('pp_lookahead_min'))
        self.pp_max = float(p('pp_lookahead_max'))
        self.steering_delay = float(p('steering_delay'))
        self.start_frames = int(p('start_frames'))
        self.heading_time = float(p('heading_time'))
        self.task2_obstacles = int(p('task2_obstacles'))
        self.final_speed = float(p('task2_final_speed'))
        self.change_controller = str(p('lane_change_controller'))   # heading or pure_pursuit
        self.return_distance = float(p('lane_return_distance'))
        self.max_correction = math.radians(float(p('max_heading_correction_deg')))
        self.min_speed_steer = float(p('heading_min_speed'))
        self.friction = float(p('floor_friction'))
        self.shift = float(p('lane_change_shift'))
        self.steering_use = float(p('lane_change_steering_use'))
        self.reaction = float(p('lane_change_reaction_time'))
        self.margin = float(p('lane_change_margin'))
        # rear axle travel until the front bumper is `finish_overrun` past the finish line
        self.finish = (float(p('tape_length')) + float(p('start_line_gap'))
                       + float(p('finish_overrun')))
        self.lost_distance = float(p('camera_lost_distance'))
        self.obstacle_size = float(p('obstacle_size'))
        # No wheel slip: speed up and brake at most at the grip the rear tyres really give
        # on this floor (measured, see parameters.yaml)
        accel = float(p('max_acceleration'))
        self.pi = SpeedPI(float(p('speed_kp')), float(p('speed_ki')), accel,
                          float(p('max_velocity')))
        self.path = LanePath(float(p('path_offset_gain')), float(p('path_heading_gain')),
                             math.radians(float(p('path_max_angle_deg'))))

        self.pose = None            # EKF x, y, yaw
        self.speed_meas = 0.0       # encoder speed
        self.history = deque(maxlen=100)   # last 2 s of EKF poses (time, pose)
        self.task = 0               # 0 = none
        self.state = 'IDLE'
        self.new_run()

        self.vel_pub = self.create_publisher(Float64, '/velocity', 10)
        self.steer_pub = self.create_publisher(Float64, '/steering_angle', 10)
        self.state_pub = self.create_publisher(String, '/driver/state', 10)
        self.create_subscription(Odometry, '/odom/filtered', self.on_ekf, 20)
        self.create_subscription(Odometry, '/odom/wheel', self.on_wheel, 20)
        self.create_subscription(Vector3Stamped, '/lane/measurement', self.on_lane, 10)
        self.create_subscription(Float64, '/obstacle/distance', self.on_obstacle, 10)
        self.create_subscription(Int32, '/task/start', self.on_start, 10)
        self.create_subscription(Float64MultiArray, '/task/speeds', self.on_speeds, 10)
        self.rate = float(p('publish_rate'))
        self.create_timer(1.0 / self.rate, self.control)
        self.get_logger().info(
            f'Autonomous driver ready: Task 1 {self.task_speed[1]:.2f} m/s, Task 2 '
            f'{self.task_speed[2]:.2f} m/s, acceleration limit {accel:.2f} m/s^2. '
            f'Waiting for /task/start')

    def plan_lane_change(self, v):
        """Length of the S and how far before the obstacle it starts, at speed v (the same
        formulas as tools/lane_change_planner.py):
          no slip:   L >= v sqrt(2 pi W / (mu g))
          steering:  L >= sqrt(2 pi W wheelbase / (steering_use tan(max steering)))
          start = reaction + L + margin before the obstacle (the S ends before it)"""
        W = self.shift
        no_slip = v * math.sqrt(2.0 * math.pi * W / (self.friction * 9.81))
        steering = math.sqrt(2.0 * math.pi * W * self.wheelbase
                             / (self.steering_use * math.tan(self.max_steer)))
        self.change_length = max(no_slip, steering)
        self.change_start = v * self.reaction + self.change_length + self.margin

    def new_run(self):
        """Forget everything about the last run (the car may have been put back)."""
        self.path = LanePath(self.path.offset_gain, self.path.heading_gain, self.path.max_angle)
        self.start_results = []     # camera results collected while standing at the start
        self.lane = 0               # target lane: 0 = start lane, 1 = the lane to its left
        self.changes = 0            # lane changes done (obstacles gone round) in this run
        self.change = None          # active LaneChange
        self.u_start = None
        self.u_last_camera = None
        self.obstacle_u = None      # remembered obstacle position along the lane
        self.passed_u = -math.inf   # obstacles before this point are already avoided
        self.pi.ref = 0.0
        self.pi.integral = 0.0

    # ------------------------------------------------------------------ inputs
    def on_speeds(self, m):
        """Speeds chosen in the task panel: [Task 1, Task 2] in m/s (used at the next start)."""
        if len(m.data) == 2:
            self.task_speed = {1: float(m.data[0]), 2: float(m.data[1])}

    def on_start(self, m):
        """Start button: 1 or 2 starts that task from where the car is, 0 stops."""
        if m.data in (1, 2):
            self.new_run()
            self.task = m.data
            self.speed = self.task_speed[m.data]
            self.plan_lane_change(self.speed)
            self.get_logger().info(
                f'{self.speed:.2f} m/s' + (f', lane change {self.change_length:.2f} m long, '
                                          f'starts {self.change_start:.2f} m before an obstacle'
                                          if self.task == 2 else ''))
            self.get_logger().info(f'Start Task {self.task}')
            self.set_state('WAIT')
        else:
            self.task = 0
            self.set_state('IDLE')

    def on_ekf(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)
        self.history.append((Time.from_msg(m.header.stamp).nanoseconds, self.pose))

    def pose_at(self, stamp):
        """Where the car was when the image was taken (the image is processed later, and the
        car has moved meanwhile)."""
        t = Time.from_msg(stamp).nanoseconds
        return min(self.history, key=lambda h: abs(h[0] - t))[1]

    def on_wheel(self, m):
        self.speed_meas = m.twist.twist.linear.x

    def on_lane(self, m):
        """One camera result. During a lane change the camera looks across the lanes at a
        steep angle, so the car drives on the EKF alone and the lane line stays where it was."""
        # not used: standing, during a lane change, and while braking after the finish line
        # (the camera then sees the ends of the tapes and the finish line)
        if not self.history or self.state in ('IDLE', 'CHANGE', 'STOP', 'DONE'):
            return
        if self.state == 'WAIT':
            self.start_results.append((m.vector.x, m.vector.y, m.vector.z))
            return
        self.path.width = m.vector.z
        if self.path.update(self.pose_at(m.header.stamp), m.vector.x, m.vector.y,
                            self.lookahead_cam):
            self.u_last_camera = self.path.along(*self.pose[:2])

    def on_obstacle(self, m):
        if self.task != 2 or self.state != 'FOLLOW' or not math.isfinite(m.data):
            return
        x, y, yaw = self.pose
        u_obs = self.path.along(x, y) + (self.sensor_x + m.data) * math.cos(
            wrap(yaw - self.path.theta))
        if self.path.along(x, y) + self.sensor_x < self.passed_u:
            return          # not past the obstacle we just went round: from the next lane
                            # the sensor can still see its corner, do not take it for a new one
        # remember where it is on the lane (EKF); later readings refine it
        self.obstacle_u = u_obs if self.obstacle_u is None else 0.7 * self.obstacle_u + 0.3 * u_obs

    # ------------------------------------------------------------------ control loop
    def control(self):
        if self.pose is None:
            return
        if self.state in ('IDLE', 'DONE'):
            # brake to a stop (no-slip deceleration), wheels straight
            self.drive(self.pi.step(0.0, self.speed_meas, 1.0 / self.rate), 0.0)
            return
        if self.state == 'WAIT':
            if len(self.start_results) >= self.start_frames:
                pose = self.pose
                offset, heading, width = (median(r[i] for r in self.start_results)
                                          for i in range(3))
                self.path.width = width
                self.path.update(pose, offset, heading, self.lookahead_cam)
                self.u_start = self.u_last_camera = self.path.along(*pose[:2])
                self.set_state('FOLLOW')
            self.drive(0.0, 0.0)
            return
        x, y, yaw = self.pose
        u = self.path.along(x, y)
        target_speed = self.speed
        if self.task == 2 and self.changes >= self.task2_obstacles and self.state == 'FOLLOW':
            target_speed = self.final_speed      # both obstacles gone round: nothing left to
                                                 # detect, drive to the finish at full speed

        if self.state == 'FOLLOW' and self.obstacle_u is not None:
            if self.obstacle_u - (u + self.sensor_x) <= self.change_start:
                shift_now = self.lane * self.path.width
                self.lane = 1 - self.lane
                self.changes += 1
                self.change = LaneChange(u, self.change_length, shift_now,
                                         self.lane * self.path.width)
                self.passed_u = self.obstacle_u + self.obstacle_size
                self.obstacle_u = None
                self.set_state('CHANGE')
        elif self.state == 'CHANGE' and self.change.done(u):
            self.get_logger().info(
                f'Lane change done: {100 * (self.path.side(x, y) - self.change.s1):+.1f} cm from '
                f'the new lane centre, heading {math.degrees(wrap(yaw - self.path.theta)):+.1f} deg, '
                f'lane width {100 * self.path.width:.1f} cm')
            self.change = None
            self.u_last_camera = u
            self.set_state('FOLLOW')
        # distance the speed ramp needs to reach 0 (from the reference speed, not the
        # encoder: one noisy encoder reading must not make the car brake early)
        braking = self.pi.ref ** 2 / (2.0 * self.pi.accel)
        if self.state in ('FOLLOW', 'CHANGE') and u - self.u_start + braking >= self.finish:
            self.set_state('STOP')
        if self.state == 'FOLLOW' and u - self.u_last_camera > self.lost_distance:
            self.set_state('LOST')
        if self.state in ('STOP', 'LOST'):
            target_speed = 0.0
            if self.pi.ref == 0.0 and abs(self.speed_meas) < 0.02:
                self.set_state('DONE')
                self.drive(0.0, 0.0)
                return

        if self.state == 'CHANGE' and self.change_controller == 'pure_pursuit':
            steering = self.pure_pursuit(x, y, yaw, u)
        else:
            steering = self.heading_hold(x, y, yaw, u)
        self.drive(self.pi.step(target_speed, self.speed_meas, 1.0 / self.rate), steering)

    def target(self, u):
        """Where the car should be at u: (s, slope, curvature), s = how far left of the
        start lane's centre line. Straight in a lane, an S during a lane change."""
        if self.change is not None:
            return self.change.shift(u)
        return self.lane * self.path.width, 0.0, 0.0

    def heading_hold(self, x, y, yaw, u):
        """Follow the planned curve (straight lane, or the S of a lane change) by holding the
        heading with the IMU (EKF yaw, smooth: no wobble).
        On the S the wanted heading is the S's direction and the S's curvature is fed forward
        (steered `steering_delay` early for the servo), so the car turns with the curve.
        The wanted heading is the lane direction, turned a little to bring the car back to
        the lane centre over `return_distance` (1 deg for every ~2.6 cm off, at most
        `max_heading_correction`). The lane line itself moves only slowly with the camera,
        so one bad camera frame never reaches the steering."""
        s, slope, _ = self.target(u)
        off = self.path.side(x, y) - s                      # + = left of the lane centre
        correction = max(-self.max_correction,
                         min(self.max_correction, math.atan(off / self.return_distance)))
        heading_error = wrap(self.path.theta + math.atan(slope) - correction - yaw)
        v = max(abs(self.speed_meas), self.min_speed_steer)
        # the steering acts `steering_delay` later: feed forward the curvature there
        _, _, curvature_ff = self.target(u + v * self.steering_delay)
        # turn at heading_error / heading_time: steering for that yaw rate at this speed
        yaw_rate = curvature_ff * v + heading_error / self.heading_time
        steering = math.atan(self.wheelbase * yaw_rate / v)
        return max(-self.max_steer, min(self.max_steer, steering))

    def pure_pursuit(self, x, y, yaw, u):
        """Steering = feed-forward + Pure Pursuit.
        Feed-forward: the planned curve is known, so steer its curvature directly (an S is
        followed without cutting it and without lagging behind it).
        Pure Pursuit: corrects the small error. The goal is `ld` ahead of the car's point on
        the planned curve, along the curve's direction there; on a straight lane this is the
        usual Pure Pursuit goal."""
        ld = min(self.pp_max, max(self.pp_min, self.pp_gain * abs(self.speed_meas)))
        s, slope, _ = self.target(u)
        px, py = self.path.point(u, s)                    # car's point on the planned curve
        # the servo and the car need `steering_delay` to follow a command: steer now for
        # where the car will be then
        _, _, curvature_ff = self.target(u + abs(self.speed_meas) * self.steering_delay)
        heading = self.path.theta + math.atan(slope)      # direction of the curve there
        gx, gy = px + ld * math.cos(heading), py + ld * math.sin(heading)
        # goal point in the car frame
        dx, dy = gx - x, gy - y
        xb = math.cos(yaw) * dx + math.sin(yaw) * dy
        yb = -math.sin(yaw) * dx + math.cos(yaw) * dy
        curvature = curvature_ff + 2.0 * yb / (xb * xb + yb * yb)
        return max(-self.max_steer, min(self.max_steer, math.atan(self.wheelbase * curvature)))

    def drive(self, v, steering):
        self.vel_pub.publish(Float64(data=float(v)))
        self.steer_pub.publish(Float64(data=float(steering)))

    def set_state(self, s):
        self.state = s
        self.get_logger().info(f'State: {s}')
        self.state_pub.publish(String(data=s))


def main():
    rclpy.init()
    node = AutonomousDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.drive(0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
