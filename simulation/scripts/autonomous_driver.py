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
                               measured line -> c and theta are pulled towards it by a
                               small Kalman filter (LanePath), which also finds out how far
                               the camera is turned on its mount and how late its pictures
                               are.  If the measurement is one lane to the side (the detector
                               switched lane), it is moved back by one lane width first.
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
   Steering faults             the servo horn is never mounted exactly straight, the ratio of
                               the linkage is not exactly known, it has play, a servo can be
                               slow. The gyro and the speed tell the steering angle the car
                               really drives: atan(wheelbase * yaw rate / speed). Compared with
                               the angles that were sent, this gives all four while driving, and
                               every command is corrected for them (SteeringModel).
   Careful speed               a car that is off its line or does not point along it is still
                               finding out its faults: it drives slower until it is back.
4. PI speed                    reference ramps at the no-slip acceleration (rear-wheel
                               drive on the granite floor, measured);
                               command = ref + Kp e + Ki integral(e),  e = ref - encoder speed.
                               The wheels never turn much faster than the car really moves
                               (EKF speed), so on a slippery patch they do not spin.
5. Task logic (state machine)
     IDLE      stopped, waiting for a start: /task/start = 1 or 2 (the Start buttons);
               /task/start = 0 stops the car at any time
     WAIT      standing: the lane line is set from the median of the first `start_frames`
               camera results (the first frames after a start can be wrong)
               The car may stand crooked: it first turns into the lane slowly, wheels turned
               before it starts to roll. After a big turn it stops for a moment and looks again
     FOLLOW    drive in the lane;  Task 2: obstacle confirmed -> its position on the lane is
               remembered (EKF), so lost echoes do not matter;  when it is
               the lane change start distance ahead of the sensor -> CHANGE. Until both
               obstacles are passed the car drives at most `task2_search_speed`: faster, the
               ultrasonic would see an obstacle too late to go round it
     CHANGE    lane change along the S, then FOLLOW in the other lane;
               the obstacle just passed is ignored when the sensor sees it from the side,
               and so is everything that stands behind the end of the tapes
     STOP      brake (at the no-slip deceleration) so the car stops with its bumper
               `finish_overrun` past the end of the two tapes: the whole car is then out. There
               is no finish line on the floor. The distance comes from the EKF along the lane,
               corrected by the end of the tapes as soon as the camera sees it, or by both
               tapes being gone from the picture (the wheels slip and are never exactly the
               size in the yaml file: over 10 m that is tens of cm)
     LOST      no camera lane for `camera_lost_distance` metres -> stop
     DONE      stopped after STOP / LOST: speed 0, wheels straight, nothing else moves
               (steering on a standing car would only follow sensor noise)

Inputs   /task/start (std_msgs/Int32)  /task/speeds (Float64MultiArray, [Task 1, Task 2])
         /odom/filtered (EKF)  /odom/wheel (encoder speed)
         /lane/measurement (offset, heading, width + image time)  /lane/tape_end
         /obstacle/distance
         /lane/valid (is there a tape in the picture)
         /lane/camera_mount (what a better known camera mount changes in the lane results)
Outputs  /velocity  /steering_angle  (to vehicle_controller)   /driver/state (text)
         /compensation/steering_offset  the offset learned so far [rad]
         /compensation/camera_yaw       the camera is turned this much to the left [rad]
"""
import math
from collections import deque
from statistics import median

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rcl_interfaces.msg import ParameterDescriptor
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float64, Float64MultiArray, Int32, String
from geometry_msgs.msg import Vector3, Vector3Stamped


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
    """The lane centre line on the floor (odom frame), kept up to date by the camera.

    A small Kalman filter with four values: how far the line is to the side of the car, its
    direction, and two errors of the camera that it finds while driving:
      camera_yaw   the camera is turned on its mount (+ = to the left). It then shows the lane
                   turned although the car stands straight in it. One picture cannot tell which of
                   the two is crooked, but driving can: if the car really pointed that way, the
                   lane would come out more and more to one side. (A camera leaning to its side
                   turns the lane in the picture in the same way, see mount_changed().)
      late         the pictures are older than their time stamp says [s] (slow computer). It shows
                   when the car turns: the lane then turns in the pictures this much later.
    The first direction is only a guess. The more the side position agrees or disagrees with it
    over the distance driven, the surer the direction and the camera errors get."""

    def __init__(self, start_std, camera_std, camera_yaw_std, late_std, late_max, drift, max_angle,
                 camera_x, camera_yaw_drift):
        self.start_std = start_std         # first result: (offset [m], heading [rad]) error
        self.camera_std = camera_std       # every later result, the same
        self.camera_yaw_std, self.late_std = camera_yaw_std, late_std  # how wrong it may be
        self.late_max = late_max
        self.drift = drift                 # growth of the error after 1 m without camera
        self.max_angle = max_angle         # a result turned more than this is not a lane line
        self.camera_x = camera_x           # lens ahead of the rear axle
        self.camera_yaw_drift = camera_yaw_drift    # how much camera_yaw may change in 1 m
        self.camera_yaw = self.late = 0.0
        self.believed = np.zeros((4, 2))    # how much of an error that all the results have had so
                                    # far (offset, heading) went into each of the four values
        self.theta = None   # direction of the lane
        self.c = 0.0        # sideways position of the line (along the left normal)
        self.u0 = 0.0       # where the distance along the line is counted from
        self.width = None   # lane width measured by the camera
        self.seen_from = None       # where the car was at the last picture
        self.unsure()

    def unsure(self):
        """Believe the camera as much as at the start again."""
        side, turn, cam = self.start_std[0] ** 2, self.start_std[1] ** 2, self.camera_yaw_std ** 2
        self.P = np.diag([side, turn + cam, cam, self.late_std ** 2])
        # the direction comes from the camera, so it is wrong by as much as the camera is turned
        self.P[1, 2] = self.P[2, 1] = cam
        self.u_last = None

    def begin(self, pose, offset, heading, lookahead):
        """Put the line where the camera sees it now, the car stands still. Also a second time in
        the same run: the distance driven goes on and the car stays in its lane."""
        x, y, yaw = pose
        side, along = lookahead * math.sin(heading) - offset * math.cos(heading), 0.0
        if self.theta is not None:
            side -= round((side - self.side(x, y)) / self.width) * self.width
            along = self.along(x, y)
        self.camera_yaw = 0.0
        self.unsure()
        self.believed = np.array([[1.0, -lookahead], [0.0, 1.0], [0.0, 0.0], [0.0, 0.0]])
        self.seen_from = x, y
        self.set_line(x, y, side, along, wrap(yaw + heading))

    def mount_changed(self, offset, heading):
        """The lane detector knows better now how the camera is mounted. With that its last result
        would have been different by this much, so all the results before had about this error.
        Take it back out of the values it went into: at the start into the line, after some
        driving into camera_yaw. They are less sure again."""
        if self.theta is None:
            return
        error = -self.believed @ np.array([offset, heading])
        self.move(*(float(v) for v in error))
        self.P += np.outer(error, error)

    def move(self, side, theta, camera_yaw, late):
        """Take these errors off the four values. The line is moved where the last picture was
        taken."""
        x, y = self.seen_from
        self.camera_yaw -= camera_yaw
        self.late = max(0.0, min(self.late_max, self.late - late))
        self.set_line(x, y, self.side(x, y) + side, self.along(x, y), wrap(self.theta - theta))

    def camera_yaw_error(self):
        """How wrong camera_yaw may still be (standard deviation)."""
        return math.sqrt(self.P[2, 2])

    def d(self):
        return math.cos(self.theta), math.sin(self.theta)

    def n(self):
        return -math.sin(self.theta), math.cos(self.theta)

    def along(self, x, y):
        dx, dy = self.d()
        return x * dx + y * dy - self.u0

    def side(self, x, y):
        """How far left of the lane line the point is."""
        nx, ny = self.n()
        return x * nx + y * ny - self.c

    def set_line(self, x, y, side, along, theta):
        """Turn the line about the car, not about the odom origin: that can be hundreds of
        metres away after many runs, and the smallest turn would then push the line aside and
        change the distance driven along it."""
        self.theta = theta
        dx, dy = self.d()
        self.c = -x * dy + y * dx - side
        self.u0 = x * dx + y * dy - along

    def measured_side(self, pose, offset, lookahead):
        """How far left of the lane line the camera puts the lane centre."""
        x, y, yaw = pose
        offset += (lookahead - self.camera_x) * math.tan(self.camera_yaw)
        e = self.side(x + lookahead * math.cos(yaw) - offset * math.sin(yaw),
                      y + lookahead * math.sin(yaw) + offset * math.cos(yaw))
        return e - round(e / self.width) * self.width     # it may see the lane next to it

    def fits(self, pose, offset, lookahead, limit):
        return abs(self.measured_side(pose, offset, lookahead)) < limit

    def update(self, pose, turn_rate, offset, heading, lookahead):
        """Camera: lane centre `offset` to the left at `lookahead` ahead, at angle `heading`, seen
        when the car was at `pose` and turned at `turn_rate`.
        Returns False if the result does not fit the lane line and was not used."""
        x, y, yaw = pose
        theta = wrap(yaw + heading + self.camera_yaw)
        turned = wrap(theta - self.theta)
        if abs(turned) > self.max_angle:
            return False     # e.g. the tape ends: not the lane direction
        e = self.measured_side(pose, offset, lookahead)
        if abs(e) > self.width / 4.0:
            return False     # halfway between two lanes: cannot tell which one
        # driving on: a wrong direction becomes a wrong side position
        u = self.along(x, y)
        du = 0.0 if self.u_last is None else max(0.0, u - self.u_last)
        self.u_last = u
        F = np.eye(4)
        F[0, 1] = du
        P = F @ self.P @ F.T
        P[0, 0] += self.drift[0] ** 2 * du
        P[1, 1] += self.drift[1] ** 2 * du
        P[2, 2] += self.camera_yaw_drift ** 2 * du
        # what the camera measures: its offset at `lookahead` and its heading
        H = np.array([[1.0, lookahead, self.camera_x - lookahead, lookahead * turn_rate],
                      [0.0, 1.0, -1.0, turn_rate]])
        S = H @ P @ H.T + np.diag([self.camera_std[0] ** 2, self.camera_std[1] ** 2])
        K = P @ H.T @ np.linalg.inv(S)
        self.P = (np.eye(4) - K @ H) @ P
        self.believed = F @ self.believed
        self.believed += K @ (np.eye(2) - H @ self.believed)
        self.seen_from = x, y
        self.move(*(float(v) for v in -K @ np.array([e, turned])))
        return True

    def point(self, u, shift):
        """Point at distance u along the lane, `shift` metres left of the line."""
        dx, dy = self.d()
        nx, ny = self.n()
        u, side = u + self.u0, self.c + shift
        return u * dx + side * nx, u * dy + side * ny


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


class SteeringModel:
    """Finds out how the steering of this car really behaves, and what must be sent to get the
    wanted wheel angle.

    The gyro and the speed tell the angle the car really drives: atan(wheelbase * yaw rate /
    speed). A small set of possible servos (every `lags` with every `plays`) follows the same
    commands: the servo turns towards the command with its lag, and the wheels only move when
    the free play is taken up. For each of them  real angle = offset + ratio x its wheel angle  is
    fitted (least squares), and the one that fits the gyro best is believed."""

    def __init__(self, wheelbase, limit, lags, plays, start, start_std, offset_drift, error,
                 memory, prior, learn_max, min_speed, take_up):
        self.wheelbase, self.limit = wheelbase, limit
        self.lag, self.play = (np.array(v) for v in zip(*((a, b) for a in lags for b in plays)))
        self.start = start                  # offset at the start of a run
        self.start_std = start_std          # how wrong the (offset, ratio) may be then
        self.offset_drift = offset_drift    # how much the offset may change in 1 s
        self.error = error                  # error of a measured angle
        self.memory = memory                # the fit of the last seconds counts
        # a slower servo or more play must fit clearly better before it is believed
        self.prior = prior[0] * (self.lag / self.lag.min() - 1.0) + prior[1] * self.play
        self.learn_max = learn_max          # further out the wheels may be at their stop
        self.min_speed = min_speed
        self.take_up = take_up
        self.servo = np.zeros(len(self.lag))        # where servo and wheels stand now
        self.wheels = np.zeros(len(self.lag))
        self.reset()

    def reset(self):
        n = len(self.lag)
        self.offset, self.ratio = np.full(n, self.start), np.ones(n)
        self.P = np.tile(np.diag([self.start_std[0] ** 2, self.start_std[1] ** 2]), (n, 1, 1))
        self.misfit = np.zeros(n)
        self.doubt = np.zeros(n)    # how wrong the wheel angle of this servo may be
        self.best = int(np.argmin(self.prior))

    def command(self, angle, dt):
        """An angle was sent: all the possible servos follow it."""
        self.servo += (angle - self.servo) * np.minimum(1.0, dt / self.lag)
        half = self.play / 2.0
        self.wheels = np.clip(self.wheels, self.servo - half, self.servo + half)

    def learn(self, yaw_rate, speed, dt):
        """Compare the angle the car drives with what every possible servo would do."""
        # a weak servo does not get far: after a big angle it is not known where it turns back from
        far = np.abs(self.wheels) > self.learn_max
        self.doubt = np.where(far, np.abs(self.wheels) - self.learn_max / 2.0,
                              self.doubt * (1.0 - np.minimum(1.0, dt / self.lag)))
        if speed < self.min_speed or far[self.best]:
            return
        measured = math.atan(self.wheelbase * yaw_rate / speed)
        ones = np.ones(len(self.lag))
        H = np.stack([ones, self.wheels], axis=1)
        P = self.P
        P[:, 0, 0] += self.offset_drift ** 2 * dt
        PH = np.einsum('nij,nj->ni', P, H)
        S = np.einsum('ni,ni->n', H, PH) + self.error ** 2 + self.doubt ** 2
        K = PH / S[:, None]
        r = measured - self.offset - self.ratio * self.wheels
        self.offset = np.clip(self.offset + K[:, 0] * r, -self.limit[0], self.limit[0])
        self.ratio = np.clip(self.ratio + K[:, 1] * r, 1.0 - self.limit[1], 1.0 + self.limit[1])
        self.P = P - np.einsum('ni,nj->nij', K, PH)
        self.misfit += (r * r / S - self.misfit) * dt / self.memory
        self.best = int(np.argmin(self.misfit + self.prior))

    def follow_time(self, step):
        """How long the wheels need to follow a small change of the command, `step` rad: the
        servo has its lag, and it has to take up the play first."""
        return self.lag[self.best] * (1.0 + self.play[self.best] / step)

    def to_send(self, wanted):
        """The command that brings the wheels to the wanted angle: with the offset and the ratio
        taken off, and on through the free play in the direction the wheels have to move."""
        i = self.best
        angle = (wanted - self.offset[i]) / self.ratio[i]
        move = max(-1.0, min(1.0, (angle - self.wheels[i]) / self.take_up))
        return angle + move * self.play[i] / 2.0


class SpeedPI:
    """PI speed control on the encoder speed, with a reference that never asks the tyres for
    more acceleration than `accel` (no wheel spin, no skidding when braking)."""

    def __init__(self, kp, ki, accel, vmax):
        self.kp, self.ki, self.accel, self.vmax = kp, ki, accel, vmax
        self.lead = accel * 0.1      # wheel speed at most 0.1 s of acceleration above the car
        self.ref = 0.0
        self.integral = 0.0

    def step(self, target, measured, car_speed, dt):
        """measured = encoder speed (the wheels), car_speed = how fast the car really moves."""
        step = self.accel * dt
        self.ref += max(-step, min(step, target - self.ref))
        # if the car lags (start-up, a bump) do not run away from it: the wheels would spin
        self.ref = min(self.ref, max(car_speed, 0.0) + self.lead)
        if self.ref <= 0.0 and target <= 0.0:
            self.integral = 0.0
            return 0.0
        e = self.ref - measured
        if self.ref == target:          # integrate only at constant speed: no overshoot
            self.integral = max(-0.2, min(0.2, self.integral + e * dt))  # anti wind-up
        command = self.ref + self.kp * e + self.ki * self.integral
        command = min(command, max(car_speed, 0.0) + self.lead)         # no wheel spin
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
        self.other_delay = float(p('steering_other_delay'))
        self.start_frames = int(p('start_frames'))
        self.heading_time = float(p('heading_time'))
        self.heading_lead = float(p('heading_lead'))
        self.task2_obstacles = int(p('task2_obstacles'))
        self.final_speed = float(p('task2_final_speed'))
        self.search_speed = float(p('task2_search_speed'))
        self.change_controller = str(p('lane_change_controller'))   # heading or pure_pursuit
        self.return_distance = float(p('lane_return_distance'))
        self.max_correction = math.radians(float(p('max_heading_correction_deg')))
        self.min_speed_steer = float(p('heading_min_speed'))
        self.grip = float(p('lane_change_grip_use')) * float(p('floor_friction')) * 9.81
        self.shift = float(p('lane_change_shift'))
        self.steering_use = float(p('lane_change_steering_use'))
        self.long_change = float(p('lane_change_length'))
        self.reaction = float(p('lane_change_reaction_time'))
        self.margin = float(p('lane_change_margin'))
        # rear axle travel until the front bumper is at the end of the tapes
        self.finish = float(p('tape_length')) + float(p('start_line_gap'))
        self.overrun = float(p('finish_overrun'))           # drive on this far past it
        self.end_window = float(p('finish_search_window'))
        self.end_count = int(p('finish_confirm_count'))
        self.end_spread = float(p('finish_confirm_spread'))
        self.end_far = float(p('finish_max_distance'))
        self.end_sure = float(p('finish_sure_distance'))
        self.end_blind = float(p('finish_blind_distance'))
        self.crooked = math.radians(float(p('crooked_min_deg')))
        self.crooked_speed = float(p('crooked_speed'))
        self.crooked_very = math.radians(float(p('crooked_look_deg')))
        self.crooked_sure = math.radians(float(p('crooked_sure_deg')))
        self.look_wait = float(p('crooked_look_time'))
        self.look_max = float(p('crooked_look_max_time'))
        self.look_frames = int(p('crooked_look_frames'))
        self.crooked_distance = float(p('crooked_turn_distance'))
        self.crooked_lead = float(p('crooked_lead'))
        self.lost_distance = float(p('camera_lost_distance'))
        self.careful_speed = float(p('careful_speed'))
        self.careful_error = float(p('careful_error_start')), float(p('careful_error_full'))
        self.careful_ahead = float(p('careful_look_ahead'))
        self.careful_time = float(p('careful_time'))
        self.careful_follow = float(p('careful_follow_distance'))
        self.careful_step = math.radians(float(p('careful_step_deg')))
        self.careful_change = float(p('careful_change_error'))
        self.obstacle_size = float(p('obstacle_size'))
        # No wheel slip: speed up and brake at most at the grip the rear tyres really give
        # on this floor (measured, see parameters.yaml)
        accel = float(p('max_acceleration'))
        self.pi = SpeedPI(float(p('speed_kp')), float(p('speed_ki')), accel,
                          float(p('max_velocity')))
        def pair(name):
            return float(p(f'path_{name}_offset')), math.radians(float(p(f'path_{name}_deg')))
        self.path_settings = (pair('start_error'), pair('camera_error'),
                              math.radians(float(p('path_camera_yaw_deg'))),
                              float(p('path_camera_late')), float(p('path_camera_late_max')),
                              pair('drift'),
                              math.radians(float(p('path_max_angle_deg'))),
                              self.sensor_x + float(p('camera_ahead_of_bumper')),
                              math.radians(float(p('path_camera_yaw_drift_deg'))))
        self.path = LanePath(*self.path_settings)

        self.rate = float(p('publish_rate'))
        deg = lambda name: math.radians(float(p(name)))             # noqa: E731
        self.steering = SteeringModel(
            self.wheelbase,
            (deg('steering_offset_max_deg'), float(p('steering_ratio_max_error'))),
            [float(v) for v in p('steering_lags')],
            [math.radians(float(v)) for v in p('steering_plays_deg')],
            deg('steering_offset_start_deg'),
            (deg('steering_offset_error_deg'), float(p('steering_ratio_error'))),
            deg('steering_offset_drift_deg'), deg('steering_measure_error_deg'),
            float(p('steering_memory')),
            (float(p('steering_lag_doubt')), float(p('steering_play_doubt')) / math.radians(1.0)),
            deg('steering_learn_max_deg'), float(p('steering_learn_min_speed')),
            deg('steering_take_up_deg'))

        self.pose = None            # EKF x, y, yaw
        self.car_speed = 0.0        # EKF speed
        self.yaw_rate = 0.0         # EKF yaw rate (gyro)
        self.speed_meas = 0.0       # encoder speed
        self.history = deque(maxlen=100)   # last 2 s of EKF poses (time, pose)
        self.task = 0               # 0 = none
        self.state = 'IDLE'
        self.new_run()

        self.vel_pub = self.create_publisher(Float64, '/velocity', 10)
        self.steer_pub = self.create_publisher(Float64, '/steering_angle', 10)
        self.state_pub = self.create_publisher(String, '/driver/state', 10)
        self.offset_pub = self.create_publisher(Float64, '/compensation/steering_offset', 10)
        self.yaw_pub = self.create_publisher(Float64, '/compensation/camera_yaw', 10)
        self.create_subscription(Odometry, '/odom/filtered', self.on_ekf, 20)
        self.create_subscription(Odometry, '/odom/wheel', self.on_wheel, 20)
        self.create_subscription(Vector3Stamped, '/lane/measurement', self.on_lane, 10)
        self.create_subscription(Vector3Stamped, '/lane/tape_end', self.on_tape_end, 10)
        self.create_subscription(Bool, '/lane/valid', self.on_lane_valid, 10)
        self.create_subscription(Vector3, '/lane/camera_mount', self.on_mount, 10)
        self.create_subscription(Float64, '/obstacle/distance', self.on_obstacle, 10)
        self.create_subscription(Int32, '/task/start', self.on_start, 10)
        self.create_subscription(Float64MultiArray, '/task/speeds', self.on_speeds, 10)
        self.create_timer(1.0 / self.rate, self.control)
        self.get_logger().info(
            f'Autonomous driver ready: Task 1 {self.task_speed[1]:.2f} m/s, Task 2 '
            f'{self.task_speed[2]:.2f} m/s, acceleration limit {accel:.2f} m/s^2. '
            f'Waiting for /task/start')

    def plan_lane_change(self, v):
        """How long the S is and how far before the obstacle it starts, at speed v (the same
        formulas as tools/lane_change_planner.py). The shortest S the car can drive:
          grip:      L >= v sqrt(2 pi W / (grip_use mu g))
          steering:  L >= sqrt(2 pi W wheelbase / (steering_use tan(max steering)))
        If the obstacle is seen early enough the S is longer (`lane_change_length`): a softer
        curve needs less steering and less grip, so a weak servo or a slippery floor matter less.
          start = reaction + L + margin before the obstacle (the S ends before it)"""
        W = 2.0 * math.pi * self.shift
        no_slip = v * math.sqrt(W / self.grip)
        steering = math.sqrt(W * self.wheelbase / (self.steering_use * math.tan(self.max_steer)))
        self.shortest_change = max(no_slip, steering)
        self.change_length = max(self.shortest_change, self.long_change)
        self.before_change = v * self.reaction + self.margin

    def new_run(self):
        """Forget everything about the last run (the car may have been put back)."""
        self.path = LanePath(*self.path_settings)
        self.start_results = []     # camera results collected while standing at the start
        self.lane = 0               # target lane: 0 = start lane, 1 = the lane to its left
        self.changes = 0            # lane changes done (obstacles gone round) in this run
        self.change = None          # active LaneChange
        self.u_start = None
        self.u_finish = None        # rear axle position where the bumper is at the end of the tapes
        self.finish_seen = False    # the camera has found the end of the tapes ...
        self.finish_sure = False    # ... and has seen it from near
        self.ends = deque(maxlen=self.end_count)     # where the last pictures put it
        self.go_on = deque(maxlen=self.end_count)    # ... and how far the tapes go at least
        self.u_tapes = -math.inf    # ... the furthest of that
        self.tapes_gone = False     # they have left the picture
        self.unseen = 0             # pictures in a row without any tape ...
        self.u_unseen = 0.0         # ... since here
        self.turning_in = False     # crooked start: still turning into the lane
        self.very_crooked = False   # ... very much: it stands still and looks again after that
        self.looking = False        # ... doing that now
        self.stood = 0.0            # ... for so long [s]
        self.trouble = 0.0          # how far the car was off its line lately [m]
        self.steering.reset()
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
            text = ''
            if self.task == 2:
                # as long as there are obstacles to find, not faster than the ultrasonic allows
                self.speed = min(self.speed, self.search_speed)
                self.plan_lane_change(self.speed)
                text = (f' until both obstacles are passed, lane change {self.change_length:.2f} m '
                        f'long ({self.shortest_change:.2f} m if one is seen late)')
            self.get_logger().info(f'{self.speed:.2f} m/s{text}')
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
        self.car_speed = m.twist.twist.linear.x
        self.yaw_rate = m.twist.twist.angular.z

    def pose_at(self, stamp):
        """Where the car was when the image was taken (the image is processed later, and the
        car has moved meanwhile), and how fast it was turning then."""
        t = Time.from_msg(stamp).nanoseconds - 1e9 * self.path.late
        i = min(range(len(self.history)), key=lambda k: abs(self.history[k][0] - t))
        (t0, a), (t1, b) = (self.history[max(0, i - 5)],
                            self.history[min(len(self.history) - 1, i + 5)])
        return self.history[i][1], wrap(b[2] - a[2]) / (1e-9 * (t1 - t0)) if t1 > t0 else 0.0

    def on_wheel(self, m):
        self.speed_meas = m.twist.twist.linear.x

    def on_lane(self, m):
        """One camera result."""
        # not used: standing, and while braking at the end of the tapes (the camera then sees
        # only their last pieces)
        if not self.history or self.state in ('IDLE', 'STOP', 'DONE'):
            return
        if self.state == 'WAIT':
            self.start_results.append((m.vector.x, m.vector.y, m.vector.z))
            return
        self.path.width = m.vector.z
        if self.turning_in:
            if self.looking:
                self.start_results.append((m.vector.x, m.vector.y, m.vector.z))
                return
            self.path.unsure()          # the picture still gets better: believe the last ones
        if self.path.update(*self.pose_at(m.header.stamp), m.vector.x, m.vector.y,
                            self.lookahead_cam):
            self.u_last_camera = self.path.along(*self.pose[:2])

    def on_mount(self, m):
        self.path.mount_changed(m.x, m.y)

    def end_possible(self):
        """Task 2: before both obstacles are passed it is one of them that hides the tapes."""
        return self.state in ('FOLLOW', 'STOP') and (
            self.task == 1 or self.changes >= self.task2_obstacles)

    def on_tape_end(self, m):
        """There is no finish line on the floor: the finish is where the tapes end. Correct the
        finish distance when some pictures in a row agree about it. The last ones are the best:
        the car is nearer (wrong wheel sizes and angles matter less) and slower (late pictures
        put the end too far away, by the way driven meanwhile).
        The tapes are there at least as far as they are seen, so the finish is never nearer than
        that. Far away the tape is too thin to be seen, there it only seems to end. But an end
        seen from near is sure: a line that seems to go on behind it is not the tape."""
        if not self.history or self.turning_in or not self.end_possible():
            return
        pose, _ = self.pose_at(m.header.stamp)
        end = self.path.along(*pose[:2]) + m.vector.x - self.sensor_x
        expected = self.u_start + self.finish
        if (abs(end - expected) > self.end_window       # something else hides the tape
                or not self.path.fits(pose, m.vector.z, self.lookahead_cam, self.end_spread)):
            return                                      # these are not the tapes of the lane
        if self.finish_sure and end > self.u_finish + self.end_spread:
            return
        self.go_on.append(end)
        if len(self.go_on) == self.end_count:
            self.u_tapes = max(self.u_tapes, median(self.go_on))
            if median(self.go_on) > self.u_finish:
                self.u_finish = median(self.go_on)
                self.tapes_gone = False
        if m.vector.y < 0.5 or m.vector.x > self.end_far:
            return
        self.ends.append(end)
        if (len(self.ends) == self.end_count
                and max(self.ends) - min(self.ends) < self.end_spread):
            self.u_finish = median(self.ends)
            self.finish_sure = self.finish_sure or m.vector.x < self.end_sure
            if not self.finish_seen:
                self.finish_seen = True
                self.get_logger().info(
                    f'End of the tapes seen, {100 * (self.u_finish - expected):+.0f} cm from '
                    'where the wheels say it is')

    def on_lane_valid(self, m):
        """The end of the tapes was not recognised, but near the finish both tapes are gone from
        the picture: then they have just ended. The camera cannot see the floor right in front of
        the car, so the bumper is still `finish_blind_distance` before the end. If it was only
        glare, the next pictures show tapes again and on_tape_end() moves the finish on."""
        if (m.data or self.finish_seen or self.tapes_gone or self.pose is None
                or not self.end_possible()):
            self.unseen = 0
            return
        u = self.path.along(*self.pose[:2])
        if self.unseen == 0:
            self.u_unseen = u
        self.unseen += 1
        end = max(self.u_unseen + self.end_blind, self.u_tapes)
        if (self.unseen >= self.end_count
                and abs(end - self.u_start - self.finish) < self.end_window):
            self.u_finish = end
            self.tapes_gone = True
            self.get_logger().info('Both tapes are gone from the picture: they end here')

    def on_obstacle(self, m):
        if self.task != 2 or self.state != 'FOLLOW' or not math.isfinite(m.data):
            return
        if self.turning_in:
            return          # not pointing along the lane yet: who knows in which lane this is
        x, y, yaw = self.pose
        u_obs = self.path.along(x, y) + (self.sensor_x + m.data) * math.cos(
            wrap(yaw - self.path.theta))
        if self.path.along(x, y) + self.sensor_x < self.passed_u:
            return          # not past the obstacle we just went round: from the next lane
                            # the sensor can still see its corner, do not take it for a new one
        if u_obs > self.u_finish:
            return          # behind the end of the tapes: a wall or a person, not in the way
        # remember where it is on the lane (EKF); later readings refine it
        self.obstacle_u = u_obs if self.obstacle_u is None else 0.7 * self.obstacle_u + 0.3 * u_obs

    # ------------------------------------------------------------------ control loop
    def control(self):
        if self.pose is None:
            return
        if self.state in ('IDLE', 'DONE'):
            # brake to a stop (no-slip deceleration), wheels straight
            self.drive(self.speed_step(0.0), 0.0)
            return
        if self.state == 'WAIT':
            if len(self.start_results) >= self.start_frames:
                pose = self.pose
                self.look()
                self.u_start = self.u_last_camera = self.path.along(*pose[:2])
                self.u_finish = self.u_start + self.finish
                crooked = abs(wrap(self.path.theta - pose[2]))
                self.turning_in = crooked > self.crooked
                self.very_crooked = crooked > self.crooked_very
                self.standing = round(self.steering_delay * self.rate) if self.turning_in else 0
                self.set_state('FOLLOW')
            self.drive(0.0, 0.0)
            return
        x, y, yaw = self.pose
        u = self.path.along(x, y)
        # not learned: in the S (the tyres slide sideways a little), while it stops to look again
        if self.state != 'CHANGE' and not self.looking:
            self.steering.learn(self.yaw_rate, self.car_speed, 1.0 / self.rate)
        if self.turning_in:
            self.turn_in(yaw)
            return
        target_speed = self.speed
        if (self.task == 2 and self.changes >= self.task2_obstacles
                and self.state in ('FOLLOW', 'STOP')):
            target_speed = self.final_speed      # both obstacles gone round: nothing left to
                                                 # detect, drive to the finish at full speed

        if self.state == 'FOLLOW' and self.obstacle_u is not None:
            # start so that the S ends before the obstacle. Seen late: start at once, shorter
            room = self.obstacle_u - (u + self.sensor_x) - self.before_change
            if room <= self.change_length:
                length = max(self.shortest_change, room)
                shift_now = self.lane * self.path.width
                self.lane = 1 - self.lane
                self.changes += 1
                self.change = LaneChange(u, length, shift_now,
                                         self.lane * self.path.width)
                self.passed_u = self.obstacle_u + self.obstacle_size
                self.obstacle_u = None
                self.get_logger().info(f'Lane change {length:.2f} m long, starts '
                                       f'{room + self.before_change:.2f} m before the obstacle')
                self.set_state('CHANGE')
        elif self.state == 'CHANGE' and self.change.done(u):
            self.get_logger().info(
                f'Lane change done: {100 * (self.path.side(x, y) - self.change.s1):+.1f} cm from '
                f'the new lane centre, heading {math.degrees(wrap(yaw - self.path.theta)):+.1f} deg, '
                f'lane width {100 * self.path.width:.1f} cm')
            self.change = None
            self.u_last_camera = u
            self.set_state('FOLLOW')
        target_speed = min(target_speed, self.careful_limit(x, y, yaw, u))
        if self.very_crooked:       # the car still points as wrong as the camera does on its mount:
            target_speed = min(target_speed, self.crooked_speed)    # slowly until that is known
            self.very_crooked = self.path.camera_yaw_error() > self.crooked_sure
        # distance the speed ramp needs to reach 0 (from the reference speed, not the
        # encoder: one noisy encoder reading must not make the car brake early)
        braking = self.pi.ref ** 2 / (2.0 * self.pi.accel)
        to_go = self.u_finish + self.overrun - u
        if self.state in ('FOLLOW', 'CHANGE') and to_go <= braking:
            self.set_state('STOP')
        elif self.state == 'STOP' and to_go > braking + self.overrun:
            self.u_last_camera = u              # the tapes go on: it was not the end
            self.set_state('FOLLOW')
        if self.state == 'FOLLOW' and u - self.u_last_camera > self.lost_distance:
            self.set_state('LOST')
        if self.state in ('STOP', 'LOST'):
            # the speed from which the car can just stop there; follows a corrected finish
            stopping = self.state == 'STOP' and to_go > 0.01
            target_speed = (min(target_speed, math.sqrt(2.0 * self.pi.accel * to_go))
                            if stopping else 0.0)
            if self.stands():
                self.set_state('DONE')
                self.drive(0.0, 0.0)
                return

        if self.state == 'CHANGE' and self.change_controller == 'pure_pursuit':
            steering = self.pure_pursuit(x, y, yaw, u)
        else:
            steering = self.heading_hold(x, y, yaw, u)
        self.drive(self.speed_step(target_speed), steering)

    def careful_limit(self, x, y, yaw, u):
        """The fastest the car should go now. A car that is not where it should be, or does not
        point where it should, is still finding out its own faults: it slows down until it has
        them, so the error stays small. A car that follows its line well is never slowed down.
        And wheels that follow late (weak servo, play) may not go far in that time."""
        s, slope, _ = self.target(u)
        error = (abs(self.path.side(x, y) - s)
                 + self.careful_ahead * abs(wrap(yaw - self.path.theta - math.atan(slope))))
        if self.change is not None:         # in the S even a healthy car lags behind a little
            error -= self.careful_change
        # rises at once, goes down slowly
        self.trouble = max(error, self.trouble * (1.0 - 1.0 / (self.rate * self.careful_time)))
        start, full = self.careful_error
        part = max(0.0, min(1.0, (self.trouble - start) / (full - start)))
        return min(self.pi.vmax + part * (self.careful_speed - self.pi.vmax),
                   self.careful_follow / self.steering.follow_time(self.careful_step))

    def speed_step(self, target):
        return self.pi.step(target, self.speed_meas, self.car_speed, 1.0 / self.rate)

    def stands(self):
        return self.pi.ref == 0.0 and abs(self.speed_meas) < 0.02

    def look(self):
        """The car stands still: the lane line is where the camera results collected say."""
        offset, heading, self.path.width = (median(r[i] for r in self.start_results)
                                            for i in range(3))
        self.path.begin(self.pose, offset, heading, self.lookahead_cam)

    def turn_in(self, yaw):
        """Crooked start: turn the wheels first, then roll slowly round the tightest curve that
        is needed until the car points along the lane. The wheels need `crooked_lead` to come
        back, and the car turns on meanwhile: steer for the angle it will have then. The camera
        sees the lane better and better during the turn, so its last results count most.
        But late pictures are wrong while the car turns. So after a big turn it stands still for a
        moment and looks again."""
        error = wrap(self.path.theta - yaw)
        if self.very_crooked and abs(error) < self.crooked / 2.0:
            self.looking = True
        if self.looking:
            self.drive(self.speed_step(0.0), 0.0)
            if self.stands():
                self.stood += 1.0 / self.rate
            if self.stood < self.look_wait:         # the pictures from the turn are still coming
                self.start_results = []
            elif len(self.start_results) >= self.look_frames:
                self.look()
                self.turning_in = self.looking = False
            elif self.stood > self.look_max:        # no lane seen from here: go on without
                self.path.unsure()
                self.turning_in = self.looking = False
            return
        if abs(error) < self.crooked / 2.0:
            self.turning_in = False
            self.path.unsure()
        error -= self.yaw_rate * self.crooked_lead
        steering = math.atan(self.wheelbase * error / self.crooked_distance)
        self.standing = max(0, self.standing - 1)
        self.drive(self.speed_step(0.0 if self.standing else min(self.speed, self.crooked_speed)),
                   steering)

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
        the lane centre over `return_distance` (1 deg for every ~1.7 cm off, at most
        `max_heading_correction`). The lane line itself moves only slowly with the camera,
        so one bad camera frame never reaches the steering."""
        s, slope, _ = self.target(u)
        off = self.path.side(x, y) - s                      # + = left of the lane centre
        correction = max(-self.max_correction,
                         min(self.max_correction, math.atan(off / self.return_distance)))
        # ... as it will be when the wheels have followed this command
        heading_error = wrap(self.path.theta + math.atan(slope) - correction - yaw
                             - self.heading_lead * self.steering_delay * self.yaw_rate)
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

    @property
    def steering_delay(self):
        """From a command to the car turning: the servo as found so far, and all the rest."""
        return float(self.steering.lag[self.steering.best]) + self.other_delay

    def drive(self, v, steering):
        """Send speed and steering; the errors of the steering are taken off here."""
        steering = max(-self.max_steer, min(self.max_steer, self.steering.to_send(steering)))
        self.steering.command(steering, 1.0 / self.rate)
        self.vel_pub.publish(Float64(data=float(v)))
        self.steer_pub.publish(Float64(data=float(steering)))
        self.offset_pub.publish(Float64(data=float(self.steering.offset[self.steering.best])))
        self.yaw_pub.publish(Float64(data=self.path.camera_yaw))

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
