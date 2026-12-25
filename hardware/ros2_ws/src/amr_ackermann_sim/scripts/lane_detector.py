#!/usr/bin/env python3
"""Camera lane detection (section 5.3): pure OpenCV feature extraction, no training,
and no real-world sizes of the track (no tape width, no lane width in metres).

Idea: the lane is the strongest PAIR of dark lines that meet at the same vanishing point.
The tape and the tile grout are both dark lines, but the tape is thicker, darker and longer
than the grout in the SAME image, so every score below is relative to the other lines in the
frame, not to a fixed number.

Steps for every camera frame
 1. Grey image, down-scaled by 2, lens distortion removed (cv2.remap), so floor lines are
    straight lines in the image.
 2. Glare mask: pixels near saturation are 'unknown' (neither floor nor tape).
 3. Darkness: black-hat morphology (closing - image) = how much darker each pixel is than
    the floor around it (a median filter first removes the granite grains). Otsu's threshold
    on it gives the dark-feature mask; a small opening cleans what is left.
 4. Line segments: probabilistic Hough transform (HoughLinesP) on the mask. Segments that
    do not point to the horizon in front of the car (cross grout lines) are dropped.
 5. Segments on the same extension are joined into one line candidate, also across gaps
    left by glare (they share the vanishing point and the position at the image bottom).
    Each candidate is refitted with cv2.fitLine on its mask pixels.
 6. Score of each candidate, all relative to the best candidate in the same image:
      thickness  width of the dark run across the line, divided by the distance of the row
                 from the horizon (perspective makes far things thin), median over rows;
      darkness   median black-hat value along the line;
      length     fraction of the image rows it crosses where the line is really present;
      score      weighted geometric mean of the three, so a line has to be good in all of
                 them (a short thick patch or a long thin grout line both lose).
 7. Pair: two strong candidates, side by side, whose intersection is on the horizon
    (vanishing point; the lane looks like a triangle / trapezoid). If several pairs fit
    (Task 2 has three tapes), keep the pair whose lines continue last frame's left and right
    lines (tracking); with no history, the pair around the car. A pair that would jump to
    the next lane is refused while tracking.
    One line hidden (curve, glare, lane change): keep the line that continues last frame's
    line. A line must also look like the tape seen so far in this run (thickness and
    darkness vs. its running average): where the tapes end, only the grout is left.
 8. Both lines are projected onto the floor with the camera height, tilt and field of view;
    the lane centre gives the offset and heading. The lane width is measured here (not
    configured) and only used when one line is hidden. A single line is the left or right
    line depending on which side of the rear axle it passes, so a lane change is followed.

Inputs
  /camera/image_raw, /odom/filtered (how the car turned between two pictures)

Outputs
  /lane/offset   std_msgs/Float64  lane centre at `lane_lookahead` ahead of the rear axle [m],
                                   + = centre is to the left
  /lane/heading  std_msgs/Float64  lane direction relative to the car [rad], + = to the left
  /lane/valid    std_msgs/Bool
  /lane/width    std_msgs/Float64  lane width measured by the camera [m]
  /lane/measurement  geometry_msgs/Vector3Stamped  the same in one message with the time the
                                   image was taken: x = offset, y = heading, z = width
                                   (the driver matches it with where the car was at that time)
  /lane/tape_end  geometry_msgs/Vector3Stamped  x = how far ahead of the rear axle the tapes
                                   can be seen [m], y = 1: they end there, 0: they go on,
                                   z = the lane offset in the same picture [m]
  /lane/free      geometry_msgs/Vector3Stamped  x = no obstacle can stand in the lane nearer
                                   than this ahead of the rear axle, 0 = not known [m],
                                   y = as far as this picture could show that at best [m]
  /lane/camera_mount  geometry_msgs/Vector3  this picture told more about how the camera is
                                   mounted. With that, the result before it would have been
                                   different by x = offset [m], y = heading [rad]
  /compensation/camera_tilt  std_msgs/Float64  camera tilt error found by the camera [rad],
                                   + = it looks further down than camera_pitch_deg
  /compensation/camera_roll  std_msgs/Float64  how much it leans to its right side [rad]
  /camera/calibration  geometry_msgs/Vector3  the stored calibration, sent when it changes:
                                   x = tilt error [rad], y = turned to the left [rad],
                                   z = everything seen too far to the right [m]
  /lane/debug_image  sensor_msgs/Image (only drawn when someone subscribes)

Camera calibration (button)
  Put the car exactly in the middle of a lane, pointing straight along it, and send true on
  /camera/calibrate. What the camera then sees must be "offset 0, heading 0", so whatever it
  measures instead is the error of its mounting. It is taken off from then on, and kept in
  `camera_calibration_file` if that is set. false forgets it.
  It is not a must: without it the tilt and the lean of the camera are measured here (Horizon)
  and a turned camera is found by the driver while it drives (LanePath), only the first
  metre is less exact.

Simulated faults (switches in the task panel, simulation only)
  /disturbance/camera_tilt, _yaw, _roll [rad]: the camera is mounted turned. Turning a camera
  about its lens only re-maps the picture, so the picture is re-mapped to what such a camera
  would see; the code after that is not told.
  /disturbance/camera_delay [s]: a slow computer. It needs this long for each picture and only
  then takes the next one, so there are fewer pictures and each result comes late. The time
  stamp is late too: the driver is not told either.
"""
import json
import math
import os
from collections import deque
from statistics import median

import cv2
import numpy as np


class Horizon:
    """How the camera is mounted: its tilt and how much it leans to its side (roll).

    All tapes are parallel on the floor, so in the picture they all run to the same point: the one
    on the horizon in the direction of the lane. Where that point is depends on the tilt, the
    roll and the way the camera looks. The way it looks is not known, but the gyro tells how much
    it changed since the last picture. So every tape, in every picture, says something, and after
    a small turn only one tilt and one roll fit all of them (an extended Kalman filter).
    A slow camera shows where the car pointed a moment ago: how long ago is found the same way.
    state = tilt, roll, direction of the lane against the gyro, how late the pictures are."""

    def __init__(self, pitch, tilt_error, roll_error, error, drift, turn_error, turn_drift,
                 doubt, new_view, late_jitter):
        self.z = np.array([pitch, 0.0, 0.0, 0.0])
        self.P = np.diag([tilt_error, roll_error, 0.0, 1.0]) ** 2
        self.R, self.turn_error, self.doubt = error ** 2, turn_error, doubt
        self.drift, self.turn_drift = drift, turn_drift
        self.late_jitter = late_jitter
        self.late = 0.0         # how much the car turned just before the last picture
        self.lost = True        # the direction of the lane is not known (yet)
        self.new_view, self.view, self.same = new_view, math.inf, 0

    def trust(self, error, doubt):
        """The mount is known from the calibration: from now on it is corrected only a little.
        Without this a few pictures with bad lines can pretend that the camera leans."""
        known = np.minimum(np.diag(self.P)[:2], error ** 2)
        self.P[:2, :] = self.P[:, :2] = 0.0
        self.P[0, 0], self.P[1, 1] = known
        self.doubt = doubt

    @staticmethod
    def miss(z, line, yaw, late):
        """How far to the side the line passes the point on the horizon."""
        pitch, roll, turn, share = z
        u, v = math.tan(turn + yaw - share * late) / math.cos(pitch), -math.tan(pitch)
        c, s = math.cos(roll), math.sin(roll)
        return line[0] * (c * v - s * u) + line[1] - (c * u + s * v)

    def update(self, lines, yaw=0.0, late=0.0):
        """lines = [(slope, position, error)] of tapes in one picture (unit_line), taken when the
        car pointed to `yaw` (gyro). `late` = how much it turned just before: the picture may be
        older than its time stamp, then `yaw` is wrong by a share of that."""
        if self.lost:           # first guess: the first line is right
            slope, position, _ = lines[0]
            u = position - slope * math.tan(self.z[0])
            self.z[2] = math.atan(u * math.cos(self.z[0])) - yaw + self.z[3] * late
            self.P[2, :] = self.P[:, 2] = 0.0
            self.P[2, 2] = self.turn_error ** 2
            self.lost = False
        # from picture to picture: the mount may move a little, the gyro direction may be wrong
        turn = math.hypot(self.turn_drift, self.late_jitter * late, self.late_jitter * self.late)
        self.late = late
        self.P += np.diag([self.drift, self.drift, turn, 0.0]) ** 2
        # many pictures of the same view have the same error: together they count little more
        # than one
        self.same += 1
        view = self.z[2] + yaw - self.z[3] * late
        if abs(view - self.view) > self.new_view:
            self.view, self.same = view, 1
        step = 1e-4
        for line in lines:
            z = self.z
            for _ in range(3):      # the formula is not linear: once more at the better values
                r = self.miss(z, line, yaw, late)
                h = np.array([(self.miss(z + step * e, line, yaw, late) - r) / step
                              for e in np.eye(4)])
                r += h @ (self.z - z)
                S = h @ self.P @ h + (self.R + line[2] ** 2) * self.same
                most = 2.0 * math.sqrt(S)
                k = self.P @ h / S
                z = self.z - k * max(-most, min(most, r))   # one wrong line must not do much
            if abs(r) > 2.0 * most:
                # does not fit at all: the car was moved by hand, this is not a tape, or the
                # mount is not as believed (if it goes on, it will soon be measured again)
                self.lost = True
                self.P += np.diag([self.doubt, self.doubt, 0.0, 0.0]) ** 2
                return
            self.z = z
            self.P -= np.outer(k, h @ self.P)

    @property
    def pitch(self):
        return float(self.z[0])

    @property
    def roll(self):
        return float(self.z[1])


class LaneVision:
    """All the image processing, without ROS (so it can be tested on saved images)."""

    def __init__(self, p, mount_error=(0.0, 0.0, 0.0), calibration=None):
        """mount_error = simulated (tilt, yaw, roll) of the camera [rad], see fault_rotation();
        calibration = (left, right) line of the picture taken by the Calibrate button, see
        mount()."""
        # Camera mounting and optics (the same numbers build the camera in the model)
        self.cam_x = p['wheelbase'] + p['front_overhang'] + p['camera_ahead_of_bumper']
        self.cam_h = p['camera_height']
        self.hfov = math.radians(p['camera_hfov_deg'])
        self.dist = np.array([p['camera_k1'], p['camera_k2'], p['camera_p1'],
                              p['camera_p2'], p['camera_k3']])
        self.lookahead = p['lane_lookahead']
        # Image-processing settings: fractions of the image or ratios, no metres
        self.scale = int(p['lane_downscale'])
        self.roi_top = p['lane_roi_top_frac']
        self.floor_top = p['lane_floor_top_frac']
        self.kernel_frac = p['lane_blackhat_kernel_frac']
        self.glare_level = p['lane_glare_level']
        self.min_seg = p['lane_min_segment_frac']
        self.max_gap = p['lane_max_gap_frac']
        self.strong = p['lane_strong_ratio']
        self.like = p['lane_like_tape_ratio']
        self.w_thick = p['lane_weight_thickness']
        self.w_dark = p['lane_weight_darkness']
        self.w_len = p['lane_weight_length']
        self.min_rows = p['lane_min_rows_frac']
        self.vp_tol = p['lane_vp_tolerance_frac']
        self.hold = p['lane_hold_time']
        self.track_tol = p['lane_track_tolerance']
        self.smooth = p['lane_smoothing']
        self.nominal_width = p['lane_nominal_width']
        self.width_tol = p['lane_width_tolerance']
        self.max_heading = math.radians(p['lane_start_max_heading_deg'])
        self.max_tilt = math.radians(p['lane_max_tilt_deg'])
        self.line_error = p['lane_line_error_px']
        self.end_rows = int(p['lane_end_rows'])
        self.hide_ratio = p['obstacle_hide_ratio']
        self.design_pitch = math.radians(p['camera_pitch_deg'])
        self.mount_error = mount_error
        self.horizon_settings = (
            self.design_pitch, math.radians(p['lane_tilt_error_deg']),
            math.radians(p['lane_roll_error_deg']), math.radians(p['lane_horizon_error_deg']),
            math.radians(p['lane_horizon_drift_deg']), math.radians(p['lane_turn_error_deg']),
            math.radians(p['lane_turn_drift_deg']), math.radians(p['lane_lost_error_deg']),
            math.radians(p['lane_new_view_deg']), p['lane_late_jitter'])
        self.trusted = (math.radians(p['lane_calibrated_error_deg']),
                        math.radians(p['lane_calibrated_lost_error_deg']))
        self.gyro = 0.0, 0.0        # direction of the car at this picture, turned just before
        self.calibration = calibration
        self.new_horizon()
        self.ready = False
        self.prev = None          # (left, right) lines of the last good frame, image coords
        self.now = self.seen_at = 0.0      # time of this picture and of the last good one [s]
        self.width = None         # measured lane width on the floor [m]
        self.out = None           # smoothed (offset, heading)
        self.used = None          # (left, right) lines it was measured from, and what the mount
        self.change = 0.0, 0.0    # of the camera found now would have changed in it
        self.ref = None           # learned look of the tape: (thickness, darkness), averaged
        self.end = None           # how far the tapes go on, see tape_end()
        self.free = 0.0, 0.0      # how far no obstacle can be, see lane_free()

    def new_horizon(self):
        self.horizon = Horizon(*self.horizon_settings)
        if self.calibration is not None:    # what it says about the tilt is a first picture
            self.horizon.update([(*line, 0.0) for line in self.calibration if line is not None])
            self.horizon.lost = True    # (taken in another place: the direction was different)
            if self.trusted[0] > 0.0:
                self.horizon.trust(*self.trusted)

    # ------------------------------------------------------------------ set-up
    def setup(self, w, h):
        f = (w / 2.0) / math.tan(self.hfov / 2.0)
        self.K = np.array([[f, 0, (w - 1) / 2.0], [0, f, (h - 1) / 2.0], [0, 0, 1.0]])
        self.f, self.cx, self.cy = f, (w - 1) / 2.0, (h - 1) / 2.0
        self.map1, self.map2 = cv2.initUndistortRectifyMap(
            self.K, self.dist, self.fault_rotation(), self.K, (w, h), cv2.CV_16SC2)
        # the strip the real camera did not see is marked as glare = unknown
        self.border = 255 if any(self.mount_error) else 0
        k = max(3, int(self.kernel_frac * w) | 1)
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
        self.w, self.h = w, h
        self.mount()
        self.ready = True

    def mount(self):
        """How the camera is really mounted, as far as it is known now. The two tapes show how far
        it looks down and leans to its side (Horizon). That it is turned or sits off the centre
        line only the calibration can tell: then the car stood straight in the middle of the
        lane, so everything else that this picture shows is the error of the camera."""
        self.pitch, self.roll = self.horizon.pitch, self.horizon.roll
        # row of the horizon (above the image), in the middle column
        self.vh = self.cy - self.f * math.tan(self.pitch) / math.cos(self.roll)
        # first row used: a camera that looks up sees the horizon, only below it is floor
        self.r0 = int(max(self.roi_top, self.vh / self.h + self.floor_top) * self.h)
        self.yaw = self.side = 0.0
        if self.calibration is not None:
            a, b = self.centre(*(None if line is None else self.ground_line(
                self.pixel_line(line)) for line in self.calibration))
            self.yaw = -math.atan(a)
            # turned about the lens, the lane centre moves this much
            self.side = -(a * self.cam_x + b)

    def unit_line(self, line):
        """The same image line, counted from the picture centre in focal lengths."""
        return line[0], (line[1] + line[0] * self.cy - self.cx) / self.f

    def pixel_line(self, line):
        return line[0], line[1] * self.f - line[0] * self.cy + self.cx

    def see_horizon(self, lines):
        """Tapes seen exactly: they run to the horizon. A short piece of tape far from the
        horizon points there less exactly."""
        found = []
        for line in lines:
            lo, hi = self.rows[line]
            error = self.line_error * ((lo + hi) / 2.0 - self.vh) / (hi - lo)
            found.append((*self.unit_line(line), error / self.f))
        if found:
            self.horizon.update(found, *self.gyro)
            if (abs(self.horizon.pitch - self.design_pitch) > self.max_tilt
                    or abs(self.horizon.roll) > self.max_tilt):
                self.new_horizon()      # nonsense: start again
            self.mount()

    def fault_rotation(self):
        """Simulated mounting error: the rotation from the camera of the model to one that looks
        `tilt` further down, `yaw` to the left and leans `roll` to its right side."""
        def camera(pitch):          # its right, down and forward direction in the car frame
            c, s = math.cos(pitch), math.sin(pitch)
            return np.array([[0.0, -s, c], [-1.0, 0.0, 0.0], [0.0, -c, -s]])

        def about_z(angle):
            c, s = math.cos(angle), math.sin(angle)
            return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        tilt, yaw, roll = self.mount_error
        fault = about_z(yaw) @ camera(self.design_pitch + tilt) @ about_z(roll)
        return fault.T @ camera(self.design_pitch)

    def set_mount_error(self, error):
        if error != self.mount_error:
            self.mount_error = error
            self.ready = False        # new image map at the next frame

    def ground(self, u, v):
        """Floor point (x forward from the rear axle, y left) seen at undistorted pixel u, v."""
        xn, yn = (u - self.cx) / self.f, (v - self.cy) / self.f
        c, s = math.cos(self.roll), math.sin(self.roll)
        xn, yn = c * xn - s * yn, s * xn + c * yn          # as if the camera did not lean
        c, s = math.cos(self.pitch), math.sin(self.pitch)
        rx, ry, rz = c - s * yn, -xn, -s - c * yn          # ray, camera pitched down
        if rz >= -1e-6:
            return None
        t = self.cam_h / -rz
        c, s = math.cos(self.yaw), math.sin(self.yaw)      # calibrated turn and side error
        return self.cam_x + t * (rx * c - ry * s), t * (rx * s + ry * c) + self.side

    # ------------------------------------------------------------------ per frame
    def process(self, grey, now, gyro=(0.0, 0.0)):
        """One picture, taken at the time `now` [s], when the car pointed to gyro[0] and had just
        turned by gyro[1] [rad]."""
        self.now, self.gyro = now, gyro
        h0, w0 = grey.shape
        small = cv2.resize(grey, (w0 // self.scale, h0 // self.scale),
                           interpolation=cv2.INTER_AREA)
        if not self.ready:
            self.setup(small.shape[1], small.shape[0])
        g = cv2.remap(small, self.map1, self.map2, cv2.INTER_LINEAR,
                      borderValue=self.border)
        # median filter: removes the granite grains (small dots), keeps lines with sharp edges
        g = cv2.medianBlur(g, 5)

        # 2. glare (saturated) pixels and the margin around them are 'unknown'
        glare = cv2.dilate((g >= self.glare_level).astype(np.uint8), np.ones((5, 5), np.uint8))
        # 3. how much darker than the surrounding floor (black-hat), then Otsu threshold
        bh = cv2.morphologyEx(g, cv2.MORPH_BLACKHAT, self.kernel)
        bh[glare > 0] = 0
        far = bh[:self.r0].copy()           # only for lane_free()
        bh[:self.r0] = 0
        t, _ = cv2.threshold(bh[self.r0:], 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        mask = (bh > max(t, 4)).astype(np.uint8) * 255
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))

        # 4. straight segments
        segs = cv2.HoughLinesP(mask, 1, np.pi / 180, threshold=int(0.05 * self.h),
                               minLineLength=self.min_seg * self.h,
                               maxLineGap=self.max_gap * self.h)
        cands = self.candidates(segs, mask, bh)
        pair = self.pick_pair(cands)
        result = self.measure(pair)
        self.end = self.tape_end(pair, mask, glare) if result is not None else None
        self.free = 0.0, 0.0
        if result is not None:
            # (measure() may have moved r0: cut the mask where `far` ends)
            self.free = self.lane_free(pair, np.vstack([far > max(t / 2, 4), mask[len(far):] > 0]))
        debug = (g, mask, glare, cands, pair)
        return result, debug

    def line_x(self, line, v):
        m, c = line
        return m * v + c

    def candidates(self, segs, mask, bh):
        """5 + 6: join segments into lines and score them."""
        self.rows = {}            # exactly measured lines: (first, last) picture row
        if segs is None:
            return []
        h, w = self.h, self.w
        items = []
        for x1, y1, x2, y2 in segs[:, 0]:
            if abs(y2 - y1) < 2:
                continue
            m = (x2 - x1) / float(y2 - y1)                # x = m * y + c
            c = x1 - m * y1
            xh, xb = m * self.vh + c, m * (h - 1) + c      # at horizon / bottom row
            if abs(xh - self.cx) > 1.2 * w:               # not heading to the horizon ahead
                continue
            items.append((xh, xb, math.hypot(x2 - x1, y2 - y1)))
        # group segments on the same extension (same vanishing point, same bottom position)
        items.sort(key=lambda s: -s[2])
        groups = []
        tol_b, tol_h = 0.012 * w, 0.06 * w
        for xh, xb, L in items:
            for gr in groups:
                if abs(gr['xb'] - xb) < tol_b and abs(gr['xh'] - xh) < tol_h:
                    gr['n'] += L
                    break
            else:
                groups.append({'xb': xb, 'xh': xh, 'n': L})

        ys, xs = np.nonzero(mask)
        table = self.run_table(mask, bh)
        cands = []
        for gr in groups:
            m = (gr['xb'] - gr['xh']) / ((h - 1) - self.vh)
            c = gr['xb'] - m * (h - 1)
            near = np.abs(xs - (m * ys + c)) < 0.01 * w + 1
            if near.sum() < 10:
                continue
            vx, vy, x0, y0 = cv2.fitLine(np.column_stack([xs[near], ys[near]]).astype(np.float32),
                                         cv2.DIST_HUBER, 0, 0.01, 0.01).ravel()
            if abs(vy) < 1e-3:
                continue
            m2 = vx / vy
            line = (m2, x0 - m2 * y0)
            f = self.features(line, table)
            if f is not None:
                cands.append(f)
        # drop duplicates: a thick tape gives several Hough lines inside the same dark band
        cands.sort(key=lambda c: -(c['length'] * c['dark']))
        uniq = []
        for cd in cands:
            if not any(self.overlap(cd, u) for u in uniq):
                uniq.append(cd)
        if not uniq:
            return []
        # relative scores: 1.0 = best line of this frame. Short blobs (a spot, a piece of a
        # crossing grout line) are not used as the reference, so they cannot push the real
        # lines down.
        longest = max(cd['length'] for cd in uniq)
        refs = [cd for cd in uniq if cd['length'] >= 0.3 * longest]
        for key in ('thick', 'dark', 'length'):
            top = max(cd[key] for cd in refs) or 1.0
            for cd in uniq:
                cd[key + '_rel'] = min(1.0, cd[key] / top)
        # weighted geometric mean: a line must be good in all three to score high
        wsum = self.w_thick + self.w_dark + self.w_len
        for cd in uniq:
            cd['score'] = (cd['thick_rel'] ** self.w_thick * cd['dark_rel'] ** self.w_dark
                           * cd['length_rel'] ** self.w_len) ** (1.0 / wsum)
        return uniq

    def half_width(self, cd, v):
        return cd['thick'] * (v - self.vh) / 2.0 + 1.0

    def overlap(self, a, b):
        """Same dark band: they touch on every row where both are seen."""
        lo, hi = max(a['vmin'], b['vmin']), min(a['vmax'], b['vmax'])
        if hi - lo < 4:
            return False
        return all(abs(self.line_x(a['line'], v) - self.line_x(b['line'], v))
                   < self.half_width(a, v) + self.half_width(b, v) for v in np.linspace(lo, hi, 4))

    def run_table(self, mask, bh):
        """For every pixel of every second row: where the dark run it lies in begins and ends, and
        the darkness summed up along the row. Made once per picture for all the lines in it (row
        by row for each line took more than half of the time on the Raspberry Pi)."""
        rows = np.arange(self.r0, self.h, 2)
        dark, col = mask[rows] > 0, np.arange(self.w)
        first = np.maximum.accumulate(np.where(dark, -1, col), axis=1) + 1
        last = np.minimum.accumulate(np.where(dark, self.w, col)[:, ::-1], axis=1)[:, ::-1] - 1
        total = np.zeros((len(rows), self.w + 1), np.int64)
        np.cumsum(bh[rows], axis=1, out=total[:, 1:])
        return rows, dark, first, last, total

    def features(self, line, table):
        """Thickness, darkness and length of the dark band along a line, and the line through
        the middle of that band (the Hough line can lie anywhere inside a thick tape)."""
        rows, dark, first, last, total = table
        u = np.round(self.line_x(line, rows)).astype(int)
        i = np.flatnonzero((u >= 0) & (u < self.w))
        u, inside = u[i], len(i)
        # allow one pixel of fit error
        right, left = np.minimum(u + 1, self.w - 1), np.maximum(u - 1, 0)
        u = np.where(dark[i, u], u, np.where(dark[i, right], right, left))
        on = dark[i, u]
        i, u = i[on], u[on]
        runs, a, b = rows[i], first[i, u], last[i, u]      # row, first, last dark pixel
        darks = (total[i, b + 1] - total[i, a]) / (b - a + 1)
        if inside < 5 or len(runs) < 3:
            return None
        v, a, b = (x.astype(float) for x in (runs, a, b))
        widths = (b - a + 1) / (v - self.vh)               # perspective-free thickness
        thick = float(np.median(widths))
        # rows where the whole band is in the picture and nothing dark is stuck to it
        clean = (np.abs(widths - thick) < 0.4 * thick) & (a > 0) & (b < self.w - 1)
        if clean.sum() >= 5 and np.ptp(v[clean]) > 0.1 * self.h:
            line = self.robust_line(v[clean], (a[clean] + b[clean]) / 2.0)
            self.rows[line] = v[clean].min(), v[clean].max()
        return dict(line=line, thick=thick, dark=float(np.median(darks)),
                    length=len(runs) / max(inside, self.min_rows * len(rows)),
                    vmin=v.min(), vmax=v.max())

    @staticmethod
    def robust_line(v, u):
        """u = m v + c through most of the points: the median slope finds it even when some
        rows belong to something else (finish line, dirt), then least squares on the rest."""
        half = len(v) // 2
        m = np.median((u[-half:] - u[:half]) / (v[-half:] - v[:half]))
        c = np.median(u - m * v)
        good = np.abs(u - m * v - c) < 1.5
        if good.sum() >= half:
            m, c = np.polyfit(v[good], u[good], 1)
        return float(m), float(c)

    def pick_pair(self, cands):
        """7: two strong lines, side by side, meeting at the horizon (vanishing point)."""
        strong = [c for c in cands if c['score'] >= self.strong and self.like_tape(c)]
        strong.sort(key=lambda c: self.line_x(c['line'], self.h - 1))
        pair = self.follow(strong) if self.prev is not None else None
        # lost (or few pictures and a quick turn: the lines have moved too far to know them again)
        if pair is None and (self.prev is None
                             or not 0.0 <= self.now - self.seen_at <= self.hold):
            pair = self.pick_around_car(strong)
        return pair

    def like_tape(self, c):
        """Does the line look like the tape seen so far in this run? Where the tapes have ended,
        the tile grout is the best line of the picture, but it is much thinner and lighter."""
        return self.ref is None or (c['thick'] > self.like * self.ref[0]
                                    and c['dark'] > self.like * self.ref[1])

    def follow(self, strong):
        """Tracking: the lane of the last picture again."""
        best, best_cost = None, None
        for i in range(len(strong) - 1):                    # neighbours only: no other strong
            a, b = strong[i]['line'], strong[i + 1]['line']                  # line in between
            if not self.is_lane(a, b):
                continue
            # tracking: each line must continue last frame's line of the SAME side (or that
            # side was hidden); a pair that would jump lanes is refused
            cost = 2.0 - strong[i]['score'] - strong[i + 1]['score']
            ok, matched = True, 0
            for x, px in ((a, self.prev[0]), (b, self.prev[1])):
                if px is None:
                    cost += 0.2
                elif self.line_dist(x, px) < self.track_tol:
                    cost += self.line_dist(x, px)
                    matched += 1
                else:
                    ok = False
            if ok and matched and (best_cost is None or cost < best_cost):
                best, best_cost, used = (a, b), cost, (strong[i], strong[i + 1])
        if best is not None:
            self.learn(used)
            return best
        if strong:
            # only one line visible: keep the strong line that continues one of last frame's
            known = [p for p in self.prev if p is not None]
            c = min(strong, key=lambda c: min(self.line_dist(c['line'], p) for p in known))
            if min(self.line_dist(c['line'], p) for p in known) < self.track_tol:
                self.learn([c])
                return (c['line'], None)       # which side it is, is decided in measure()
        return None

    def is_lane(self, a, b):
        """Could these two lines be the left and right tape of one lane? They must be parallel
        on the floor and one lane width apart (not a tape and the grout beside it)."""
        if abs(a[0] - b[0]) < 1e-4:
            return False
        v = (b[1] - a[1]) / (a[0] - b[0])                   # row where the two lines meet
        if abs(v - self.vh) > self.vp_tol * self.h:
            return False
        fa, fb = self.ground_line(a), self.ground_line(b)
        width = (fa[1] - fb[1]) / math.sqrt(1 + ((fa[0] + fb[0]) / 2.0) ** 2)
        expected = self.lane_width()
        return abs(width - expected) < self.width_tol * expected

    def pick_around_car(self, strong):
        """No history (start of a run, or the lane was lost). The car stands in its lane, so on
        the floor its left tape is the first line left of the rear axle and its right tape the
        first one to the right. When the car stands crooked only one of them is in the picture:
        that one is enough. (Task 2 has three tapes and a crooked car sees the lane next to it
        better than its own, so the best looking pair is not always the right one.)"""
        width = self.lane_width()
        left = right = None                                 # (distance, candidate)
        for c in strong:
            a, b = self.ground_line(c['line'])
            d = b / math.sqrt(1 + a * a)                    # + = passes left of the rear axle
            if abs(math.atan(a)) > self.max_heading or abs(d) > width:
                continue
            if d > 0 and (left is None or d < left[0]):
                left = (d, c)
            if d <= 0 and (right is None or d > right[0]):
                right = (d, c)
        if left is not None and right is not None:
            if self.is_lane(left[1]['line'], right[1]['line']):
                self.learn((left[1], right[1]))
                return left[1]['line'], right[1]['line']
            # one of them is not a tape: keep the better looking one
            if left[1]['score'] < right[1]['score']:
                left = None
        found = left or right
        if found is None:
            return None
        self.learn([found[1]])
        return found[1]['line'], None

    def tape_end(self, pair, mask, glare):
        """How far the tapes go on: (distance ahead of the rear axle along the lane [m], True if
        the tape really ends there, False if it goes on past what the camera sees). None = not
        known. The finish line is where the tapes end; the wheels can slip, the tapes cannot."""
        best = None
        for line in pair:
            if line is None:
                continue
            rows, us, dark = self.along_line(line, mask, self.r0)
            if len(rows) < 0.2 * self.h:
                continue
            unknown = np.any([glare[rows, us + k] > 0 for k in (-2, 0, 2)], axis=0) & ~dark
            # far to near: the first place where the tape is there for a few rows in a row
            n = self.end_rows
            run = np.convolve(dark, np.ones(n, int), 'valid')
            first = np.flatnonzero(run == n)
            if len(first) == 0:
                continue
            i = first[0]
            along = self.ahead(line, us[i], rows[i])
            if along is None:
                continue
            ends = (~dark[:i] & ~unknown[:i]).sum() >= n     # clean floor behind it
            if best is None or along > best[0]:
                best = (along, bool(ends))
        return best

    def along_line(self, line, mask, top):
        """The picture points of a line from row `top` down (far to near): rows, columns, True
        where the mask is dark."""
        rows = np.arange(top, self.h)
        us = np.round(self.line_x(line, rows)).astype(int)
        inside = (us >= 2) & (us < self.w - 2)
        rows, us = rows[inside], us[inside]
        return rows, us, np.any([mask[rows, us + k] > 0 for k in (-2, -1, 0, 1, 2)], axis=0)

    def ahead(self, line, u, v):
        """How far ahead of the rear axle, along the lane, a picture point of a line is [m]."""
        seen = self.ground(u, v)
        if seen is None:
            return None
        a, _ = self.ground_line(line)
        return (seen[0] + a * seen[1]) / math.sqrt(1 + a * a)

    def lane_free(self, pair, mask):
        """(How far ahead of the rear axle there is surely no obstacle in the lane, how far this
        picture could show that at best) [m], 0 = not known.
        An obstacle that fills most of the lane hides both tapes behind it, from
        `obstacle_hide_ratio` times its distance on. So where both are seen without a gap up to
        some distance, nothing stands in the lane nearer than that distance / ratio. Here the whole
        picture is used (`mask` reaches to its top): the lines are known, no far clutter can be
        taken for one."""
        reach, view = [], []
        for line in pair:
            if line is None or line not in self.rows:
                return 0.0, 0.0
            rows, us, dark = self.along_line(line, mask, 0)
            seen = np.flatnonzero(dark)
            if len(seen) == 0 or len(rows) <= self.end_rows:    # hardly any of it in the picture
                return 0.0, 0.0
            # near to far: up to the first place where it is missing for a few rows
            gaps = np.flatnonzero(-np.diff(seen[::-1]) > self.end_rows)
            i = seen[::-1][gaps[0] if len(gaps) else -1]
            reach.append(self.ahead(line, us[i], rows[i]) or 0.0)
            view.append(self.ahead(line, us[self.end_rows], rows[self.end_rows]) or 0.0)
        return tuple(max(0.0, self.cam_x + (min(far) - self.cam_x) / self.hide_ratio)
                     for far in (reach, view))

    def learn(self, cands):
        for c in cands:
            if self.ref is None:
                self.ref = (c['thick'], c['dark'])
            else:
                self.ref = (0.95 * self.ref[0] + 0.05 * c['thick'],
                            0.95 * self.ref[1] + 0.05 * c['dark'])

    def line_dist(self, a, b):
        """How far apart two image lines are (top and bottom of the used area, / width)."""
        rows = (self.r0, self.h - 1)
        return sum(abs(self.line_x(a, y) - self.line_x(b, y)) for y in rows) / self.w

    def ground_line(self, line):
        """Fit y = a x + b on the floor to points of an image line."""
        pts = []
        for v in np.linspace(max(self.r0, 0), self.h - 1, 12):
            g = self.ground(self.line_x(line, v), v)
            if g is not None:
                pts.append(g)
        pts = np.array(pts)
        return np.polyfit(pts[:, 0], pts[:, 1], 1)

    def measure(self, pair):
        """8: offset and heading of the lane centre."""
        if pair is None:
            return None
        left, right = pair
        old = self.lane_from(*self.used) if self.used else None
        self.see_horizon([line for line in (left, right) if line in self.rows])
        self.change = 0.0, 0.0
        if old:
            new = self.lane_from(*self.used)
            self.change = new[0] - old[0], new[1] - old[1]
            self.out = self.out[0] + self.change[0], self.out[1] + self.change[1]
        if right is None:
            # one line: it is the left line if it passes left of the car, else the right one
            # (so a lane change is followed: the centre tape changes from left to right line)
            fit = self.ground_line(left)
            if fit[1] < 0:                         # passes right of the rear axle
                left, right = None, left
        exact = [line for line in (left, right) if line in self.rows]
        self.used = tuple(line if line in exact or not exact else None
                          for line in (left, right))           # a badly seen tape does not count
        off, head, width = self.lane_from(*self.used)
        if width is not None:
            self.width = width if self.width is None else 0.9 * self.width + 0.1 * width
        self.prev = (left, right)
        self.seen_at = self.now         # one line is enough to go on tracking
        if self.out is None or abs(off - self.out[0]) > 0.25 * self.lane_width():
            self.out = (off, head)              # first frame, or the lane changed: no smoothing
        else:
            k = self.smooth
            self.out = (k * self.out[0] + (1 - k) * off, k * self.out[1] + (1 - k) * head)
        return self.out

    def lane_from(self, left, right):
        """Offset and heading of the lane centre, and the lane width if both tapes are seen."""
        fl, fr = (None if line is None else self.ground_line(line) for line in (left, right))
        a, b = self.centre(fl, fr)
        width = None if fl is None or fr is None else (fl[1] - fr[1]) / math.sqrt(1 + a * a)
        return a * self.lookahead + b, math.atan(a), width

    def centre(self, left, right):
        """Lane centre line y = a x + b on the floor. A hidden tape is drawn from the width."""
        if left is not None and right is not None:
            return (left[0] + right[0]) / 2.0, (left[1] + right[1]) / 2.0
        a, b = left if left is not None else right
        half = self.lane_width() / 2.0 * math.sqrt(1 + a * a)
        return a, b - half if left is not None else b + half

    def lane_width(self):
        """Measured lane width, or the nominal one until both tapes have been seen."""
        return self.width or self.nominal_width

    def draw(self, debug, result=None):
        """Debug picture of what the computer sees (shown on the left of the Gazebo window):
        red tint = dark-line pixels (black-hat + Otsu), cyan = glare that is ignored,
        yellow = line candidates that look like tape (score = how tape-like, 0..1),
        grey = weak candidates (grout, dirt), green / red = the chosen left / right line."""
        g, mask, glare, cands, pair = debug
        vis = cv2.cvtColor(g, cv2.COLOR_GRAY2BGR)
        vis[mask > 0] = (0.5 * vis[mask > 0] + (0, 0, 120)).astype(np.uint8)
        vis[glare > 0] = (255, 200, 0)
        cv2.line(vis, (0, self.r0), (self.w - 1, self.r0), (90, 90, 90), 1)    # top of the ROI
        for c in cands:
            col = (0, 255, 255) if c['score'] >= self.strong else (128, 128, 128)
            self.draw_line(vis, c['line'], col, 1)
            u = int(self.line_x(c['line'], self.h - 8))
            cv2.putText(vis, f"{c['score']:.2f}", (max(0, min(self.w - 30, u)), self.h - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.3, col, 1)
        if pair is not None:
            for ln, col in zip(pair, ((0, 255, 0), (0, 0, 255))):
                if ln is not None:
                    self.draw_line(vis, ln, col, 2)
        vis = cv2.resize(vis, (2 * self.w, 2 * self.h), interpolation=cv2.INTER_NEAREST)
        font, y = cv2.FONT_HERSHEY_SIMPLEX, 16
        for text, col in (('dark pixels', (60, 60, 230)), ('glare (ignored)', (255, 200, 0)),
                          ('tape-like line', (0, 255, 255)), ('weak line', (160, 160, 160)),
                          ('lane: left', (0, 255, 0)), ('lane: right', (0, 0, 255))):
            cv2.putText(vis, text, (8, y), font, 0.45, (0, 0, 0), 3)
            cv2.putText(vis, text, (8, y), font, 0.45, col, 1)
            y += 17
        if result is not None:
            text = (f'offset {100 * result[0]:+.1f} cm  heading {math.degrees(result[1]):+.1f} deg'
                    f'  width {100 * self.lane_width():.1f} cm')
        else:
            text = 'no lane'
        cv2.putText(vis, text, (8, 2 * self.h - 8), font, 0.5, (0, 0, 0), 3)
        cv2.putText(vis, text, (8, 2 * self.h - 8), font, 0.5, (255, 255, 255), 1)
        return vis

    def draw_line(self, vis, line, col, th):
        p1 = (int(self.line_x(line, self.r0)), self.r0)
        p2 = (int(self.line_x(line, self.h - 1)), self.h - 1)
        cv2.line(vis, p1, p2, col, th)


# ====================================================================== ROS 2 node
def main():
    import rclpy
    from rclpy.node import Node
    from rcl_interfaces.msg import ParameterDescriptor
    from sensor_msgs.msg import Image
    from std_msgs.msg import Bool, Float64, Int32
    from geometry_msgs.msg import Vector3, Vector3Stamped
    from nav_msgs.msg import Odometry

    NAMES = ['wheelbase', 'front_overhang', 'camera_ahead_of_bumper', 'camera_height',
             'camera_pitch_deg', 'camera_hfov_deg', 'camera_k1', 'camera_k2', 'camera_k3',
             'camera_p1', 'camera_p2', 'lane_lookahead', 'lane_downscale', 'lane_roi_top_frac',
             'lane_floor_top_frac',
             'lane_blackhat_kernel_frac', 'lane_glare_level', 'lane_min_segment_frac',
             'lane_max_gap_frac', 'lane_strong_ratio', 'lane_like_tape_ratio',
             'lane_weight_thickness', 'lane_weight_darkness', 'lane_weight_length',
             'lane_vp_tolerance_frac',
             'lane_hold_time', 'lane_track_tolerance', 'lane_smoothing',
             'lane_nominal_width', 'lane_width_tolerance', 'lane_start_max_heading_deg',
             'lane_tilt_error_deg', 'lane_roll_error_deg', 'lane_horizon_error_deg',
             'lane_horizon_drift_deg', 'lane_line_error_px', 'lane_max_tilt_deg', 'lane_end_rows',
             'lane_min_rows_frac', 'lane_late_error', 'lane_turn_error_deg',
             'lane_turn_drift_deg', 'lane_lost_error_deg',
             'lane_new_view_deg', 'lane_late_jitter', 'lane_calibrated_error_deg',
             'lane_calibrated_lost_error_deg', 'obstacle_hide_ratio']
    FAULTS = ('camera_tilt', 'camera_yaw', 'camera_roll', 'camera_delay')

    class LaneDetector(Node):
        def __init__(self):
            super().__init__('lane_detector')
            self.params = p = {n: float(self.param(n)) for n in NAMES}
            self.file = os.path.expanduser(str(self.param('camera_calibration_file')))
            self.frames = int(self.param('camera_calibration_frames'))
            self.calibration = None
            if self.file and os.path.exists(self.file):
                try:
                    with open(self.file) as f:
                        self.calibration = json.load(f)
                    self.get_logger().info(f'Camera calibration read from {self.file}')
                except ValueError:
                    self.get_logger().error(f'{self.file} is broken: calibrate the camera again')
            self.collected = None       # (left, right) line of each picture while calibrating
            self.fault = dict.fromkeys(FAULTS, 0.0)
            self.size = int(self.param('camera_image_width')), int(
                self.param('camera_image_height'))
            self.waiting, self.ready_at = None, 0.0     # picture the slow computer works on
            self.vision = LaneVision(p, calibration=self.calibration)
            self.off_pub = self.create_publisher(Float64, '/lane/offset', 10)
            self.head_pub = self.create_publisher(Float64, '/lane/heading', 10)
            self.valid_pub = self.create_publisher(Bool, '/lane/valid', 10)
            self.width_pub = self.create_publisher(Float64, '/lane/width', 10)
            self.meas_pub = self.create_publisher(Vector3Stamped, '/lane/measurement', 10)
            self.end_pub = self.create_publisher(Vector3Stamped, '/lane/tape_end', 10)
            self.free_pub = self.create_publisher(Vector3Stamped, '/lane/free', 10)
            self.tilt_pub = self.create_publisher(Float64, '/compensation/camera_tilt', 10)
            self.roll_pub = self.create_publisher(Float64, '/compensation/camera_roll', 10)
            self.mount_pub = self.create_publisher(Vector3, '/lane/camera_mount', 10)
            self.dbg_pub = self.create_publisher(Image, '/lane/debug_image', 2)
            self.create_subscription(Image, '/camera/image_raw', self.on_image, 2)
            self.turns = deque(maxlen=int(self.param('camera_gyro_history')))
            self.create_subscription(Odometry, '/odom/filtered', self.on_odom, 10)
            # a new run (start button): forget the tracked lines and the learned width
            self.create_subscription(Int32, '/task/start', self.reset, 10)
            self.cal_pub = self.create_publisher(Vector3, '/camera/calibration', 10)
            self.create_subscription(Bool, '/camera/calibrate', self.on_calibrate, 10)
            for name in FAULTS:         # simulated faults, simulation only
                self.create_subscription(Float64, f'/disturbance/{name}',
                                         lambda m, n=name: self.on_fault(n, m.data), 10)
            self.get_logger().info('Lane detector ready (relative features, no track sizes)')

        def param(self, name):
            """Read a parameter that must come from config/parameters.yaml."""
            self.declare_parameter(name, descriptor=ParameterDescriptor(dynamic_typing=True))
            value = self.get_parameter(name).value
            if value is None:
                raise RuntimeError(f"Parameter '{name}' is missing: set it in "
                                   "config/parameters.yaml")
            return value

        def reset(self, _msg=None):
            self.vision = LaneVision(self.params, self.vision.mount_error, self.calibration)

        def on_fault(self, name, value):
            self.fault[name] = value
            self.vision.set_mount_error(tuple(self.fault[n] for n in FAULTS[:3]))

        def on_calibrate(self, msg):
            """true: measure the camera now (the car stands straight in the middle of the lane),
            false: forget the calibration."""
            self.calibration = None
            self.reset()
            self.collected = [] if msg.data else None
            if not msg.data:
                self.store()

        def calibrate(self, result):
            v = self.vision
            if result is not None:
                self.collected.append([v.unit_line(line) if line in v.rows else None
                                       for line in v.prev])
            if len(self.collected) < self.frames:
                return
            lines = []
            for side in zip(*self.collected):       # all left lines, all right lines
                seen = [line for line in side if line is not None]
                lines.append([median(line[i] for line in seen) for i in range(2)]
                             if len(seen) > self.frames / 2 else None)
            self.collected = None
            if lines == [None, None]:
                self.get_logger().warn('Camera calibration failed: no tape is seen clearly')
                return
            self.calibration = lines
            self.reset()
            self.store()

        def store(self):
            v = self.vision
            v.setup(self.size[0] // v.scale, self.size[1] // v.scale)
            tilt = v.pitch - v.design_pitch if self.calibration else 0.0
            self.cal_pub.publish(Vector3(x=tilt, y=v.yaw, z=v.side))
            self.get_logger().info(
                f'Camera calibration: tilt error {math.degrees(tilt):+.2f} deg, turned left '
                f'{math.degrees(v.yaw):+.2f} deg, side error {100 * v.side:+.1f} cm')
            if self.file:
                os.makedirs(os.path.dirname(self.file) or '.', exist_ok=True)
                with open(self.file + '.new', 'w') as f:    # a power cut must not empty it
                    json.dump(self.calibration, f)
                    f.flush()
                    os.fsync(f.fileno())
                os.replace(self.file + '.new', self.file)

        def on_image(self, msg):
            """Normally every picture is used at once. Simulated slow computer: see the top."""
            delay = self.fault['camera_delay']
            if delay <= 0.0:
                self.waiting = None
                self.callback(msg)
                return
            now = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
            if self.waiting is not None and now >= self.ready_at:
                self.waiting.header.stamp = msg.header.stamp
                self.callback(self.waiting)
                self.waiting = None
            if self.waiting is None or now < self.ready_at - delay:      # (simulation reset)
                self.waiting, self.ready_at = msg, now + delay

        def on_odom(self, m):
            q = m.pose.pose.orientation
            self.turns.append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec,
                               2.0 * math.atan2(q.z, q.w)))

        def gyro_at(self, t):
            """Direction of the car at the time t, and how much it turned just before."""
            if not self.turns:
                return 0.0, 0.0
            before, now = (min(self.turns, key=lambda k: abs(k[0] - a))[1]
                           for a in (t - self.params['lane_late_error'], t))
            return now, math.atan2(math.sin(now - before), math.cos(now - before))

        def callback(self, msg):
            if msg.encoding not in ('rgb8', 'bgr8'):
                return
            img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
            self.size = msg.width, msg.height
            grey = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY if msg.encoding == 'rgb8'
                                else cv2.COLOR_BGR2GRAY)
            now = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
            result, debug = self.vision.process(grey, now, self.gyro_at(now))
            if self.collected is not None:
                self.calibrate(result)
            self.valid_pub.publish(Bool(data=result is not None))
            if result is not None:
                tilt, roll = self.vision.pitch - self.vision.design_pitch, self.vision.roll
                self.tilt_pub.publish(Float64(data=tilt))
                self.roll_pub.publish(Float64(data=roll))
                offset, heading = self.vision.change
                self.mount_pub.publish(Vector3(x=offset, y=heading))
                self.off_pub.publish(Float64(data=float(result[0])))
                self.head_pub.publish(Float64(data=float(result[1])))
                self.width_pub.publish(Float64(data=float(self.vision.lane_width())))
                m = Vector3Stamped(header=msg.header)
                m.vector.x, m.vector.y = float(result[0]), float(result[1])
                m.vector.z = float(self.vision.lane_width())
                self.meas_pub.publish(m)
            if self.vision.end is not None:
                m = Vector3Stamped(header=msg.header)
                m.vector.x, m.vector.y = float(self.vision.end[0]), float(self.vision.end[1])
                m.vector.z = float(result[0])
                self.end_pub.publish(m)
            if result is not None:
                m = Vector3Stamped(header=msg.header)
                m.vector.x, m.vector.y = map(float, self.vision.free)
                self.free_pub.publish(m)
            if self.dbg_pub.get_subscription_count() > 0:
                vis = cv2.cvtColor(self.vision.draw(debug, result), cv2.COLOR_BGR2RGB)
                out = Image(header=msg.header, height=vis.shape[0], width=vis.shape[1],
                            encoding='rgb8', step=vis.shape[1] * 3, data=vis.tobytes())
                self.dbg_pub.publish(out)

    rclpy.init()
    node = LaneDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
