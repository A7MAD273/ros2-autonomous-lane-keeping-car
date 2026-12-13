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
      length     fraction of the image rows where the line is really present;
      score      weighted geometric mean of the three, so a line has to be good in all of
                 them (a short thick patch or a long thin grout line both lose).
 7. Pair: two strong candidates, side by side, whose intersection is on the horizon
    (vanishing point; the lane looks like a triangle / trapezoid). If several pairs fit
    (Task 2 has three tapes), keep the pair whose lines continue last frame's left and right
    lines (tracking); with no history, the pair around the car. A pair that would jump to
    the next lane is refused while tracking.
    One line hidden (curve, glare, lane change): keep the line that continues last frame's
    line. Track lost: restart from one line only if it looks like the tape learned so far
    (thickness and darkness vs. the running average of the tracked tape).
 8. Both lines are projected onto the floor with the camera height, tilt and field of view;
    the lane centre gives the offset and heading. The lane width is measured here (not
    configured) and only used when one line is hidden. A single line is the left or right
    line depending on which side of the rear axle it passes, so a lane change is followed.

Outputs
  /lane/offset   std_msgs/Float64  lane centre at `lane_lookahead` ahead of the rear axle [m],
                                   + = centre is to the left
  /lane/heading  std_msgs/Float64  lane direction relative to the car [rad], + = to the left
  /lane/valid    std_msgs/Bool
  /lane/width    std_msgs/Float64  lane width measured by the camera [m]
  /lane/measurement  geometry_msgs/Vector3Stamped  the same in one message with the time the
                                   image was taken: x = offset, y = heading, z = width
                                   (the driver matches it with where the car was at that time)
  /lane/debug_image  sensor_msgs/Image (only drawn when someone subscribes)
"""
import math

import cv2
import numpy as np


class LaneVision:
    """All the image processing, without ROS (so it can be tested on saved images)."""

    def __init__(self, p):
        # Camera mounting and optics (the same numbers build the camera in the model)
        self.cam_x = p['wheelbase'] + p['front_overhang'] + p['camera_ahead_of_bumper']
        self.cam_h = p['camera_height']
        self.pitch = math.radians(p['camera_pitch_deg'])
        self.hfov = math.radians(p['camera_hfov_deg'])
        self.dist = np.array([p['camera_k1'], p['camera_k2'], p['camera_p1'],
                              p['camera_p2'], p['camera_k3']])
        self.lookahead = p['lane_lookahead']
        # Image-processing settings: fractions of the image or ratios, no metres
        self.scale = int(p['lane_downscale'])
        self.roi_top = p['lane_roi_top_frac']
        self.kernel_frac = p['lane_blackhat_kernel_frac']
        self.glare_level = p['lane_glare_level']
        self.min_seg = p['lane_min_segment_frac']
        self.max_gap = p['lane_max_gap_frac']
        self.strong = p['lane_strong_ratio']
        self.w_thick = p['lane_weight_thickness']
        self.w_dark = p['lane_weight_darkness']
        self.w_len = p['lane_weight_length']
        self.vp_tol = p['lane_vp_tolerance_frac']
        self.hold = int(p['lane_hold_frames'])
        self.track_tol = p['lane_track_tolerance']
        self.smooth = p['lane_smoothing']
        self.ready = False
        self.prev = None          # (left, right) lines of the last good frame, image coords
        self.missed = 0
        self.width = None         # measured lane width on the floor [m]
        self.out = None           # smoothed (offset, heading)
        self.ref = None           # learned look of the tape: (thickness, darkness), averaged

    # ------------------------------------------------------------------ set-up
    def setup(self, w, h):
        f = (w / 2.0) / math.tan(self.hfov / 2.0)
        self.K = np.array([[f, 0, w / 2.0], [0, f, h / 2.0], [0, 0, 1.0]])
        self.f, self.cx, self.cy = f, w / 2.0, h / 2.0
        self.map1, self.map2 = cv2.initUndistortRectifyMap(
            self.K, self.dist, None, self.K, (w, h), cv2.CV_16SC2)
        self.vh = self.cy - f * math.tan(self.pitch)      # horizon row (above the image)
        self.r0 = int(self.roi_top * h)                   # first row used
        k = max(3, int(self.kernel_frac * w) | 1)
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
        self.w, self.h = w, h
        self.ready = True

    def ground(self, u, v):
        """Floor point (x forward from the rear axle, y left) seen at undistorted pixel u, v."""
        xn, yn = (u - self.cx) / self.f, (v - self.cy) / self.f
        c, s = math.cos(self.pitch), math.sin(self.pitch)
        rx, ry, rz = c - s * yn, -xn, -s - c * yn          # ray, camera pitched down
        if rz >= -1e-6:
            return None
        t = self.cam_h / -rz
        return self.cam_x + t * rx, t * ry

    # ------------------------------------------------------------------ per frame
    def process(self, grey):
        h0, w0 = grey.shape
        small = cv2.resize(grey, (w0 // self.scale, h0 // self.scale),
                           interpolation=cv2.INTER_AREA)
        if not self.ready:
            self.setup(small.shape[1], small.shape[0])
        g = cv2.remap(small, self.map1, self.map2, cv2.INTER_LINEAR)
        # median filter: removes the granite grains (small dots), keeps lines with sharp edges
        g = cv2.medianBlur(g, 5)

        # 2. glare (saturated) pixels and the margin around them are 'unknown'
        glare = cv2.dilate((g >= self.glare_level).astype(np.uint8), np.ones((5, 5), np.uint8))
        # 3. how much darker than the surrounding floor (black-hat), then Otsu threshold
        bh = cv2.morphologyEx(g, cv2.MORPH_BLACKHAT, self.kernel)
        bh[glare > 0] = 0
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
        debug = (g, mask, glare, cands, pair)
        return result, debug

    def line_x(self, line, v):
        m, c = line
        return m * v + c

    def candidates(self, segs, mask, bh):
        """5 + 6: join segments into lines and score them."""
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
            f = self.features(line, mask, bh)
            if f is not None:
                cands.append(dict(line=line, **f))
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

    def gap(self, a, b, rows=None):
        """Smallest and largest clear distance between two candidates (pixels) on the given
        rows; negative = they touch."""
        g = []
        for v in rows if rows is not None else (self.r0, (self.r0 + self.h) // 2, self.h - 1):
            d = abs(self.line_x(a['line'], v) - self.line_x(b['line'], v))
            g.append(d - self.half_width(a, v) - self.half_width(b, v))
        return min(g), max(g)

    def overlap(self, a, b):
        """Same dark band: they touch on every row where both are seen."""
        lo, hi = max(a['vmin'], b['vmin']), min(a['vmax'], b['vmax'])
        if hi - lo < 4:
            return False
        return self.gap(a, b, np.linspace(lo, hi, 4))[1] < 0

    def features(self, line, mask, bh):
        rows = np.arange(self.r0, self.h, 2)
        widths, darks, present, vs = [], [], 0, []
        inside = 0
        for v in rows:
            u = int(round(self.line_x(line, v)))
            if not 0 <= u < self.w:
                continue
            inside += 1
            row = mask[v]
            if not row[u]:
                # allow one pixel of fit error
                if u + 1 < self.w and row[u + 1]:
                    u += 1
                elif u > 0 and row[u - 1]:
                    u -= 1
                else:
                    continue
            a = u
            while a > 0 and row[a - 1]:
                a -= 1
            b = u
            while b < self.w - 1 and row[b + 1]:
                b += 1
            present += 1
            vs.append(v)
            widths.append((b - a + 1) / (v - self.vh))    # perspective-free thickness
            darks.append(float(bh[v, a:b + 1].mean()))
        if inside < 5 or present < 3:
            return None
        return dict(thick=float(np.median(widths)), dark=float(np.median(darks)),
                    length=present / float(len(rows)), vmin=min(vs), vmax=max(vs))

    def pick_pair(self, cands):
        """7: two strong lines, side by side, meeting at the horizon (vanishing point)."""
        strong = [c for c in cands if c['score'] >= self.strong]
        strong.sort(key=lambda c: self.line_x(c['line'], self.h - 1))
        best, best_cost = None, None
        for i in range(len(strong)):
            for j in range(i + 1, len(strong)):
                a, b = strong[i]['line'], strong[j]['line']
                if abs(a[0] - b[0]) < 1e-4:
                    continue
                v = (b[1] - a[1]) / (a[0] - b[0])          # rows where the two lines meet
                if abs(v - self.vh) > self.vp_tol * self.h:
                    continue
                if j != i + 1:                              # another strong line between them
                    continue
                gmin, _ = self.gap(strong[i], strong[j])
                if gmin < 2 * (self.half_width(strong[i], self.h - 1)
                               + self.half_width(strong[j], self.h - 1)):
                    continue                                # too close: tape + its grout
                cost = 2.0 - strong[i]['score'] - strong[j]['score']
                if self.prev is not None and self.missed <= self.hold:
                    # tracking: each line must continue last frame's line of the SAME side
                    # (or that side was hidden); a pair that would jump lanes is refused
                    ok, matched = True, 0
                    for x, px in ((a, self.prev[0]), (b, self.prev[1])):
                        if px is None:
                            cost += 0.2
                        elif self.line_dist(x, px) < self.track_tol:
                            cost += self.line_dist(x, px)
                            matched += 1
                        else:
                            ok = False
                    if not ok or matched == 0:
                        continue
                else:
                    mid = (self.line_x(a, self.h - 1) + self.line_x(b, self.h - 1)) / 2
                    cost += abs(mid - self.cx) / self.w
                if best_cost is None or cost < best_cost:
                    best, best_cost, used = (a, b), cost, (strong[i], strong[j])
        if best is not None:
            self.learn(used)
            return best
        if not strong:
            return None
        if self.prev is not None and self.missed < self.hold:
            # only one line visible: keep the strong line that continues one of last frame's
            known = [p for p in self.prev if p is not None]
            c = min(strong, key=lambda c: min(self.line_dist(c['line'], p) for p in known))
            if min(self.line_dist(c['line'], p) for p in known) < self.track_tol:
                self.learn([c])
                return (c['line'], None)       # which side it is, is decided in measure()
        elif self.ref is not None:
            # lost: restart from one line, but only if it looks like the tape seen before
            # (thickness and darkness compared with what was learned, not with a fixed number)
            ok = [c for c in strong if c['thick'] >= 0.6 * self.ref[0]
                  and c['dark'] >= 0.6 * self.ref[1]]
            if ok:
                c = max(ok, key=lambda c: c['score'])
                return (c['line'], None)
        return None

    def learn(self, cands):
        for c in cands:
            if self.ref is None:
                self.ref = (c['thick'], c['dark'])
            else:
                self.ref = (0.95 * self.ref[0] + 0.05 * c['thick'],
                            0.95 * self.ref[1] + 0.05 * c['dark'])

    def line_dist(self, a, b):
        """How far apart two image lines are (top and bottom of the used area, / width)."""
        return sum(abs(self.line_x(a, y) - self.line_x(b, y)) for y in (self.r0, self.h - 1)) / self.w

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
            self.missed += 1
            return None
        left, right = pair
        if right is None:
            # one line: it is the left line if it passes left of the car, else the right one
            # (so a lane change is followed: the centre tape changes from left to right line)
            fit = self.ground_line(left)
            if fit[1] < 0:                         # passes right of the rear axle
                left, right = None, left
        fl = self.ground_line(left) if left is not None else None
        fr = self.ground_line(right) if right is not None else None
        if fl is not None and fr is not None:
            a = (fl[0] + fr[0]) / 2.0
            b = (fl[1] + fr[1]) / 2.0
            width = (fl[1] - fr[1]) / math.sqrt(1 + a * a)
            self.width = width if self.width is None else 0.9 * self.width + 0.1 * width
            self.prev = (left, right)
            self.missed = 0
        elif self.width is not None:
            a, b0 = fl if fl is not None else fr
            sign = -1.0 if fl is not None else 1.0
            b = b0 + sign * self.width / 2.0 * math.sqrt(1 + a * a)
            self.prev = (left, right)
            self.missed = 0     # still tracking: the hidden line is drawn from the width
        else:
            self.missed += 1
            return None
        off, head = a * self.lookahead + b, math.atan(a)
        if self.out is None or abs(off - self.out[0]) > 0.25 * self.width:
            self.out = (off, head)              # first frame, or the lane changed: no smoothing
        else:
            k = self.smooth
            self.out = (k * self.out[0] + (1 - k) * off, k * self.out[1] + (1 - k) * head)
        return self.out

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
                    f'  width {100 * self.width:.1f} cm')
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
    from geometry_msgs.msg import Vector3Stamped

    NAMES = ['wheelbase', 'front_overhang', 'camera_ahead_of_bumper', 'camera_height',
             'camera_pitch_deg', 'camera_hfov_deg', 'camera_k1', 'camera_k2', 'camera_k3',
             'camera_p1', 'camera_p2', 'lane_lookahead', 'lane_downscale', 'lane_roi_top_frac',
             'lane_blackhat_kernel_frac', 'lane_glare_level', 'lane_min_segment_frac',
             'lane_max_gap_frac', 'lane_strong_ratio', 'lane_weight_thickness',
             'lane_weight_darkness', 'lane_weight_length', 'lane_vp_tolerance_frac',
             'lane_hold_frames', 'lane_track_tolerance', 'lane_smoothing']

    class LaneDetector(Node):
        def __init__(self):
            super().__init__('lane_detector')
            p = {}
            for n in NAMES:
                self.declare_parameter(n, descriptor=ParameterDescriptor(dynamic_typing=True))
                v = self.get_parameter(n).value
                if v is None:
                    raise RuntimeError(f"Parameter '{n}' is missing: set it in "
                                       "config/parameters.yaml")
                p[n] = float(v)
            self.params = p
            self.vision = LaneVision(p)
            self.off_pub = self.create_publisher(Float64, '/lane/offset', 10)
            self.head_pub = self.create_publisher(Float64, '/lane/heading', 10)
            self.valid_pub = self.create_publisher(Bool, '/lane/valid', 10)
            self.width_pub = self.create_publisher(Float64, '/lane/width', 10)
            self.meas_pub = self.create_publisher(Vector3Stamped, '/lane/measurement', 10)
            self.dbg_pub = self.create_publisher(Image, '/lane/debug_image', 2)
            self.create_subscription(Image, '/camera/image_raw', self.callback, 2)
            # a new run (start button): forget the tracked lines and the learned width
            self.create_subscription(Int32, '/task/start', self.reset, 10)
            self.get_logger().info('Lane detector ready (relative features, no track sizes)')

        def reset(self, _msg):
            self.vision = LaneVision(self.params)

        def callback(self, msg):
            if msg.encoding not in ('rgb8', 'bgr8'):
                return
            img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
            grey = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY if msg.encoding == 'rgb8'
                                else cv2.COLOR_BGR2GRAY)
            result, debug = self.vision.process(grey)
            self.valid_pub.publish(Bool(data=result is not None))
            if result is not None:
                self.off_pub.publish(Float64(data=float(result[0])))
                self.head_pub.publish(Float64(data=float(result[1])))
                self.width_pub.publish(Float64(data=float(self.vision.width)))
                m = Vector3Stamped(header=msg.header)
                m.vector.x, m.vector.y = float(result[0]), float(result[1])
                m.vector.z = float(self.vision.width)
                self.meas_pub.publish(m)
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
