#!/usr/bin/env python3
"""Drive the tasks with chosen disturbances and measure what the car really did.

Start the simulation in one terminal (headless:=true is faster), then in another one:

    python3 tools/scenario_test.py --set single            a ready-made list (see SETS below)
    python3 tools/scenario_test.py "1:servo_offset=3" "2:servo_offset=3,camera_tilt=-2"
    python3 tools/scenario_test.py --set full --out results.csv --part 1/4
    python3 tools/scenario_test.py --random 40            made up: any disturbances, any size

A scenario is  <task>:<disturbance>=<size>,...   ("1:" = Task 1 with nothing switched on),
with another speed than in parameters.yaml:  <task>@<speed>:...   ("2@0.3:camera_yaw=5").
The switches of the "AMR tasks" window are used, over /disturbance/request and /task/request.

What is measured comes from Gazebo itself (/ground_truth/odom), never from the car's own nodes:
    finished   the car stopped by itself and is completely past the end of the tapes
    time       from the first movement until the front bumper is at the end of the tapes [s]
    stop       where the front bumper stopped [m] (the tapes end at 10 m)
    touches    how often a wheel touched a tape (course rule). In Task 2 the centre tape has to
               be crossed in a lane change, so there only the outer tapes count
    touch_at   where the rear axle was then (x) [m]
    box        smallest distance between the car and a box [cm], 0 = hit
    seen       Task 2: how far a box still was when the ultrasonic was sure of it [m], and
    turn       ... when the lane change started [m], the smaller value of the two boxes
    changes    Task 2: how many lane changes there were, one for each box is right
    error      largest distance of the rear axle from the lane centre, lane changes left out [cm]
    blind      longest time in which the lane detector finished no picture [s]. Normal: below 0.2.
               More: the computer is too slow for the simulation, a FAIL says nothing about the car
A run is OK if it finished without a touch, without a hit and without a needless lane change.
"""
import argparse
import csv
import itertools
import math
import os
import random
import sys
import threading
import time

import rclpy
import yaml
from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Float64, Float64MultiArray, Int32, String

HERE = os.path.dirname(os.path.abspath(__file__))
# a small and a big size of every disturbance (the units of the task window)
SMALL = {'servo_offset': 1.5, 'steering_ratio': -10.0, 'steering_play': 2.0, 'weak_servo': 25.0,
         'weak_battery': 20.0, 'wheel_mismatch': 2.0, 'vibration': 5.0, 'camera_tilt': -2.0,
         'camera_yaw': 3.0, 'camera_roll': 3.0, 'camera_delay': 100.0, 'ultrasonic_yaw': 3.0,
         'friction_patch': 0.3, 'crooked_start': 5.0}
BIG = {'servo_offset': 4.0, 'steering_ratio': -20.0, 'steering_play': 4.0, 'weak_servo': 50.0,
       'weak_battery': 40.0, 'wheel_mismatch': 5.0, 'vibration': 10.0, 'camera_tilt': -5.0,
       'camera_yaw': 5.0, 'camera_roll': 5.0, 'camera_delay': 200.0, 'ultrasonic_yaw': 6.0,
       'friction_patch': 0.15, 'crooked_start': 20.0}
SIGNED = ('servo_offset', 'steering_ratio', 'wheel_mismatch', 'camera_tilt', 'camera_yaw',
          'camera_roll', 'ultrasonic_yaw', 'crooked_start')
SPEEDS = (0.3, 0.6, 1.0, 1.5, 2.0, 2.5, 3.0)


def combinations(count, sizes):
    return [{k: sizes[k] for k in keys} for keys in itertools.combinations(SMALL, count)]


def flipped(sizes, names):
    return {k: -v if k in names else v for k, v in sizes.items()}


def scenario_set(name):
    """Ready-made lists of (speed or None, {disturbance: size})."""
    if name == 'none':
        return [(None, {})]
    if name == 'single':                    # one at a time: small and big, both directions
        return [(None, {k: sign * sizes[k]}) for sizes in (SMALL, BIG) for k in SMALL
                for sign in ((1, -1) if k in SIGNED else (1,))]
    if name == 'pairs':                     # two together: both small, both big
        return [(None, s) for s in combinations(2, SMALL) + combinations(2, BIG)]
    if name == 'triples':
        return [(None, s) for s in combinations(3, SMALL) + combinations(3, BIG)]
    if name == 'mixed':                     # one big, all the others small
        return [(None, dict(SMALL, **{k: BIG[k]})) for k in SMALL]
    if name == 'all':                       # all together, small / big, and with signs turned
        return [(None, flipped(sizes, names)) for sizes in (SMALL, BIG)
                for names in [()] + [(k,) for k in SIGNED] + [SIGNED]]
    if name == 'speeds':                    # every speed: nothing, all small, all big
        return [(v, sizes) for v in SPEEDS for sizes in ({}, SMALL, BIG)]
    if name == 'full':                      # (triples: very many, ask for them separately)
        return [s for n in ('none', 'single', 'pairs', 'mixed', 'all', 'speeds')
                for s in scenario_set(n)]
    raise SystemExit(f'unknown set {name}')


def random_scenarios(count, seed):
    """Any number of disturbances together, each with any size up to BIG and in any direction,
    at any speed."""
    dice, found = random.Random(seed), []
    for _ in range(count):
        sizes = {}
        for k in dice.sample(list(SMALL), dice.randint(1, len(SMALL))):
            if k == 'friction_patch':
                sizes[k] = round(dice.uniform(BIG[k], 2 * SMALL[k]), 2)
            else:
                sizes[k] = round(dice.uniform(-1 if k in SIGNED else 0, 1) * abs(BIG[k]), 1)
        found.append((round(dice.uniform(SPEEDS[0], SPEEDS[-1]), 1), sizes))
    return found


def parse(text):
    where, _, rest = text.partition(':')
    task, _, speed = where.partition('@')
    sizes = dict(item.split('=') for item in rest.split(',') if item)
    unknown = set(sizes) - set(SMALL)
    if task not in ('1', '2') or unknown:
        raise SystemExit(f"bad scenario '{text}' {unknown or ''}")
    return int(task), float(speed) if speed else None, {k: float(v) for k, v in sizes.items()}


# ---------------------------------------------------------------- geometry of the track
def corners(x, y, yaw, x0, x1, half):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * a - s * b, y + s * a + c * b)
            for a, b in ((x0, -half), (x1, -half), (x1, half), (x0, half))]


def gap(p, q):
    """Distance between two rectangles, 0 if they overlap."""
    def outside(a, b):              # largest distance of b in front of one side of a
        best = -math.inf
        for (x0, y0), (x1, y1) in zip(a, a[1:] + a[:1]):
            n = math.hypot(x1 - x0, y1 - y0)
            nx, ny = (y1 - y0) / n, -(x1 - x0) / n
            best = max(best, min((x - x0) * nx + (y - y0) * ny for x, y in b))
        return best

    def to_side(pt, a, b):
        dx, dy = b[0] - a[0], b[1] - a[1]
        t = ((pt[0] - a[0]) * dx + (pt[1] - a[1]) * dy) / (dx * dx + dy * dy)
        t = max(0.0, min(1.0, t))
        return math.hypot(pt[0] - a[0] - t * dx, pt[1] - a[1] - t * dy)
    if max(outside(p, q), outside(q, p)) <= 0.0:
        return 0.0
    return min(to_side(pt, a, b) for m, n in ((p, q), (q, p)) for pt in m
               for a, b in zip(n, n[1:] + n[:1]))


class Tester(Node):
    def __init__(self, params):
        super().__init__('scenario_test')
        self.p = params
        self.state, self.status, self.trace = '', '', []
        self.learned = {}
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_truth, 50)
        self.create_subscription(String, '/driver/state', self.on_state, 10)
        self.create_subscription(String, '/disturbance/status', self.on_status, 10)
        self.pictures = []              # when the lane detector finished a picture
        self.echoes = []                # car position when the ultrasonic was sure of a box
        for name in ('steering_offset', 'camera_tilt', 'camera_yaw', 'camera_roll'):
            self.create_subscription(Float64, f'/compensation/{name}',
                                     lambda m, n=name: self.learned.update({n: m.data}), 10)
        self.calibrated = False
        self.create_subscription(Vector3, '/camera/calibration', self.on_calibration, 10)
        self.create_subscription(Float64, '/obstacle/distance', self.on_obstacle, 10)
        self.create_subscription(Bool, '/lane/valid', self.on_picture, 10)
        self.ask = self.create_publisher(String, '/disturbance/request', 50)
        self.start = self.create_publisher(Int32, '/task/request', 10)
        self.speeds = self.create_publisher(Float64MultiArray, '/task/speed_request', 10)

    def on_truth(self, m):
        q, p = m.pose.pose.orientation, m.pose.pose.position
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.trace.append((t, p.x, p.y, yaw, m.twist.twist.linear.x, self.state))

    def on_calibration(self, _):
        self.calibrated = True

    def on_obstacle(self, m):
        if self.trace and math.isfinite(m.data):
            self.echoes.append(self.trace[-1][1:4])

    def on_picture(self, _):
        if self.trace:
            self.pictures.append(self.trace[-1][0])

    def on_state(self, m):
        self.state = m.data

    def on_status(self, m):
        self.status = m.data

    def switch(self, sizes):
        """Set the switches and wait until the task panel reports them."""
        want = ', '.join(f'{k}={sizes[k]:g}' if k in sizes else f'{k}=off' for k in SMALL)
        floor = lambda text: text.partition('friction_patch=')[2].partition(',')[0]  # noqa: E731
        new_floor = floor(self.status) not in ('', floor(want))
        for _ in range(20):
            if not all(pub.get_subscription_count() for pub in (self.ask, self.start, self.speeds)):
                time.sleep(0.7)         # the simulation is not connected yet
                continue
            if self.status == want:
                time.sleep(4.0 if new_floor else 0.0)    # Gazebo needs time for the new floor
                return
            for k in SMALL:
                if k in sizes:
                    self.ask.publish(String(data=f'{k} {sizes[k]:g}'))
                self.ask.publish(String(data=f'{k} {"on" if k in sizes else "off"}'))
            time.sleep(0.7)
        raise SystemExit(f'the task panel does not answer (is the simulation running?): '
                         f'want {want}, have {self.status}')

    def calibrate(self):
        """Press the Calibrate camera button and wait until the camera is measured."""
        self.calibrated = False
        self.ask.publish(String(data='calibrate'))
        for _ in range(300):
            time.sleep(0.1)
            if self.calibrated:
                time.sleep(2.0)         # the window is ready for the next button again
                return
        raise SystemExit('the camera was not calibrated')

    def run(self, task, sizes, speed=None, calibrate=False, limit=80.0):
        """One run. limit = longest time in simulation seconds."""
        self.switch(sizes)
        if calibrate:
            self.calibrate()
        speeds = [speed or self.p['task1_speed'], speed or self.p['task2_speed']]
        self.speeds.publish(Float64MultiArray(data=[float(v) for v in speeds]))
        time.sleep(0.1)
        self.state = ''
        self.start.publish(Int32(data=task))
        while self.state != 'WAIT':                      # the car is being put back
            time.sleep(0.02)
        self.trace.clear()
        self.pictures.clear()
        self.echoes.clear()
        while not self.trace:
            time.sleep(0.02)
        t0 = self.trace[0][0]
        while self.state != 'DONE' and self.trace[-1][0] - t0 < limit:
            time.sleep(0.05)
            if self.state == 'WAIT' and self.trace[-1][0] - t0 > 8.0:
                break                                    # it does not see the lane
        trace, end = list(self.trace), self.state
        self.start.publish(Int32(data=0))
        return self.judge(task, trace, end)

    def judge(self, task, trace, end):
        p = self.p
        lane, length = p['lane_width'], p['tape_length']
        front, rear = p['wheelbase'] + p['front_overhang'], -p['rear_overhang']
        half = (p['track_width'] + p['wheel_width']) / 2.0
        near = (p['wheel_width'] + p['tape_width']) / 2.0        # wheel on the tape
        if task == 1:
            y0 = p['task1_lane_centre_y']
            tapes, centres, boxes = [y0 - lane / 2, y0 + lane / 2], [y0], []
        else:
            tapes, centres = [-lane, lane], [-lane / 2, lane / 2]
            yaw, b = math.radians(p['obstacle_yaw_deg']), 0.15
            boxes = [corners(p['obstacle_1_x'], -lane / 2, yaw, -b, b, b),
                     corners(p['obstacle_2_x'], lane / 2, -yaw, -b, b, b)]
        touch_at = []
        touches, on, t_go, t_line, box, error = 0, set(), None, None, math.inf, 0.0
        for t, x, y, yaw, v, state in trace:
            c, s = math.cos(yaw), math.sin(yaw)
            if t_go is None and v > 0.02:
                t_go = t
            if t_line is None and x + front * c >= length:
                t_line = t
            now = set()
            for i, (a, b) in enumerate(((0, 1), (0, -1), (1, 1), (1, -1))):
                wx = x + c * a * p['wheelbase'] - s * b * p['track_width'] / 2
                wy = y + s * a * p['wheelbase'] + c * b * p['track_width'] / 2
                now |= {(i, tape) for tape in tapes
                        if 0.0 <= wx <= length and abs(wy - tape) < near}
            touches += len(now - on)
            touch_at += [f'{x:.2f}'] * len(now - on)
            on = now
            if boxes and min(abs(x - p['obstacle_1_x']), abs(x - p['obstacle_2_x'])) < 0.8:
                car = corners(x, y, yaw, rear, front, half)
                box = min([box] + [gap(car, q) for q in boxes])
            if state != 'CHANGE' and x > 0.5:
                error = max(error, min(abs(y - yc) for yc in centres))
        # how far the nearest box ahead in the car's lane was at a moment (its nearest corner)
        def ahead(moments):
            for x, y, yaw in moments:
                nose = x + front * math.cos(yaw), y + front * math.sin(yaw)
                for i, (b, side) in enumerate(zip(boxes, (-1, 1))):
                    if y * side > 0.0 and nose[0] < b[0][0]:
                        yield i, min(p[0] for p in b) - nose[0]
        seen_at, turn_at = {}, {}
        for i, d in ahead(self.echoes):
            seen_at.setdefault(i, d)
        starts = [b[1:4] for a, b in zip(trace, trace[1:]) if b[5] == 'CHANGE' != a[5]]
        for i, d in ahead(starts):
            turn_at.setdefault(i, d)
        if any(b[5] == 'LOST' for b in trace):          # it stopped, but not because of the finish
            end = 'LOST'
        finished = end == 'DONE' and trace[-1][1] + rear > length
        seen = [trace[0][0]] + [t for t in self.pictures if t <= trace[-1][0]] + [trace[-1][0]]
        x, y = trace[-1][1:3]
        return dict(ok=(finished and touches == 0 and box > 0.0 and len(starts) <= len(boxes)),
                    finished=finished, end=end,
                    time=round(t_line - t_go, 2) if t_line else '',
                    stop=round(trace[-1][1] + front, 2), touches=touches,
                    touch_at=' '.join(touch_at),
                    box=round(100 * box, 1) if boxes and math.isfinite(box) else '',
                    seen=round(min(seen_at.values()), 2) if seen_at else '',
                    turn=round(min(turn_at.values()), 2) if turn_at else '',
                    changes=len(starts) if boxes else '',
                    error=round(100 * error, 1),
                    blind=round(max(b - a for a, b in zip(seen, seen[1:])), 2),
                    learned=' '.join(f'{k}={math.degrees(v):+.2f}' for k, v in
                                     self.learned.items()))


def main():
    a = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('scenario', nargs='*')
    a.add_argument('--set', default='',
                   help='none, single, pairs, triples, mixed, all, speeds or full')
    a.add_argument('--random', type=int, default=0, help='this many made-up scenarios')
    a.add_argument('--seed', type=int, default=1, help='other number = other made-up scenarios')
    a.add_argument('--task', default='12', help='tasks for --set and --random: 1, 2 or 12')
    a.add_argument('--calibrate', action='store_true',
                   help='press the Calibrate camera button before every run')
    a.add_argument('--repeat', type=int, default=1)
    a.add_argument('--part', default='1/1', help='k/n: only every n-th scenario, from the k-th')
    a.add_argument('--out', default='', help='also write the results to this csv file')
    a = a.parse_args()
    todo = [parse(s) for s in a.scenario]
    if a.set:
        todo += [(int(t), *s) for s in scenario_set(a.set) for t in a.task]
    todo += [(int(t), *s) for s in random_scenarios(a.random, a.seed) for t in a.task]
    k, n = (int(v) for v in a.part.split('/'))
    todo = [s for s in todo for _ in range(a.repeat)][k - 1::n]
    with open(os.path.join(HERE, '..', 'config', 'parameters.yaml')) as f:
        params = yaml.safe_load(f)['/**']['ros__parameters']
    rclpy.init()
    node = Tester(params)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    good, out = 0, None
    if a.out:
        out = open(a.out, 'w', newline='')
    writer = None
    try:
        for i, (task, speed, sizes) in enumerate(todo, 1):
            r = node.run(task, sizes, speed, a.calibrate)
            good += r['ok']
            name = ' '.join(f'{k}={v:g}' for k, v in sizes.items()) or 'nothing'
            print(f'{i:3d}/{len(todo)} {"OK  " if r["ok"] else "FAIL"} task {task}'
                  + (f' at {speed:g} m/s' if speed else '') + f'  {name}  | '
                  + ' '.join(f'{k}={v}' for k, v in r.items() if k != 'ok'), flush=True)
            if out:
                row = dict(task=task, speed=speed or '',
                           **{k: sizes.get(k, '') for k in SMALL}, **r)
                if writer is None:
                    writer = csv.DictWriter(out, row.keys())
                    writer.writeheader()
                writer.writerow(row)
                out.flush()
        node.switch({})
    except KeyboardInterrupt:
        pass
    print(f'{good} of {len(todo)} runs OK')
    sys.stdout.flush()
    os._exit(0)                                   # do not wait for the ROS thread


if __name__ == '__main__':
    main()
