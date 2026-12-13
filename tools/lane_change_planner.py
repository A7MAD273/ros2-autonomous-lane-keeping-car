#!/usr/bin/env python3
"""Plan the Task 2 lane change from the WORST-CASE ultrasonic sensor.

Step 1  How far away is the obstacle reliably detected?
        Raw ultrasonic scans recorded in Gazebo while the car drives straight at the (angled)
        obstacle (tools/record_ultrasonic.py -> us_scans.json) are replayed many times through
        the same worst-case HC-SR04 model and obstacle detector the robot uses (lost echoes,
        noise, ghost readings). For each speed: the distance at which 99 % of the runs have
        confirmed the obstacle = D_detect(v). Faster = fewer readings per metre = later.

Step 2  How much distance does a smooth lane change need at speed v?
        Lateral path y = W (t - sin(2 pi t) / (2 pi)), t = s / D: a smooth S over a length D
        whose curvature is 0 at both ends (the steering never has to jump).
        Its largest curvature is  k = 2 pi W / D^2,  lateral acceleration a = v^2 k.
        No wheel slip: a <= mu g (mu = tyre on the granite floor)
          => D >= v sqrt(2 pi W / (mu g))
        The steering can do it with room left to correct errors (the servo needs time to
        turn and the car is never exactly on the curve):
          k <= steering_use x tan(max centre steering angle) / wheelbase
          => D >= sqrt(2 pi W wheelbase / (steering_use x tan(max angle)))
        The whole S must be finished before the obstacle (the car is then in the middle of
        the next lane, as far from the box as the lane allows), so steering starts
        reaction + D_lc + margin before the obstacle.

Step 3  The fastest speed where D_detect(v) >= needed(v).  The lane change starts at
        D_detect(v) (the shortest distance the sensor is sure at) and uses all of it.

    python3 tools/lane_change_planner.py us_scans.json
Prints task2_speed for config/parameters.yaml.
Pure Pursuit cuts the S a little, so the car needs a bit more than this in practice.
"""
import json
import math
import os
import random
import sys
from collections import deque
from statistics import median

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
from ultrasonic_sensor import worst_case  # noqa: E402  (exactly the robot's sensor model)

P = yaml.safe_load(open(os.path.join(HERE, '..', 'config', 'parameters.yaml')))['/**']['ros__parameters']


class Sensor:
    min_range, max_range = P['ultrasonic_min_range'], P['ultrasonic_max_range']
    noise_rel, ghost = P['ultrasonic_noise_rel'], P['ultrasonic_ghost_prob']
    drop_near, drop_far = P['ultrasonic_dropout_near'], P['ultrasonic_dropout_far']
    drop_angle = P['ultrasonic_dropout_angle']


def load_scans(path):
    """[(true distance, hits)] sorted by distance."""
    table = []
    for s in json.load(open(path)):
        hits = [(r, s['amin'] + i * s['ainc']) for i, r in enumerate(s['r'])
                if r is not None and Sensor.min_range <= r < Sensor.max_range]
        if hits:
            table.append((min(h[0] for h in hits), hits))
    return sorted(table)


def detect_distance(table, speed, runs=5000, quantile=0.01):
    """Distance at which (1 - quantile) of the runs have confirmed the obstacle."""
    dt = 1.0 / P['ultrasonic_rate']
    first = []
    for _ in range(runs):
        d = table[-1][0] - random.uniform(0, speed * dt)
        window, in_row, found = deque(maxlen=int(P['obstacle_median_window'])), 0, 0.0
        while d > table[0][0]:
            hits = min(table, key=lambda t: abs(t[0] - d))[1]
            window.append(worst_case(min(h[0] for h in hits), hits, Sensor))
            in_row = in_row + 1 if median(window) < P['obstacle_detection_range'] else 0
            if in_row >= P['obstacle_confirm_count']:
                found = d
                break
            d -= speed * dt
        first.append(found)
    first.sort()
    return first[int(quantile * (len(first) - 1))]


def max_centre_steering():
    """Centre (bicycle) steering angle when the inner wheel is at its limit."""
    L, T = P['wheelbase'], P['kingpin_spacing']
    return math.atan(L / (L / math.tan(P['max_steering_angle']) + T / 2.0))


def lane_change_length(v):
    W, L = P['lane_change_shift'], P['wheelbase']
    no_slip = v * math.sqrt(2.0 * math.pi * W / (P['floor_friction'] * 9.81))
    steering = math.sqrt(2.0 * math.pi * W * L / (P['lane_change_steering_use']
                                                  * math.tan(max_centre_steering())))
    return max(no_slip, steering)


def needed(v):
    return v * P['lane_change_reaction_time'] + lane_change_length(v) + P['lane_change_margin']


def main():
    table = load_scans(sys.argv[1])
    print(f"floor friction {P['floor_friction']}, lateral accel limit "
          f"{P['floor_friction'] * 9.81:.2f} m/s^2, max centre steering "
          f"{math.degrees(max_centre_steering()):.1f} deg, shift {P['lane_change_shift']} m\n")
    print(' speed   detected(99%)   lane change length   needed   ok')
    best = None
    v = 0.5
    while v <= P['max_velocity'] + 1e-9:
        d = detect_distance(table, v)
        ok = d >= needed(v)
        print(f' {v:4.2f}      {d:5.2f} m            {lane_change_length(v):5.2f} m        '
              f'{needed(v):5.2f} m   {"yes" if ok else "no"}')
        if not ok:
            break                  # the fastest speed is the last one that works
        best = (v, d)
        v += 0.1
    if best:
        v, d = best
        print(f'\n=> task2_speed: {v:.2f}  (the obstacle is confirmed {d:.2f} m ahead, the lane '
              f'change needs {needed(v):.2f} m)')


if __name__ == '__main__':
    main()
