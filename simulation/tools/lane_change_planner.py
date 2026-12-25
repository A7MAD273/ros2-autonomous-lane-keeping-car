#!/usr/bin/env python3
"""Plan the Task 2 lane change from the WORST-CASE ultrasonic sensor.

Step 1  How far away is the obstacle reliably detected?
        Raw ultrasonic scans recorded in Gazebo while the car drives straight at the (angled)
        obstacle (tools/record_ultrasonic.py -> us_scans.json) are replayed many times through
        the same worst-case HC-SR04 model and obstacle detector the robot uses (lost echoes,
        noise, ghost readings). For each speed: the distance at which 99.9 % of the runs have
        confirmed the obstacle = D_detect(v). Faster = fewer readings per metre = later.

Step 2  How much distance does the shortest lane change need at speed v?
        Lateral path y = W (t - sin(2 pi t) / (2 pi)), t = s / D: a smooth S over a length D
        whose curvature is 0 at both ends (the steering never has to jump).
        Its largest curvature is  k = 2 pi W / D^2,  lateral acceleration a = v^2 k.
        No wheel slip, with some grip left: a <= grip_use mu g (mu = tyre on the granite floor)
          => D >= v sqrt(2 pi W / (grip_use mu g))
        The steering can do it with room left to correct errors (the servo needs time to
        turn and the car is never exactly on the curve):
          k <= steering_use x tan(max centre steering angle) / wheelbase
          => D >= sqrt(2 pi W wheelbase / (steering_use x tan(max angle)))
        The whole S must be finished before the obstacle (the car is then in the middle of
        the next lane, as far from the box as the lane allows), so steering starts
        reaction + D_lc + margin before the obstacle. If the obstacle is seen earlier, the car
        drives a longer, softer S (lane_change_length).

Step 3  The fastest speed where D_detect(v) >= needed(v) = task2_search_speed. With the third
        number the sensor is mounted pointing sideways by that many degrees.

    python3 tools/lane_change_planner.py us_scans.json [sideways angle in deg]
"""
import bisect
import json
import math
import os
import random
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
from obstacle_detector import ObstacleFinder  # noqa: E402  (exactly the robot's detector ...
from ultrasonic_sensor import worst_case      # noqa: E402   ... and the simulated sensor)

P = yaml.safe_load(open(os.path.join(HERE, '..', 'config', 'parameters.yaml')))['/**']['ros__parameters']


class Sensor:
    min_range, max_range = P['ultrasonic_min_range'], P['ultrasonic_max_range']
    noise_rel, ghost = P['ultrasonic_noise_rel'], P['ultrasonic_ghost_prob']
    drop_near, drop_far = P['ultrasonic_dropout_near'], P['ultrasonic_dropout_far']
    drop_angle = P['ultrasonic_dropout_angle']


def load_scans(path, yaw):
    """[(true distance, hits)] sorted by distance, for a beam turned by yaw."""
    table = []
    half = math.radians(P['ultrasonic_fov_deg']) / 2.0
    for s in json.load(open(path)):
        rays = ((r, s['amin'] + i * s['ainc'] - yaw) for i, r in enumerate(s['r']))
        hits = [(r, a) for r, a in rays if r is not None and abs(a) <= half + s['ainc'] / 4.0
                and Sensor.min_range <= r < Sensor.max_range]
        if hits:
            table.append((min(h[0] for h in hits), hits))
    return sorted(table)


def detect_distance(table, speed, runs=5000, quantile=0.001):
    """Distance at which (1 - quantile) of the runs have confirmed the obstacle."""
    step = speed / P['ultrasonic_rate']
    distances = [t[0] for t in table]
    first = []
    for _ in range(runs):
        finder, start, found = ObstacleFinder(P.__getitem__), distances[-1], 0.0
        d = start - random.uniform(0, step)
        while d > distances[0]:
            hits = table[min(bisect.bisect_left(distances, d), len(table) - 1)][1]
            reading = worst_case(min(h[0] for h in hits), hits, Sensor)
            if math.isfinite(finder.add(start - d, 0.0, reading)):
                found = d
                break
            d -= step
        first.append(found)
    first.sort()
    return first[int(quantile * (len(first) - 1))]


def max_centre_steering():
    """Centre (bicycle) steering angle when the inner wheel is at its limit."""
    L, T = P['wheelbase'], P['kingpin_spacing']
    return math.atan(L / (L / math.tan(P['max_steering_angle']) + T / 2.0))


def lane_change_length(v):
    W, L = P['lane_change_shift'], P['wheelbase']
    no_slip = v * math.sqrt(2.0 * math.pi * W / (
        P['lane_change_grip_use'] * P['floor_friction'] * 9.81))
    steering = math.sqrt(2.0 * math.pi * W * L / (P['lane_change_steering_use']
                                                  * math.tan(max_centre_steering())))
    return max(no_slip, steering)


def needed(v):
    return v * P['lane_change_reaction_time'] + lane_change_length(v) + P['lane_change_margin']


def main():
    yaw = math.radians(float(sys.argv[2])) if len(sys.argv) > 2 else 0.0
    table = load_scans(sys.argv[1], yaw)
    print(f"floor friction {P['floor_friction']}, lateral accel limit "
          f"{P['floor_friction'] * 9.81:.2f} m/s^2, max centre steering "
          f"{math.degrees(max_centre_steering()):.1f} deg, shift {P['lane_change_shift']} m\n")
    print(' speed   detected(99.9%)  lane change length   needed   ok')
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
        print(f'\n=> task2_search_speed: {v:.2f}  (the obstacle is confirmed {d:.2f} m ahead, '
              f'the lane change needs {needed(v):.2f} m)')


if __name__ == '__main__':
    main()
