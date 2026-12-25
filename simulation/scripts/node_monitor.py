#!/usr/bin/env python3
"""Node monitor: how much CPU and memory each part of the simulation uses, drawn as an
image and shown in the Gazebo window ("Node load" panel).

Two groups:
  * runs on the robot (Raspberry Pi): the nodes that will run there for real
  * simulation only: Gazebo and the nodes that stand in for real hardware

CPU is in % of ONE core (100 % = one core fully busy; a Pi has 4 cores). For the robot
nodes a second number, 'on robot', leaves out the cost of the simulation clock (see draw).
Memory is the resident memory (RSS) in MB.

Only processes of this simulation are counted: same ROS_DOMAIN_ID / GZ_PARTITION as this
node (so another simulation on the same computer is not mixed in).

Output  /monitor/image (sensor_msgs/Image, rgb8), once a second
"""
import os

import cv2
import numpy as np
import psutil
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

# (label, text to find in the process command line)
ROBOT = [('lane_detector', '/lane_detector'),
         ('obstacle_detector', '/obstacle_detector'),
         ('ekf_localization', '/ekf_localization'),
         ('autonomous_driver', '/autonomous_driver'),
         ('wheel_encoders (odometry)', '/wheel_encoders'),
         ('vehicle_controller', '/vehicle_controller')]
SIM = [('Gazebo server (physics)', 'gz sim'),
       ('Gazebo window (3D)', 'gz sim'),
       ('ultrasonic_sensor (simulated)', '/ultrasonic_sensor'),
       ('imu_sensor (simulated)', '/imu_sensor'),
       ('ros_gz_bridge', 'parameter_bridge'),
       ('task_panel', '/task_panel'),
       ('node_monitor (this panel)', '/node_monitor')]
SAME_RUN = ('ROS_DOMAIN_ID', 'GZ_PARTITION')


class NodeMonitor(Node):
    def __init__(self):
        super().__init__('node_monitor')
        self.pub = self.create_publisher(Image, '/monitor/image', 1)
        self.mine = {k: os.environ.get(k) for k in SAME_RUN}
        self.procs = {}                      # pid -> psutil.Process (keeps CPU history)
        self.cores = psutil.cpu_count()
        self.create_timer(1.0, self.tick)

    def same_run(self, p):
        try:
            env = p.environ()
        except (psutil.AccessDenied, psutil.NoSuchProcess):
            return False
        return all(env.get(k) == v for k, v in self.mine.items())

    def label(self, cmd):
        """Which row a process belongs to (None = not ours)."""
        for name, key in ROBOT + SIM:
            if key in cmd:
                if key == 'gz sim':
                    gui = cmd == 'gz sim gui' or ' -g ' in cmd
                    return SIM[1][0] if gui else SIM[0][0]
                return name
        return None

    def tick(self):
        usage = {}                             # label -> [cpu %, MB]
        alive = set()
        for p in psutil.process_iter(['pid', 'cmdline']):
            cmd = ' '.join(p.info['cmdline'] or [])
            name = self.label(cmd)
            if name is None or 'ros2 launch' in cmd or cmd.startswith('/bin/sh'):
                continue
            if p.pid not in self.procs:
                if not self.same_run(p):
                    continue
                self.procs[p.pid] = p
                p.cpu_percent(None)            # first call only starts the measurement
            alive.add(p.pid)
            try:
                cpu = self.procs[p.pid].cpu_percent(None)
                mb = self.procs[p.pid].memory_info().rss / 1e6
            except psutil.NoSuchProcess:
                continue
            row = usage.setdefault(name, [0.0, 0.0])
            row[0] += cpu
            row[1] += mb
        self.procs = {pid: p for pid, p in self.procs.items() if pid in alive}
        self.publish(self.draw(usage))

    def draw(self, usage):
        """Table image. Robot nodes get a second CPU number, 'on robot': without the cost of
        the simulation clock. Every Python node here runs on simulation time and so gets
        /clock 1000 times a second (one message per physics step); the robot has no /clock.
        That cost is measured on this node, which does nothing else but this table."""
        clock = usage.get(SIM[-1][0], (0.0, 0.0))[0]
        font, white, grey = cv2.FONT_HERSHEY_SIMPLEX, (235, 235, 235), (160, 160, 160)
        h = 70 + 22 * (len(ROBOT) + len(SIM)) + 2 * 52
        img = np.full((h, 600, 3), 30, np.uint8)

        def text(s, x, y, colour=white, size=0.45):
            cv2.putText(img, s, (x, y), font, size, colour, 1, cv2.LINE_AA)

        def bar(cpu, y):
            colour = (90, 200, 90) if cpu < 50 else (60, 170, 255) if cpu < 100 else (70, 70, 230)
            cv2.rectangle(img, (250, y - 11), (250 + int(min(cpu, 200) * 0.6), y - 1), colour, -1)

        text('CPU in % of one core (100 % = 1 core; a Pi has 4)', 10, 20, grey, 0.5)
        text(f'sim clock costs each Python node ~{clock:.0f} %: not on the robot', 10, 40, grey,
             0.5)
        y = 66
        text('Runs on the robot (Raspberry Pi)', 10, y, (120, 200, 255), 0.55)
        text('now   on robot   memory', 385, y, grey)
        y += 22
        total = [0.0, 0.0, 0.0]
        for name, _ in ROBOT:
            cpu, mb = usage.get(name, (0.0, 0.0))
            robot = cpu if name == 'vehicle_controller' else max(0.0, cpu - clock)  # C++: hardly any cost
            for k, v in enumerate((cpu, robot, mb)):
                total[k] += v
            text(name, 20, y)
            bar(robot, y)
            text(f'{cpu:5.1f}%  {robot:6.1f}%  {mb:5.0f} MB', 385, y)
            y += 22
        text(f'total {total[0]:5.1f}%  {total[1]:6.1f}%  {total[2]:5.0f} MB', 330, y,
             (255, 255, 120), 0.45)
        y += 32
        text('Simulation only', 10, y, (120, 200, 255), 0.55)
        y += 22
        total = [0.0, 0.0]
        for name, _ in SIM:
            if name == SIM[1][0] and name not in usage:
                continue                       # headless: no Gazebo window
            cpu, mb = usage.get(name, (0.0, 0.0))
            total[0] += cpu
            total[1] += mb
            text(name, 20, y)
            bar(cpu, y)
            text(f'{cpu:5.1f}%            {mb:5.0f} MB', 385, y)
            y += 22
        text(f'total {total[0]:5.1f}%            {total[1]:5.0f} MB', 330, y,
             (255, 255, 120), 0.45)
        return img

    def publish(self, bgr):
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        msg = Image(height=rgb.shape[0], width=rgb.shape[1], encoding='rgb8',
                    step=rgb.shape[1] * 3, data=rgb.tobytes())
        msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = NodeMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
