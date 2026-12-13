#!/usr/bin/env python3
"""Start buttons for the simulation: "Start Task 1", "Start Task 2", "Stop".

Pressing Start (any time, also after a task is finished):
  1. /task/start = 0      the car brakes to a stop
  2. the car is put back on its start pose (Gazebo set_pose service), front bumper
     `start_line_gap` behind the start line, in the lane of that task
  3. /task/start = N      the driver (and the lane detector) start a new run of Task N

Only the simulation needs step 2; on the real car you put it on the start line by hand
and press its start button, which sends the same /task/start.
The same can be done without the window:  ros2 topic pub --once /task/request
std_msgs/Int32 "{data: 2}"   (0 = stop), and the speeds:  ros2 topic pub --once
/task/speed_request std_msgs/Float64MultiArray "{data: [3.0, 1.5]}".
"""
import math
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray, Int32, String

MODEL = 'amr_ackermann'     # name given to the car when it is spawned (launch file)


def param(node, name):
    """Read a parameter that must come from config/parameters.yaml (no defaults in code)."""
    node.declare_parameter(name, descriptor=ParameterDescriptor(dynamic_typing=True))
    value = node.get_parameter(name).value
    if value is None:
        raise RuntimeError(f"Parameter '{name}' is missing: set it in config/parameters.yaml")
    return value


class TaskPanel(Node):
    def __init__(self):
        super().__init__('task_panel')
        p = lambda name: float(param(self, name))                  # noqa: E731
        # start pose of the rear axle (same as the launch file)
        self.start_x = -(p('wheelbase') + p('front_overhang') + p('start_line_gap'))
        self.start_z = p('wheel_radius') + 0.005
        self.box_z = 0.15                   # half the 30 cm box
        lane = p('lane_width')
        self.start_y = {1: p('task1_lane_centre_y'), 2: -lane / 2.0}
        # Task 2 boxes: (name, x, y, yaw), put back at every start in case the car moved one
        yaw = math.radians(p('obstacle_yaw_deg'))
        self.boxes = [('obstacle_1_right_lane_4m', p('obstacle_1_x'), -lane / 2.0, yaw),
                      ('obstacle_2_left_lane_8m', p('obstacle_2_x'), lane / 2.0, -yaw)]
        # speeds (sliders in the window); task2_speed is also the fastest at which the
        # worst-case ultrasonic still sees the obstacle in time
        self.speeds = {1: p('task1_speed'), 2: p('task2_speed')}
        self.safe_task2 = self.speeds[2]
        self.max_speed = p('max_velocity')
        self.chase = [p('camera_chase_back'), p('camera_chase_up'), p('camera_chase_gain')]
        self.speed = 0.0
        self.state = 'IDLE'
        self.busy = False
        self.start_pub = self.create_publisher(Int32, '/task/start', 10)
        self.speed_pub = self.create_publisher(Float64MultiArray, '/task/speeds', 10)
        self.create_subscription(Odometry, '/odom/wheel', self.on_wheel, 10)
        self.create_subscription(String, '/driver/state', self.on_state, 10)
        self.create_subscription(Int32, '/task/request', lambda m: self.request(m.data), 10)
        self.create_subscription(Float64MultiArray, '/task/speed_request', self.on_speeds, 10)

    def on_speeds(self, m):
        """Set the speeds without the window: [Task 1, Task 2] in m/s."""
        if len(m.data) == 2:
            self.speeds = {1: float(m.data[0]), 2: float(m.data[1])}

    def on_wheel(self, m):
        self.speed = m.twist.twist.linear.x

    def on_state(self, m):
        self.state = m.data

    def request(self, task):
        """Button pressed (0 = stop). Runs in a thread so the window stays responsive."""
        if self.busy:
            return
        self.busy = True
        threading.Thread(target=self.run, args=(task,), daemon=True).start()

    def run(self, task):
        try:
            self.start_pub.publish(Int32(data=0))                  # 1. stop
            t0 = time.time()
            while abs(self.speed) > 0.02 and time.time() - t0 < 5.0:
                time.sleep(0.05)
            if task in (1, 2):
                self.place_car(self.start_x, self.start_y[task])    # 2. back to the start
                for name, x, y, yaw in self.boxes:                 # and the boxes too
                    self.place(name, x, y, self.box_z, yaw)
                time.sleep(1.0)        # let it settle and the camera see the new place
                self.speed_pub.publish(Float64MultiArray(data=[self.speeds[1], self.speeds[2]]))
                time.sleep(0.1)
                self.start_pub.publish(Int32(data=task))           # 3. go
        finally:
            self.busy = False

    def camera(self, chase):
        """View camera of the Gazebo window (its CameraTracking plugin).
        Chase: behind the car and turning with it.  Free: moved with the mouse only."""
        if chase:
            back, up, gain = self.chase
            cmd = ['gz', 'topic', '-t', '/gui/track', '-m', 'gz.msgs.CameraTrack', '-p',
                   f'track_mode: FOLLOW, follow_target: {{name: "{MODEL}"}}, '
                   f'follow_offset: {{x: {-back}, y: 0, z: {up}}}, '
                   f'follow_pgain: {gain}, track_pgain: {gain}']
        else:
            cmd = ['gz', 'service', '-s', '/gui/follow', '--reqtype', 'gz.msgs.StringMsg',
                   '--reptype', 'gz.msgs.Boolean', '--timeout', '2000', '--req', 'data: ""']
        threading.Thread(target=subprocess.run, args=(cmd,),
                         kwargs={'capture_output': True}, daemon=True).start()

    def place_car(self, x, y):
        self.place(MODEL, x, y, self.start_z, 0.0)
        self.get_logger().info(f'Car put back at x={x:.3f} y={y:.3f}')

    def place(self, name, x, y, z, yaw):
        """Move a model in Gazebo (the world's set_pose service)."""
        services = subprocess.run(['gz', 'service', '-l'], capture_output=True, text=True).stdout
        world = [s for s in services.split() if s.startswith('/world/') and
                 s.endswith('/set_pose')]
        if not world:
            self.get_logger().error('Gazebo set_pose service not found')
            return
        req = (f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, '
               f'orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
        subprocess.run(['gz', 'service', '-s', world[0], '--reqtype', 'gz.msgs.Pose',
                        '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', req],
                       capture_output=True)


def window(node):
    """The panel: a speed slider and a Start button per task, Stop, and the car's state."""
    import tkinter as tk
    root = tk.Tk()
    root.title('AMR tasks')
    root.attributes('-topmost', True)
    font = ('Helvetica', 14, 'bold')
    warn = tk.Label(root, font=('Helvetica', 10), fg='#c62828', wraplength=260, justify='left')

    def task_row(task, colour):
        def set_speed(value):
            node.speeds[task] = float(value)
            fast = task == 2 and node.speeds[2] > node.safe_task2 + 1e-6
            warn.config(text=(f'Above {node.safe_task2:.1f} m/s the ultrasonic may see the '
                              'obstacle too late (worst case)') if fast else '')
        slider = tk.Scale(root, label=f'Task {task} speed [m/s]', from_=0.3, to=node.max_speed,
                          resolution=0.1, orient='horizontal', length=260, command=set_speed)
        slider.set(node.speeds[task])
        slider.pack(padx=10, pady=(8, 0))
        tk.Button(root, text=f'Start Task {task}', font=font, width=14, bg=colour, fg='white',
                  command=lambda: node.request(task)).pack(padx=10, pady=4)

    task_row(1, '#4caf50')
    task_row(2, '#2196f3')
    warn.pack(padx=10)
    tk.Button(root, text='Stop', font=font, width=14, bg='#f44336', fg='white',
              command=lambda: node.request(0)).pack(padx=10, pady=4)
    view = tk.Frame(root)
    view.pack(padx=10, pady=(8, 0))
    tk.Label(view, text='Camera:').pack(side='left')
    tk.Button(view, text='Chase', width=8, command=lambda: node.camera(True)).pack(side='left')
    tk.Button(view, text='Free', width=8, command=lambda: node.camera(False)).pack(side='left')
    status = tk.Label(root, font=('Helvetica', 12), width=22)
    status.pack(padx=10, pady=(4, 10))

    def update():
        status.config(text=('Placing the car...' if node.busy else f'Car: {node.state}')
                      + f'   {node.speed:.2f} m/s')
        root.after(200, update)
    update()
    root.protocol('WM_DELETE_WINDOW', root.destroy)
    root.mainloop()


def main():
    rclpy.init()
    node = TaskPanel()
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()
    try:
        if bool(node.declare_parameter('show_window', True).value):
            window(node)
        else:
            while rclpy.ok():
                time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
