# Autonomous lane-keeping car (ROS 2 Jazzy + Gazebo Harmonic)

![Task 2: the car goes round the first obstacle and starts the lane change for the second](media/demo.gif)

[▶ Full video](media/demo.mp4)

Simulation of the MCT443s Ackermann-steered AMR: a 1:10-size car with a camera, an ultrasonic
sensor, an IMU and wheel encoders that drives two tasks by itself.

* **Task 1:** follow a 40 cm lane, marked with black tape, for 10 m and stop after the finish line.
* **Task 2:** two lanes with a box in each. When the ultrasonic sees a box, the car changes
  lane and goes round it, then stops after the finish line.

Everything that will run on the real car (lane detection, obstacle detection, EKF, driver,
motor controller) runs here as ROS 2 nodes. Gazebo stands in for the car, its sensors and
the test hall.

| | |
|---|---|
| Car | wheelbase 0.26 m, track 0.21 m, 85 mm wheels, rear-wheel drive (2 motors), servo steering ±25° |
| Sensors | camera 640×480 @ 30 Hz (OV5647 noise + lens distortion), HC-SR04 ultrasonic 16 Hz (worst-case model), MPU6050 IMU 100 Hz, rear wheel encoders |
| Speeds | Task 1 3 m/s (4.2 s); Task 2 1.1 m/s round the obstacles, then 3 m/s to the finish (8.6 s); set with sliders |
| World | indoor hall like the real test floor: polished granite with glare, grout lines, dirt |

## Contents

1. [Quick start](#quick-start)
2. [The Gazebo window](#the-gazebo-window)
3. [How it works](#how-it-works)
4. [Nodes and topics](#nodes-and-topics)
5. [Parameters](#parameters)
6. [Tools](#tools)
7. [Troubleshooting](#troubleshooting)

## Quick start

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic.

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-robot-state-publisher ros-jazzy-xacro ros-jazzy-ros2controlcli \
  python3-opencv python3-psutil
```

Build (from a workspace folder that contains this package, never from your home folder):

```bash
mkdir -p ~/amr_ws/src && cd ~/amr_ws/src
git clone https://github.com/A7MAD273/ros2-autonomous-lane-keeping-car.git amr_ackermann_sim
cd ~/amr_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```

Run:

```bash
source /opt/ros/jazzy/setup.bash && source ~/amr_ws/install/setup.bash
ros2 launch amr_ackermann_sim vehicle.launch.py
```

Then press **Start Task 1** or **Start Task 2** in the "AMR tasks" window.

| Launch argument | Default | |
|---|---|---|
| `autonomous` | `true` | `false`: no driver, drive with `ros2 run amr_ackermann_sim keyboard_teleop` |
| `headless` | `false` | `true`: no Gazebo window (tests) |
| `task` | `2` | lane the car is spawned in at launch |
| `rviz` | `false` | `true`: RViz with the perceived environment (see below) |
| `obstacle` | `obstacle_type` | `box` (30 cm cardboard cube) or `bag` (soft, rounded, 36 × 26 × 34 cm) |
| `world` | test hall | another `.sdf` world, e.g. the old outdoor course `worlds/track.sdf` |

## The Gazebo window

| Panel | What it shows |
|---|---|
| **AMR tasks** (own window) | a speed slider per task, **Start Task 1 / Start Task 2 / Stop**, **Camera: Chase / Free**, the car's state and speed |
| **What the computer sees** (top left) | the lane detector's view: dark pixels, glare, line candidates, the chosen lane lines, offset / heading / width |
| **Node load** (top centre) | CPU and memory of every node, once a second, split into "runs on the robot" and "simulation only" |
| **Car camera** (top right) | the raw camera image |

* **Start** can be pressed any time, also after a run. The car brakes, is put back behind the
  start line of that task, the boxes are put back in place, and the run starts again. No
  relaunch is needed.
* Above `task2_speed` the window warns that the worst-case ultrasonic may see the box too late.
* **Chase** puts the view camera 2 m behind and 1 m above the car, turning with it. **Free**
  is the normal mouse-controlled camera.
* **Node load:** every Python node here receives the 1 kHz simulation clock (`/clock`), which
  costs it about 30 % of a core by itself. The robot has no `/clock`, so the "on robot" column
  leaves that out. Example: [docs/node_load_example.png](docs/node_load_example.png).

Without the window:

```bash
ros2 topic pub --once /task/request std_msgs/Int32 "{data: 2}"                    # 1, 2, 0 = stop
ros2 topic pub --once /task/speed_request std_msgs/Float64MultiArray "{data: [3.0, 1.1]}"
```

## How it works

### Lane detection: OpenCV feature extraction (`lane_detector`)

No training and no track sizes. The lane is the strongest pair of dark lines that meet at
the same vanishing point.

1. Down-scale, remove lens distortion, mask glare.
2. Black-hat morphology: how much darker each pixel is than the floor around it. Otsu's
   threshold on that gives the dark-feature mask.
3. Hough line segments, joined across glare gaps and refitted.
4. Each line is scored on thickness, darkness and length, relative to the best line in the same
   image. Tape is thicker, darker and longer than grout.
5. Pair two strong lines whose intersection lies on the horizon, and track the pair from frame to frame.
6. Project the pair onto the floor using the camera height and tilt. This gives the lane offset,
   heading and width, time-stamped with the moment the image was taken.

![lane features](docs/lane_features_example.jpg)

### Environment representation: RViz (`environment_map`, `rviz:=true`)

What the car has perceived, in the odom frame: the path it drove (EKF), the lane lines and
lane centre the camera saw (placed with the EKF pose at the image time), and the obstacles the
ultrasonic confirmed (or that the car changed lane for), kept for the whole run. Only
perception results are used, never Gazebo's positions, so it shows what the car knows. The map
starts again at every Start. Config: `rviz/environment.rviz`.

For comparison, the real tapes of the task are drawn faint grey (namespace "ground truth (sim
only)"), placed with the EKF pose at the start. The car is drawn from the URDF with its Gazebo
colours (`/env/car`).

### Localization: EKF (`ekf_localization`)

An Extended Kalman Filter fuses the wheel encoders (distance) with the IMU gyro (heading).
State: [x, y, yaw, v, ω]. The gyro bias is measured at start-up while the car stands still.
The wheels' turn rate is trusted less than the gyro, because the tyres slip.

### Driving (`autonomous_driver`)

* **Lane line on the floor.** Each camera result moves a lane line that is fixed in the odom
  frame. The result is matched to where the car was when the image was taken. The line moves
  slowly (small gains), so one bad frame never reaches the steering. The following results are
  not used: a result halfway between two lanes, one turned more than 10° from the lane, and
  results while braking after the finish line.
* **Steering in a lane: heading hold on the IMU.** The wanted heading is the lane direction,
  turned by at most 3° to bring the car back to the lane centre (1° for every ~2.6 cm off).
  The steering removes the heading error in `heading_time`. The gyro is smooth, so the car
  does not wobble. A car placed a little off or turned at the start is brought back by itself.
* **Lane change (Task 2).** The obstacle detector confirms a box (median of 3 readings, 3 in a row).
  The car then drives an S curve whose curvature starts and ends at 0:
  `s = W (t − sin(2πt)/(2π))`. Its length is the longest of two: the length that keeps the
  sideways acceleration below the no-slip limit on μ = 0.6, and the length that keeps the
  steering within 75 % of its range. The S starts early enough to end before the box. It is
  followed with curvature feed-forward (steered 0.15 s early for the servo) plus Pure Pursuit.
  The in-lane heading controller can follow it too (`lane_change_controller: heading`): it keeps
  a bit further from the centre tape at 1.1 m/s, but lags the S at 2 m/s and above.
* **After both obstacles** (Task 2 has two), nothing is left to detect, so the car speeds up to
  `task2_final_speed` (3 m/s) for the finish.
  After going round a box, the ultrasonic is ignored until the car has passed it. Otherwise its
  corner, seen from the next lane, would look like a new box.
* **Speed: PI on the encoder speed.** Acceleration and braking are limited to 2 m/s², the most the
  rear tyres give on the granite. The finish braking point is taken from the speed ramp, so the
  car stops just after the line.
* **States:** `IDLE → WAIT → FOLLOW ⇄ CHANGE → STOP → DONE`. `LOST` stops the car if the camera
  has not seen the lane for 1.5 m.

### Why Task 2 runs at 1.1 m/s

`tools/lane_change_planner.py` replays recorded ultrasonic scans through the worst-case HC-SR04
model 5000 times. The model includes dropouts that grow with distance and angle, ghost readings,
noise, and boxes turned 30°. At 1.1 m/s, 99 % of runs confirm the box 1.72 m ahead, which is
just enough for the reaction time, the 1.51 m S and a 10 cm margin. Faster speeds can be chosen
with the slider; the window then shows a warning.

For a **bag** (`obstacle:=bag`) the rounded fabric gives fewer echoes: 99 % of runs confirm it
1.74 m ahead at 1.0 m/s and only 1.66 m at 1.1 m/s, so with bags the safe Task 2 speed is
**1.0 m/s** (9.4 s).

### Motor control (`vehicle_controller`, C++)

Converts the bicycle command (`/velocity`, `/steering_angle`) into the wheel commands:

* front wheels: ideal Ackermann about the king-pins;
* rear wheels: an electronic differential for the two motors.

If no command arrives for 0.5 s, the car stops and straightens.

## Nodes and topics

The live ROS 2 graph (like rqt_graph), drawn with `python3 tools/ros_graph.py media/rqt_graph.png`
while the simulation runs:

![rqt_graph](media/rqt_graph.png)

| Node | Runs on | In | Out |
|---|---|---|---|
| `lane_detector` | robot | `/camera/image_raw` | `/lane/measurement`, `/lane/offset`, `/lane/heading`, `/lane/debug_image` |
| `obstacle_detector` | robot | `/ultrasonic/range` | `/obstacle/detected`, `/obstacle/distance` |
| `ekf_localization` | robot | `/odom/wheel`, `/imu/data_raw` | `/odom/filtered`, TF `odom → base_link` |
| `autonomous_driver` | robot | `/odom/filtered`, `/odom/wheel`, `/lane/measurement`, `/obstacle/distance`, `/task/start`, `/task/speeds` | `/velocity`, `/steering_angle`, `/driver/state` |
| `vehicle_controller` | robot | `/velocity`, `/steering_angle` | wheel and steering commands (ros2_control) |
| `ultrasonic_sensor` | sim only | `/ultrasonic/scan` (Gazebo) | `/ultrasonic/range` (worst-case HC-SR04 model) |
| `wheel_encoders` | robot (its odometry part) | `/joint_states` | `/wheel_encoders` (counts), `/odom/wheel` |
| `task_panel` | sim only | buttons, `/task/request` | `/task/start`, `/task/speeds`, Gazebo `set_pose`, `/gui/track` |
| `node_monitor` | sim only | `/proc` | `/monitor/image` |
| `environment_map` | sim only (RViz) | `/odom/filtered`, `/lane/measurement`, `/obstacle/distance`, `/driver/state` | `/env/path`, `/env/markers` |

On the real car, `/task/start` comes from a start button, `ultrasonic_sensor` is the HC-SR04
driver and `wheel_encoders` counts the real encoder ticks.

## Parameters

**`config/parameters.yaml` is the only file with numbers in it.** The car model, the world, the
launch file and every node read it, and the code has no default values. After an edit, just
launch again (`--symlink-install`).

| Section | Examples |
|---|---|
| Car | `wheelbase`, `track_width`, `wheel_radius`, masses, `max_steering_angle`, `max_velocity` (3 m/s), `max_wheel_effort` |
| Sensors | camera pose / FOV / noise / distortion, ultrasonic cone, rate and worst-case dropout and ghost settings, IMU noise and bias, encoder resolution |
| Lane detection | `lane_*` (down-scale, glare level, score weights, tracking, smoothing) |
| Driving | `task1_speed`, `task2_speed`, `task2_final_speed`, `lane_change_controller`, `max_acceleration`, `speed_kp`, `speed_ki`, `heading_time`, `lane_return_distance`, `max_heading_correction_deg`, `pp_lookahead_*`, `steering_delay` |
| Lane change | `lane_change_shift`, `lane_change_steering_use`, `lane_change_reaction_time`, `lane_change_margin`, `obstacle_size` |
| World | tape and lane sizes, `obstacle_type` (box / bag), `obstacle_1_x`, `obstacle_2_x`, `obstacle_yaw_deg`, floor texture, glare, lights, `floor_friction` |
| View | `camera_chase_back`, `camera_chase_up`, `camera_chase_gain` |

The masses, wheel torque and servo numbers are defaults until the real car is weighed and measured.

## Tools

```bash
python3 tools/record_ultrasonic.py      # (launch with autonomous:=false) drive at box 1, save the scans
python3 tools/lane_change_planner.py us_scans.json   # worst-case detection -> fastest safe task2_speed
python3 tools/ros_graph.py media/rqt_graph.png       # node / topic graph for the report
```

## Troubleshooting

* **The car does not move or the launch refuses to start:** a Gazebo from an earlier run is still
  running in the background. Close it and launch again:
  ```bash
  pkill -f "gz sim"
  ```
* **Check the controllers** (with the simulation running):
  `ros2 control list_controllers`. All three must be `active`. If not, install
  `ros-jazzy-gz-ros2-control`, run `pkill -f "gz sim"` and launch again.
* **Changed a Python script?** Run `colcon build --symlink-install` again. The scripts are
  installed as copies, while the yaml files are linked.
