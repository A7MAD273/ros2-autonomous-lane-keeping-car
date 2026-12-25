# Autonomous lane-keeping car (ROS 2 Jazzy + Gazebo Harmonic)

![Task 2: the car goes round the first obstacle and starts the lane change for the second](media/demo.gif)

[▶ Full video](media/demo.mp4)

Simulation of the MCT443s Ackermann-steered AMR: a 1:10-size car with a camera, an ultrasonic
sensor, an IMU and wheel encoders that drives two tasks by itself.

* **Task 1:** follow a 40 cm lane, marked with black tape, for 10 m and stop when
  the whole car is past the end of the tapes.
* **Task 2:** two lanes with a box in each. When the ultrasonic sees a box, the car changes
  lane and goes round it, then stops past the end of the tapes.

Everything that will run on the real car (lane detection, obstacle detection, EKF, driver,
motor controller) runs here as ROS 2 nodes. Gazebo stands in for the car, its sensors and
the test hall.

| | |
|---|---|
| Car | wheelbase 0.26 m, track 0.21 m, 85 mm wheels, rear-wheel drive (2 motors), servo steering ±25° |
| Sensors | camera 640×480 @ 30 Hz (OV5647 noise), HC-SR04 ultrasonic 16 Hz (worst-case model), MPU6050 IMU 100 Hz, rear wheel encoders |
| Speeds | Task 1 3 m/s (4.3 s); Task 2 1.3 m/s round the obstacles, then 3 m/s to the end (7.5 s); set with sliders |
| World | indoor hall like the real test floor: polished granite with glare, grout lines, dirt |

## Contents

1. [Quick start](#quick-start)
2. [The Gazebo window](#the-gazebo-window)
3. [Disturbances](#disturbances)
4. [How it works](#how-it-works)
5. [Nodes and topics](#nodes-and-topics)
6. [Parameters](#parameters)
7. [Tools](#tools)
8. [Troubleshooting](#troubleshooting)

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
| **AMR tasks** (own window) | a speed slider per task, **Start Task 1 / Start Task 2 / Stop**, **Camera: Chase / Free**, the car's state and speed; the [disturbance](#disturbances) switches, **Disable extras** and **Calibrate camera**; the noise in the simulation with live values |
| **What the computer sees** (top left) | the lane detector's view: dark pixels, glare, line candidates, the chosen lane lines, offset / heading / width |
| **Node load** (top centre) | CPU and memory of every node, once a second, split into "runs on the robot" and "simulation only" |
| **Car camera** (top right) | the raw camera image |

* **Start** can be pressed any time, also after a run. The car brakes, is put back behind the
  start line of that task, the boxes are put back in place, and the run starts again. No
  relaunch is needed.
* Until both boxes are passed, the car never drives faster than `task2_search_speed`, whatever the
  slider says: faster, the worst-case ultrasonic could see a box too late. The window says so.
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

## Disturbances

Fourteen faults that a real car has, each with an ON / OFF switch and a size in the "AMR tasks"
window. **All are off at launch.** They act at once, also while the car is driving (the crooked
start: from the next Start). They change the simulated car only; the robot's code is never told.
It has to notice each fault with its own sensors and [correct it](#correcting-the-faults).

| Switch | Default | What really changes |
|---|---|---|
| **Servo offset** | 1.5° | both front wheels are turned this much more than asked (+ = left) |
| **Steering ratio wrong** | −10 % | every steering angle comes out bigger or smaller by this |
| **Steering play** | 2° | the wheels move freely by this much, stop to stop, before the servo moves them |
| **Weak servo** | 25 % | the servo is slower and stops short of its largest angle |
| **Weak battery** | 20 % | lower top speed, and the motors pull less |
| **Wheel diameter mismatch** | 2 % | the right rear wheel is smaller (− = the left one), the encoders and the controller still believe 85 mm |
| **Vibration, wobbling wheels** | 5 % | the IMU shakes, and the measured speed goes up and down once per wheel turn |
| **Camera tilted up / down** | −2° | the camera looks 2° higher (+ = lower), the lane detector still believes 24° |
| **Camera turned left / right** | 3° | the camera is turned on its mount (+ = left): a straight lane looks turned |
| **Camera leaning to its side** | 3° | the picture is turned about its centre (+ = to its right side) |
| **Slow camera pictures** | 100 ms | a slow computer: every picture takes this long, so there are fewer of them and each result is late. Their time stamps are late too |
| **Ultrasonic pointing sideways** | 3° | the ultrasonic is turned on its mount (+ = left) |
| **Friction patch** | μ 0.3 | a slippery film 1 m long appears on the floor (pale blue), in Task 1 at x = 1–2 m, in Task 2 at x = 2.3–3.3 m |
| **Crooked start** | 5° | Start puts the car back turned about its centre (+ = left) |

* Next to each switch the window shows a live value: what really is wrong and, where the car finds
  it out by itself, what it has `found`.
* **Disable extras** gives the normal simulation back with one click: every disturbance off and
  the camera calibration forgotten.
* **Calibrate camera**: see [below](#calibrating-the-camera).
* The wheel of the model cannot change size while it runs. That wheel is turned slower instead,
  and its encoder counts what the smaller wheel would have turned: the same motion.
* The camera errors are applied to the picture inside `lane_detector` (turning a camera about its
  lens only re-maps the picture), so the raw "Car camera" panel does not show them.

Below the switches, the window shows the noise that is always in the simulation (camera,
ultrasonic, gyro, encoders): what is configured, and what is measured right now, including the
wheel slip (encoder speed − Gazebo's real speed).

Without the window:

```bash
ros2 topic pub --once /disturbance/request std_msgs/String "{data: 'servo_offset on'}"
ros2 topic pub --once /disturbance/request std_msgs/String "{data: 'servo_offset 2.0'}"   # new size
ros2 topic pub --once /disturbance/request std_msgs/String "{data: 'all off'}"           # Disable extras
ros2 topic pub --once /disturbance/request std_msgs/String "{data: 'calibrate'}"         # Calibrate camera
ros2 topic echo /disturbance/status      # the state of all of them, twice a second (for rosbags)
```

Names: `servo_offset`, `steering_ratio`, `steering_play`, `weak_servo`, `weak_battery`,
`wheel_mismatch`, `vibration`, `camera_tilt`, `camera_yaw`, `camera_roll`, `camera_delay`,
`ultrasonic_yaw`, `friction_patch`, `crooked_start`.
Default sizes: `disturbance_*` in `config/parameters.yaml`.

### Correcting the faults

Only sensors that the real car has are used. Gazebo's true position is used only to judge the
tests, never to drive.

| Fault | What notices it | What the car does |
|---|---|---|
| **Servo offset, wrong ratio** | gyro turn rate and speed give the real wheel angle: `atan(L ω / v)`. Compared with the angle that was asked | both are taken off every steering command (`/compensation/steering_offset`) |
| **Steering play, slow servo** | the same angle: a small set of possible servos (slow or fast, much or little play) follows the same commands, and the one that fits the gyro best is believed | the play is taken up when the wheels have to go the other way; the curve is steered earlier |
| **Weak battery** | encoders and accelerometer | the speed ramp waits for the car, so nothing else goes wrong: only the time gets longer |
| **Wheel diameter mismatch** | the gyro: the wheels' own turn rate is wrong | the heading comes from the gyro only; the camera keeps the car in the lane; the camera sees where the tapes end, the wheels only count roughly |
| **Vibration** | nothing has to: it is zero on average | the EKF and the slow steering learning average it out |
| **Camera tilted or leaning** | every tape runs to one point on the horizon, and the gyro tells how that point must move when the car turns. Only one tilt and one lean of the camera (and one delay of its pictures) fit all the tapes seen | the floor view is computed with the real angles (`/compensation/camera_tilt`, `_roll`) |
| **Camera turned** | driving: if the car really pointed the way the picture says, the lane would come out more and more to one side | the turn is taken off (`/compensation/camera_yaw`) |
| **Slow pictures** | in a turn the lane turns in the pictures later than the gyro says | each result is matched to where the car was when the picture really was taken |
| **Ultrasonic sideways** | nothing | the box is seen a little later; `task2_search_speed` leaves room for that (up to about 6°, further out the box face sends the echo away) |
| **Friction patch** | the accelerometer: the wheels speed up, the car does not | the speed comes from the accelerometer while the wheels slip; the wheels may not run away from the car's real speed |
| **Crooked start** | the camera, also when it sees only one tape | wheels turned first, then slowly into the lane (`crooked_speed`). Turned by more than `crooked_look_deg`: it stops there for half a second, looks again and starts slowly. Then normal speed |

Everything is learned again in every run, in the first metres. Until then the car helps itself by
driving slower: when it is off its line or does not point where it should, it slows down to
`careful_speed` until it is back. A car without faults is not slowed down.

**Tested** (`tools/scenario_test.py`, on a laptop): 194 runs, 194 OK. No tape touched, no box hit.
Small, big and random mixes of all fourteen faults, both tasks, 0.3 to 3 m/s.

| 3 m/s on the slider | Task 1 | Task 2 |
|---|---|---|
| no fault | 4.3 s, at most 0.1 cm off the lane centre | 7.5 s, 0.9 cm |
| all faults, small | 8.3 s, 3.1 cm | 9.8 s, 3.1 cm |
| all faults, big | 15.5 s, 3.6 cm | 16.0 s, 1.6 cm |

### Calibrating the camera

It works without, but the first metre is more exact with it. Put the car exactly in the middle of
a lane, pointing straight along it, and press **Calibrate camera** (in the simulation the button puts
the car there by itself). What the camera sees then must be "in the middle and straight", so
whatever it measures instead is the error of its mounting. The values are taken off from then on.

On the real car, send the same message once after the camera was mounted:

```bash
ros2 topic pub --once /camera/calibrate std_msgs/Bool "{data: true}"     # false = forget it
```

With `camera_calibration_file: ~/.amr/camera.json` in the yaml file it is kept for the next days.

## How it works

### Lane detection: OpenCV feature extraction (`lane_detector`)

No training and no track sizes. The lane is the strongest pair of dark lines that meet at
the same vanishing point.

1. Down-scale, remove lens distortion (real camera only: Gazebo does not draw it), mask glare.
2. Black-hat morphology: how much darker each pixel is than the floor around it. Otsu's
   threshold on that gives the dark-feature mask.
3. Hough line segments, joined across glare gaps and refitted.
4. Each line is scored on thickness, darkness and length, relative to the best line in the same
   image. Tape is thicker, darker and longer than grout.
5. Pair two strong lines whose intersection lies on the horizon, and track the pair from frame to frame.
   The point on the horizon also gives the real tilt and lean of the camera (class `Horizon`).
6. Project the pair onto the floor using the camera height and those angles. This gives the lane offset,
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

An Extended Kalman Filter fuses the wheel encoders (speed) with the IMU gyro (heading) and
accelerometer (change of speed). State: [x, y, yaw, v, ω, accelerometer bias]. The gyro bias is
measured at start-up while the car stands still.

* The wheels' turn rate is used only when the gyro is silent: a smaller wheel makes it wrong.
* When the wheels say something else than the accelerometer (slip), the wheels are trusted less
  (`ekf_slip_gate`).

### Driving (`autonomous_driver`)

* **Lane line on the floor.** Each camera result moves a lane line that is fixed in the odom
  frame. The result is matched to where the car was when the image was taken. A small Kalman
  filter (`path_*`) decides how far the line moves: much at the start, little later, so one bad
  frame never reaches the steering. The following results are
  not used: a result halfway between two lanes, one turned more than 10° from the lane, and
  results while braking at the end of the tapes.
* **Steering in a lane: heading hold on the IMU.** The wanted heading is the lane direction,
  turned by at most 6° to bring the car back to the lane centre (1° for every ~1.7 cm off).
  The steering removes the heading error in `heading_time`. The gyro is smooth, so the car
  does not wobble. A car placed a little off or turned at the start is brought back by itself.
* **Slower when something is wrong.** A car that is off its line, or does not point along it, drives
  slower until it is back (`careful_*`).
* **Lane change (Task 2).** The obstacle detector remembers where every echo came from while the car
  drives on. Echoes from the same place on the floor are a box, single ones are ghosts: two that
  agree are usually enough. The car then drives an S curve whose curvature starts and ends at 0:
  `s = W (t − sin(2πt)/(2π))`. It is `lane_change_length` (2.4 m) long, or shorter when the box is seen
  late. The shortest one keeps the sideways acceleration below 85 % of the grip on μ = 0.6 and
  the steering within 75 % of its range. The S ends before the box. It is followed with curvature
  feed-forward (steered early for the servo) plus Pure Pursuit.
* **After both obstacles** (Task 2 has two), nothing is left to detect, so the car speeds up to
  `task2_final_speed` (3 m/s) for the finish.
  After going round a box, the ultrasonic is ignored until the car has passed it. Otherwise its
  corner, seen from the next lane, would look like a new box.
  Whatever stands behind the end of the tapes (a wall, a person) is ignored too.
* **Speed: PI on the encoder speed.** Acceleration and braking are limited to 2 m/s², the most the
  rear tyres give on the granite.
* **The end.** There is no finish line on the floor, only the end of the two tapes. The camera sees
  it coming (`/lane/tape_end`), or both tapes are gone from the picture. The car drives on until its
  front is `finish_overrun` (0.5 m) past it, so the whole car is out of the lane, and stands there.
* **States:** `IDLE → WAIT → FOLLOW ⇄ CHANGE → STOP → DONE`. `LOST` stops the car if the camera
  has not seen the lane for 1.5 m.

### Does the car see the box in time?

`tools/lane_change_planner.py` replays recorded ultrasonic scans through the worst-case HC-SR04
model 5000 times. The model includes dropouts that grow with distance and angle, ghost readings,
noise, and boxes turned 30°. It compares where 99.9 % of the runs have seen the box with the
distance the car needs: reaction time + the shortest S + a 10 cm margin.

| Speed | needed | box seen, sensor straight | 3° sideways | 5° sideways |
|---|---|---|---|---|
| 0.5 m/s | 1.66 m | 2.89 m | 2.80 m | 2.75 m |
| 1.0 m/s | 1.71 m | 2.34 m | 2.28 m | 2.05 m |
| **1.3 m/s** (`task2_search_speed`) | **1.74 m** | **2.12 m** | **2.07 m** | **1.73 m** |
| 1.5 m/s | 1.76 m | 1.90 m | 1.93 m | – |
| 1.7 m/s | 1.78 m | 1.88 m | 1.70 m | – |

(The worse of left and right.) Faster than 1.3 m/s a badly mounted sensor would be too late, so the
car keeps to 1.3 m/s until both boxes are passed, whatever the slider says. Most of the time the box
is seen much earlier, and the car then drives the longer, softer S.

### Motor control (`vehicle_controller`, C++)

Converts the bicycle command (`/velocity`, `/steering_angle`) into the wheel commands:

* front wheels: ideal Ackermann about the king-pins;
* rear wheels: an electronic differential for the two motors.

If no command arrives for 0.5 s, the car stops and straightens.

## Nodes and topics

The live ROS 2 graph (like rqt_graph), drawn with `python3 tools/ros_graph.py media/rqt_graph.png`
while the simulation runs (`rviz:=true`). The `/disturbance` and `/compensation` topics are left out:

![rqt_graph](media/rqt_graph.png)

| Node | Runs on | In | Out |
|---|---|---|---|
| `lane_detector` | robot | `/camera/image_raw`, `/odom/filtered`, `/camera/calibrate` | `/lane/measurement`, `/lane/offset`, `/lane/heading`, `/lane/valid`, `/lane/tape_end`, `/lane/camera_mount`, `/compensation/camera_tilt`, `/compensation/camera_roll`, `/camera/calibration`, `/lane/debug_image` |
| `obstacle_detector` | robot | `/ultrasonic/range`, `/odom/filtered` | `/obstacle/detected`, `/obstacle/distance` |
| `ekf_localization` | robot | `/odom/wheel`, `/imu/data_raw` | `/odom/filtered`, TF `odom → base_link` |
| `autonomous_driver` | robot | `/odom/filtered`, `/odom/wheel`, `/lane/measurement`, `/lane/valid`, `/lane/tape_end`, `/lane/camera_mount`, `/obstacle/distance`, `/task/start`, `/task/speeds` | `/velocity`, `/steering_angle`, `/driver/state`, `/compensation/steering_offset`, `/compensation/camera_yaw` |
| `vehicle_controller` | robot | `/velocity`, `/steering_angle` | wheel and steering commands (ros2_control) |
| `ultrasonic_sensor` | sim only | `/ultrasonic/scan` (Gazebo) | `/ultrasonic/range` (worst-case HC-SR04 model) |
| `imu_sensor` | sim only | `/imu/gazebo` | `/imu/data_raw` (with the vibration, if switched on) |
| `wheel_encoders` | robot (its odometry part) | `/joint_states` | `/wheel_encoders` (counts), `/odom/wheel` |
| `task_panel` | sim only | buttons, `/task/request`, `/disturbance/request`, sensor topics (live values) | `/task/start`, `/task/speeds`, `/disturbance/*`, `/camera/calibrate`, Gazebo `set_pose` / `create` / `remove`, `/gui/track` |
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
| Driving | `task1_speed`, `task2_speed`, `task2_final_speed`, `lane_change_controller`, `max_acceleration`, `speed_kp`, `speed_ki`, `heading_time`, `lane_return_distance`, `max_heading_correction_deg`, `pp_lookahead_*`, `task2_search_speed`, `finish_overrun` |
| Correcting faults | `steering_*`, `careful_*`, `crooked_*`, `path_*`, `finish_*`, `lane_*_error_deg`, `lane_max_tilt_deg`, `camera_calibration_*`, `ekf_slip_gate`, `ekf_use_accelerometer` |
| Lane change | `lane_change_length`, `lane_change_grip_use`, `lane_change_shift`, `lane_change_steering_use`, `lane_change_reaction_time`, `lane_change_margin`, `obstacle_size` |
| World | tape and lane sizes, `obstacle_type` (box / bag), `obstacle_1_x`, `obstacle_2_x`, `obstacle_yaw_deg`, floor texture, glare, lights, `floor_friction` |
| Disturbances | `disturbance_*`: default size of each switch, place and length of the friction patch |
| View | `camera_chase_back`, `camera_chase_up`, `camera_chase_gain` |

The masses, wheel torque and servo numbers are defaults until the real car is weighed and measured.

## Tools

```bash
python3 tools/record_ultrasonic.py      # (launch with autonomous:=false) drive at box 1, save the scans
python3 tools/lane_change_planner.py us_scans.json   # worst-case detection -> fastest safe
                                                     # task2_search_speed (option: sensor turned sideways)
python3 tools/ros_graph.py media/rqt_graph.png       # node / topic graph for the report
python3 tools/scenario_test.py --set full --out results.csv  # (simulation running) drives every mix of
                                                     # disturbances in both tasks and judges each run
python3 tools/scenario_test.py "2@0.5:servo_offset=3,crooked_start=-15"  # one mix: <task>[@speed]:<name>=<size>,...
python3 tools/scenario_test.py --calibrate "1:camera_yaw=10"  # presses Calibrate camera before the run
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
