# amr_ackermann_sim

![Task 2: the car goes round the first obstacle and starts the lane change for the second](media/demo.gif)

[▶ Full video](media/demo.mp4)

Gazebo Harmonic + ROS 2 Jazzy simulation of the MCT443s Ackermann-steered AMR, following the
structure of [gazebo_ackermann_steering_vehicle](https://github.com/lucasmazzetto/gazebo_ackermann_steering_vehicle).
Scope: the car (geometry, mass, rear-wheel drive, servo steering), its Ackermann motion control,
the course environment for Task 1 and Task 2, and keyboard teleop. No sensors.

## Requirements (Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic)

These packages are all needed; the build or launch fails without them:

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-robot-state-publisher ros-jazzy-xacro ros-jazzy-ros2controlcli
```

## Build

Keep the package inside a workspace `src` folder (do not build from your home folder, colcon
would scan everything under it):

```bash
mkdir -p ~/amr_ws/src
cp -r amr_ackermann_sim ~/amr_ws/src/
cd ~/amr_ws
source /opt/ros/jazzy/setup.bash
colcon build
```

## Run

Terminal 1, simulation:

```bash
source /opt/ros/jazzy/setup.bash && source ~/amr_ws/install/setup.bash
ros2 launch amr_ackermann_sim vehicle.launch.py          # car at the Task 2 start (right lane)
ros2 launch amr_ackermann_sim vehicle.launch.py task:=1  # car at the Task 1 start
```

Terminal 2, keyboard control (must be its own terminal, it reads the keyboard):

```bash
source /opt/ros/jazzy/setup.bash && source ~/amr_ws/install/setup.bash
ros2 run amr_ackermann_sim keyboard_teleop
```

| Key | Action |
|---|---|
| `w` / `s` or Up / Down | speed +/- 0.1 m/s, max 5 m/s (negative = reverse) |
| `a` / `d` or Left / Right | steer left / right by 0.5 deg (always comes back to exactly 0) |
| `space` | stop |
| `c` | centre the steering |
| `x` | stop and centre |
| `q` | quit (the car stops) |

The letter keys work with the English or the Arabic keyboard layout (same physical keys).
Click inside the teleop terminal so it has keyboard focus.

Other launch arguments: `headless:=true` (no Gazebo GUI), `world:=/path/to/other.sdf`.

## How it works

```
keyboard_teleop --/velocity [m/s], /steering_angle [rad]--> vehicle_controller
vehicle_controller --/forward_velocity_controller/commands [rad/s]--> rear wheels (ros2_control, velocity)
vehicle_controller --/forward_position_controller/commands [rad]---> front steering (ros2_control, position)
```

`vehicle_controller` takes a bicycle-model command (speed of the rear-axle centre and a centre
steering angle, positive = left) and computes:

* **Front wheels, ideal Ackermann about the king-pins:** R = L / tan(delta),
  delta_in = atan(L / (R - T_kp/2)), delta_out = atan(L / (R + T_kp/2)).
* **Rear wheels, electronic differential (two motors):** v_in = omega (R - T/2), v_out = omega (R + T/2), omega = v / R.
* **Steering limit:** +-25 deg applies to each wheel. The inner wheel reaches 25 deg at a centre
  angle of about 22 deg (outer wheel about 19.5 deg), so the centre command is clamped there.
  Minimum turning radius of the rear-axle centre is about 0.65 m.
* **Safety timeout:** if no command arrives for 0.5 s the car stops and straightens.

## Model (config/parameters.yaml)

**`config/parameters.yaml` is the only file with numbers in it.** The car model
(`model/vehicle.xacro` loads it with `xacro.load_yaml`), the launch file (start pose) and every
node (vehicle_controller, keyboard_teleop, sensors, lane and obstacle detection, EKF) read it.
The code has no default values: a missing entry stops the node with a clear message.
To change the car, edit the file and launch again (with `--symlink-install` no rebuild is
needed; without it, rebuild first).

`base_link` is the centre of the rear axle at axle height; x forward, y left.

| Parameter | Value | Source |
|---|---|---|
| Wheelbase L | 0.26 m | design table |
| Track width T | 0.21 m | design table |
| King-pin spacing T_kp | 0.175 m (scrub s = 1.75 cm) | design table |
| Overall length | 0.34 m (o_f = 5 cm, o_r = 3 cm) | design table |
| Wheel diameter | 85 mm front and rear | design table |
| Wheel width | 4 cm, so overall width = 0.25 m | derived from W_v and T |
| Max steering angle | +-25 deg per wheel | design table |
| Chassis | single plate 0.34 x 0.13 x 0.04 m | simplified |
| Chassis mass | 1.5 kg | **default, please confirm** |
| Wheel mass | 0.06 kg each | **default, please confirm** |
| Max speed | 5.0 m/s | requested |
| Max rear wheel torque | 0.4 N m per wheel | **default, please confirm** |
| Steering servo | 5 rad/s, 1 N m | **default, please confirm** |
| Tyre friction | mu = 1.0 | default |

Simplifications:

* **Steering-arm angle beta (18.6 deg) is not modelled.** The physical trapezoid linkage only
  approximates Ackermann; in simulation each front wheel is commanded directly to its exact
  Ackermann angle, which is what the linkage is designed to achieve (tan beta = (T_kp/2)/L
  gives exactly 18.6 deg).
* **The 2.4:1 belt step-up is not modelled.** The rear wheels take a wheel-speed command with a
  torque limit, so only the wheel-side numbers (max speed, max wheel torque) matter.

## Test hall (default world, built from config/parameters.yaml)

The default world is an indoor hall like the real test floor: polished granite tiles (texture
cut from a photo of the real floor, 40 cm), darker grout, dirt patches, granite wall panels,
a white tiled ceiling with square LED panels, wooden doors, a lift, exit signs. Floor glare is
made stronger than in the real hall on purpose, and one grout line runs right beside the
Task 2 centre tape (worst case for lane detection). `worlds/hall_world.py` builds it at every
launch into `~/.cache/amr_ackermann_sim/hall/` from the "Test hall" section of
`config/parameters.yaml` (tile size, grout, dirt, glare, lights, friction, hall size...).
The old outdoor course is still there: `world:=<package share>/worlds/track.sdf`.

## Environment (worlds/track.sdf, old outdoor course)

Driving direction is +x. Both tracks start at x = 0 and end at x = 10 m.

* Asphalt area (24 x 12 m, speckled texture `worlds/textures/asphalt.png`) around the course,
  enclosed by low red/white barriers WITH collision, so the car cannot leave it.
* White start line + START arch at x = 0, chequered finish line + FINISH arch and chequered flags
  at x = 10 (arch posts sit outside the lanes and have collision).
* Basketball hoop at each end of the asphalt (pole and base collide), green grass outside, a sky
  dome, simple spectator stands with pennant flags along both long sides and simple trees. All decoration is built from
  plain shapes, visual only (no collision), grouped in a few models so it stays light on the CPU.
* The Gazebo grid is turned off (`<grid>false</grid>` in the world `<scene>`, and the world
  defines its own `<gui>` block without the Grid plugin).
* Lanes marked with black electrical tape, 19 mm wide, visual only (real tape is ~0.13 mm thick and
  does not affect the wheels). Lane width is 40 cm clear between the tape edges.
* **Task 1:** single straight lane, 40 cm x 10 m, centred on y = 2.0.
* **Task 2:** straight two-lane road, 2 x 40 cm x 10 m, centre tape on y = 0.
  Right lane centre y = -0.2095 (start lane), left lane centre y = +0.2095.
* **Obstacle 1:** cardboard box in the right lane, centred 4 m from the start.
* **Obstacle 2:** cardboard box in the left lane, centred 8 m from the start.
  Boxes are 30 cm cubes, 0.5 kg, free to be pushed (assumed size, the brief does not give one).

The car spawns just behind the start line (front bumper 3 cm before it), centred in the lane.
Start line (x = 0) to finish line (x = 10) is 10 m; the obstacles are 4 m and 8 m after the start line.

## Troubleshooting: teleop shows values but the car does not move

1. Most common cause: a Gazebo from an earlier run is still running in the background
   (closing the window or Ctrl+C does not always stop `gz sim server`). The robot is then
   spawned into the old Gazebo and the new one never gets it. The launch file now refuses to
   start in that case. Close it and launch again:
   ```bash
   pkill -f "gz sim"
   ```
2. Check the controllers (with the simulation running; needs `ros-jazzy-ros2controlcli`):
   ```bash
   ros2 control list_controllers
   ```
   `joint_state_broadcaster`, `forward_velocity_controller` and `forward_position_controller`
   must all be `active`. If the command hangs or the list is empty, Gazebo did not load
   `gz_ros2_control`: install `ros-jazzy-gz-ros2-control`, close every Gazebo window
   (`pkill -f "gz sim"`), open a new terminal and launch again.
3. The launch terminal prints `Receiving commands on /velocity and /steering_angle.` once the
   teleop is connected, and warns every 5 s if the controllers are not running.
4. Both terminals must source the same workspace (`source ~/amr_ws/install/setup.bash`) and use
   the same `ROS_DOMAIN_ID`.

## Sensors, perception and localization (sections 5.2 - 5.4)

All start with `vehicle.launch.py`.

| Part | Simulation | ROS 2 topic |
|---|---|---|
| Camera | 640 x 480, 54 x 41 deg FOV, 30 Hz, OV5647 noise + lens distortion; on an arm 1.5 cm ahead of the bumper, lens 18 cm above the ground, tilted 24 deg down (use the same on the real car) | `/camera/image_raw`, `/camera/camera_info` |
| IMU (MPU6050) | 100 Hz, gyro noise 0.0009 rad/s + bias, accel noise 0.04 m/s^2 + bias | `/imu/data_raw` |
| Ultrasonic (HC-SR04) | 15 deg cone (9 rays), 0.02 - 4 m, 16 Hz, on the front bumper | `/ultrasonic/scan` -> `/ultrasonic/range` |
| Wheel encoders | rear wheels, 0.7 mm per count (381 counts/turn) | `/wheel_encoders` |
| Lane detection (OpenCV) | dark tape mask, inverse perspective, line fit per side | `/lane/offset` [m, + = lane centre left], `/lane/heading` [rad], `/lane/valid`, `/lane/debug_image` |
| Obstacle detection | ultrasonic, median of 3, confirmed over 3 readings | `/obstacle/detected`, `/obstacle/distance` |
| Wheel odometry | dead reckoning from the encoder counts | `/odom/wheel` |
| IMU + odometry fusion | Extended Kalman Filter, state [x, y, yaw, v, w] | `/odom/filtered`, TF `odom -> base_link` |
| Ground truth (check only) | Gazebo pose | `/ground_truth/odom` |

See what the lane detector finds:

```bash
ros2 run rqt_image_view rqt_image_view /lane/debug_image
```

## Autonomous driving (5.5) and architecture (5.6)

```bash
ros2 launch amr_ackermann_sim vehicle.launch.py                      # + "AMR tasks" window
ros2 launch amr_ackermann_sim vehicle.launch.py autonomous:=false   # drive it yourself (keyboard_teleop)
```

The "AMR tasks" window (`scripts/task_panel.py`) has a speed slider for each task (starting at
`task1_speed` / `task2_speed`), **Start Task 1**, **Start Task 2** and **Stop**. Above
`task2_speed` the window warns that the ultrasonic may see the obstacle too late. Its **Camera: Chase / Free** buttons switch the Gazebo view between a camera
`camera_chase_back` behind and `camera_chase_up` above the car that turns with it, and the
normal free camera (Gazebo's CameraTracking plugin, topic `/gui/track`).

**Node load panel** (top centre of the Gazebo window, `scripts/node_monitor.py`): CPU (% of
one core) and memory of every node, once a second, split into the nodes that will run on the
robot and the simulation-only ones. Every Python node here gets the 1 kHz simulation clock
(`/clock`), which costs it ~30 % of a core on its own; the robot has no `/clock`, so the
"on robot" column leaves that out (measured on the monitor itself, which does nothing else).
Example: `docs/node_load_example.png`. Start (any time, also after a run): the car brakes, is put back before the start line
of that task, and the run starts again (no relaunch). Without the window:
`ros2 topic pub --once /task/request std_msgs/Int32 "{data: 1}"` (0 = stop).
The car itself only listens to `/task/start` (1, 2, 0 = stop), like a start button on the real car.

`scripts/autonomous_driver.py` (all numbers in config/parameters.yaml):
* **Lane path**: every camera result becomes a lane line fixed on the floor (odom frame, using the
  EKF pose at the time the image was taken). A result halfway between two lanes is not used.
  The car follows that line, so it keeps driving on the EKF when the camera loses the lane
  (and during lane changes, when the camera is ignored).
* **Steering in a lane** = **heading hold on the IMU** (EKF yaw): steering for a yaw rate of
  heading error / `heading_time`. The wanted heading is the lane direction turned by at most
  `max_heading_correction_deg` to come back to the lane centre over `lane_return_distance`
  (1 deg per ~2.6 cm off). The camera only moves the lane line slowly, so its frame-to-frame
  noise never reaches the steering, and a car placed a little off or turned at the start is
  brought back by itself.
* **Steering in a lane change** = feed-forward of the S curve's curvature (steered
  `steering_delay` early for the servo) + **Pure Pursuit** for the remaining error, look-ahead
  = 0.9 s x speed (0.4..1.2 m).
* **PI speed** on the encoder speed; acceleration and braking limited to the no-slip value
  (`max_acceleration`, measured: the most the rear tyres give on the granite).
* **Lane change** (Task 2): an S whose curvature starts and ends at 0
  (s = W (t - sin(2 pi t)/(2 pi))), so the steering never jumps and the car leaves it straight
  in the middle of the next lane. Its length and start distance are computed for the speed
  driven (`plan_lane_change`). `task2_speed` comes from `tools/lane_change_planner.py`, which
  replays real ultrasonic scans (`tools/record_ultrasonic.py`) through the worst-case HC-SR04
  model: at 1.1 m/s the angled box is confirmed by 99 % of runs 1.72 m ahead, and the whole S
  (1.51 m: no slip on mu 0.6, using at most 75 % of the steering) ends before the box.
  After the S the car keeps following the lane line of the new lane (camera + EKF).
* States: WAIT -> FOLLOW -> CHANGE -> FOLLOW ... -> STOP (or LOST if the camera is gone 1.5 m).

Node/topic graph: `docs/architecture.png` (source `docs/architecture.dot`).

## Demo

[▶ Watch the demo video](media/demo.mp4)
