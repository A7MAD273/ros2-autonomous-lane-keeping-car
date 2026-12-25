# MCT443s AMR: real car (Raspberry Pi 5 + ESP32)

This is the hardware stage of the project (sections 6 and 3 of the project description). The car runs **the same ROS 2 nodes as the simulation**, on the same topics, with the same `parameters.yaml`. Only the parts Gazebo stood in for are replaced by real hardware drivers.

**This is the final version (version 14, frozen on 23 December 2026). Read [VERSION.md](VERSION.md) first:** it lists the file check and the main settings.

```
code/
├── README.md                 this file
├── VERSION.md                final version: file check and main settings
├── NOTES_v4g.md              notes of the simulation version the car software is based on
├── WIRING.md                 pin map, ECHO divider, power, grounds
├── esp32/amr_esp32/          ESP32 firmware (Arduino IDE, esp32 core 3.3.x)
│   ├── amr_esp32.ino           motors + speed PI, encoders (PCNT), servo, MPU6050, HC-SR04
│   ├── pins.h                  pin map
│   └── protocol.h              serial protocol (COBS + CRC-16)
└── ros2_ws/src/
    ├── amr_ackermann_sim/    the simulation package, v4g. Its robot nodes run on the car, with our changes for the real floor
    └── amr_ackermann_hw/     real-car package
        ├── amr_ackermann_hw/esp32_bridge.py     ROS 2 <-> ESP32 (replaces Gazebo, vehicle_controller, wheel_encoders)
        ├── amr_ackermann_hw/web_gui.py          web GUI node (replaces the sim's task panel)
        ├── amr_ackermann_hw/calibrate_camera.py camera calibration for the lane detector
        ├── amr_ackermann_hw/protocol.py         serial protocol, Python side
        ├── web/index.html                       the GUI page
        ├── config/hardware.yaml                 real-car values + hardware settings
        ├── launch/robot.launch.py               everything on the Pi
        └── scripts/                             setup_pi.sh, setup_hotspot.sh, install_autostart.sh
```

## System architecture (ROS 2 nodes and topics)

```
 Pi Camera ─► camera_ros ──/camera/image_raw──► lane_detector ──/lane/measurement──┐
                                                                                    ▼
 ESP32 ◄─USB─► esp32_bridge ──/ultrasonic/range──► obstacle_detector ─/obstacle/distance─► autonomous_driver
   │              │  ──/imu/data_raw, /odom/wheel──► ekf_localization ──/odom/filtered──►        │
   │              ◄────────────── /velocity, /steering_angle ───────────────────────────────────┘
   │              ◄── /hw/mode, /manual/cmd, /hw/test, /hw/config_update ── web_gui ──/task/start, /task/speeds──► driver
   └─ BTS7960 x2 + motors/encoders, MG996R, MPU6050, HC-SR04
```

| Node | Package | Same as in the simulation? |
|---|---|---|
| `lane_detector`, `obstacle_detector`, `ekf_localization`, `autonomous_driver` | amr_ackermann_sim | **same method and topics.** `ekf_localization` as in v4g; the other three have additions for the real floor, sensor and servo |
| `camera_node` (camera_ros) | camera_ros | replaces the Gazebo camera |
| `esp32_bridge` | amr_ackermann_hw | replaces `vehicle_controller` (same Ackermann and electronic-differential formulas), `wheel_encoders` (same odometry formulas), and the Gazebo IMU and ultrasonic |
| `web_gui` | amr_ackermann_hw | replaces `task_panel`, sending the same `/task/start` and `/task/speeds` |

**What runs on the ESP32 and why.** These jobs need exact timing that Linux can't guarantee.

| Job | How |
|---|---|
| Encoder counting | hardware pulse counter (PCNT), zero CPU |
| Wheel speed PI | 200 Hz, core 1 |
| Servo PWM | MCPWM, so that a steering change never stops the control loop |
| IMU reading | 100 Hz over I2C with a timeout, core 0 |
| Ultrasonic timing | interrupt, no `pulseIn()` |

Safety: if the Pi sends no command for 0.3 s, the ESP32 brakes and centres the steering. A hardware watchdog restarts the ESP32 if any task hangs.

## 1. ESP32 firmware

1. Arduino IDE → Boards Manager: **esp32 by Espressif Systems 3.3.x** (tested to compile and link with 3.3.5).
2. Open `esp32/amr_esp32/amr_esp32.ino`. Board: **ESP32 Dev Module**. Upload.
3. No libraries are needed. Nothing has to be edited: the Pi sends every calibration number at connect. Until then the motors stay disabled.

## 2. Raspberry Pi 5 (Ubuntu 24.04)

Copy this `hardware` folder to the Pi as `~/code`. Then, with internet:

```bash
bash ~/code/ros2_ws/src/amr_ackermann_hw/scripts/setup_pi.sh      # ROS 2 Jazzy, camera, build (~30 min)
sudo reboot
cam -l                                                             # must list the ov5647 camera
bash ~/code/ros2_ws/src/amr_ackermann_hw/scripts/setup_hotspot.sh <password>  # Wi-Fi "AMR-CAR", choose your own password (8+ characters)
bash ~/code/ros2_ws/src/amr_ackermann_hw/scripts/install_autostart.sh   # optional: start at boot
```

Run the car by hand (if autostart is not installed):

```bash
ros2 launch amr_ackermann_hw robot.launch.py              # everything
ros2 launch amr_ackermann_hw robot.launch.py camera:=false autonomous:=false   # bench test of the ESP32 only
```

Connect your laptop or phone to **AMR-CAR** and open **http://10.42.0.1:8080**.

> Keep the car **still for 2 s after the software starts**: the EKF measures the gyro bias then, just as in the simulation.

## 3. First bring-up: calibration order (GUI → Calibration)

Do this with the **wheels off the ground** until step 5.

1. **Links:** the top bar must show ESP32 ~100 Hz, IMU, Camera ~30 fps.
2. **Servo:** press *Enter test mode*, then *Straight*. Move *Centre* until the front wheels are straight. Press *Full left*: the inner (left) wheel must reach 25°. Change *us/deg* until it does. If it turns right instead, make us/deg negative.
3. **Motors:** *Hold to run* with left and right duty at +0.25. Both wheels must turn **forward**; if one doesn't, flip its *motor* sign. Its count must go **up**; if it goes down, flip its *enc* sign.
4. **Encoder scale:** *Zero counts*, then turn one rear wheel exactly one turn by hand. Then set m/count = 0.267 / counts. More exact: push the car 1 m on the floor and set m/count = 1 / counts. This car: 2300 counts per metre, so 0.000435.
5. **IMU:** turn the car left by hand. *Yaw rate* must be positive. If it isn't, fix the *front* and *left* axes.
6. **Save calibration.** It is kept in `~/.amr/calibration.yaml` and sent to the ESP32 at every start.
7. **Speed PI:** in *Manual mode* on the floor, drive and watch the speed plot (blue = target, green = measured). Raise kp if green lags. Lower it if green oscillates.
8. **Camera:** mount it at 0.18 m height and 24° tilt, like the simulation. Then print a chessboard (10 × 7 squares) and run `ros2 run amr_ackermann_hw calibrate_camera --ros-args -p cols:=9 -p rows:=6`. Copy the printed lines into `config/hardware.yaml` and run `colcon build` again. Check with the *What the computer sees* view on the track.

## 4. Running the tasks

1. Put the car behind the start line (Task 2: in the right lane).
2. Press **Start Task 1** or **Start Task 2**. *Record log* first if you want a CSV for the report; logs download from the GUI.
3. The GUI shows the driver state (`WAIT → FOLLOW ⇄ CHANGE → STOP → DONE`), the run time, the map with the confirmed obstacles, and the live camera / lane view.
4. **E-STOP** (button or space bar) brakes at once. *Stop* asks the driver to stop.

Both speed sliders start at 0.3 m/s after every boot. The best runs were driven with 2.4 (the car reaches about 2.2 m/s with a full battery). In Task 2 the car brakes to 1.0 m/s for an obstacle by itself. "Obstacle sure from" stays at 1.10 m; lower it only for near obstacles on the home track. "Obstacle priority" stays at BOTH; ULTRASONIC first is only for small obstacles (see `VERSION.md`).

Choose the track **College 10 m** in the GUI before a run on the real track. The car crosses the end of the tapes at full speed and stands less than 2 m behind it, so keep 3 m free there. Press STOP before plugging in any cable.

## Parameters

- `amr_ackermann_sim/config/parameters.yaml`: every number shared with the simulation (geometry, camera pose, lane detector, EKF, driver, lane change).
- `amr_ackermann_hw/config/hardware.yaml`: loaded second. It replaces the few values that differ on the real car (encoder 0.435 mm/count, max speed 2.4 m/s, start speeds, steering, obstacle and finish rules) and adds the hardware settings.
- `~/.amr/calibration.yaml`: written by the GUI *Save* button. It wins over `hardware.yaml`.

## How it was checked

- On the real 10 m track, 22 and 23 December 2026: best times 5.24 s (Task 1) and 8.10 s (Task 2) to the end of the tapes, both with version 13b. Version 14, the final one, has one run per task: 5.9 s and 8.7 s with a weak battery, both lane changes correct. Times are from the car's own log.
- Before every install the new version drove both tasks in a model of the car (`test_tools/`), and the complete Pi software ran on ROS 2 Jazzy against a simulated ESP32.
- The serial protocol was cross-checked: frames built in C decode in Python and the other way round, and COBS was fuzz-tested.
