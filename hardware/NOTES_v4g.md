# AMR car: robot code version v4g + everything found out in the simulation

For the Claude (or person) who puts this on the real car. Read this file first, then
`amr_ackermann_sim/README.md`. Date: 2026-12-22.

**Status: tested in Gazebo only. Nothing here has ever run on the real car.**

## 1. What is in this zip

| | |
|---|---|
| `amr_ackermann_sim/` | the whole ROS 2 package, version v4g. It replaces the folder with the same name completely |
| `code_changes.diff` | what changed in the code since git commit `b211357` (the version the hardware package was written for) |
| `NOTES.md` | this file |

The hardware package `amr_ackermann_hw` and the ESP32 firmware are **not** in here. Keep yours. They
were compared with this version (state of 21 Dec): every parameter they read still exists, and every
topic they send or receive has the same name and type.

The report has not been updated: Ahmed wants that only after the tries.

## 2. Putting it on the car

1. Keep a copy of the old `ros2_ws/src/amr_ackermann_sim`, then replace the folder with this one.
2. Add to `amr_ackermann_hw/config/hardware.yaml`:
   ```yaml
   camera_calibration_file: ~/.amr/camera.json   # keep the camera calibration after a restart
   ekf_use_accelerometer: false                  # for the first tries, see 5.1
   ```
3. `cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash`. Python scripts are
   installed as copies: build again after every edit.
4. `robot.launch.py` can stay as it is. It starts the same four nodes: `lane_detector`,
   `obstacle_detector`, `ekf_localization`, `autonomous_driver`. **Do not start** `imu_sensor`,
   `ultrasonic_sensor`, `wheel_encoders`, `vehicle_controller`, `task_panel`: these are for the
   simulation, `esp32_bridge` and `web_gui` do their work on the car.

Good to add to the hardware package:

* **Restart of the nodes.** The four driving nodes have no `respawn=True` in `robot.launch.py`. If
  `lane_detector` stops working, the driver stops the car after 1.5 m (`camera_lost_distance`), but
  nothing starts the node again. Add `respawn=True, respawn_delay=1.0` for `lane_detector`.
* **A "Calibrate camera" button in the web GUI.** It only has to send `/camera/calibrate`
  (`std_msgs/Bool`, true). Without a button:
  `ros2 topic pub --once /camera/calibrate std_msgs/Bool "{data: true}"` (false = forget it).
* **Show what the car has learned** in the web GUI (section 4). This is the best tool for finding
  mechanical faults.
* The old hardware README says 1.1 m/s for Task 2 and a stop 0.3 m past the finish. Now it is
  1.3 m/s and 0.5 m.

## 3. What is new since commit b211357

* The car finds its own faults while driving and corrects them, with the sensors of the real car only
  (gyro, accelerometer, encoders, camera, ultrasonic). Never with the true position from Gazebo.
* The finish is the end of the two tapes, there is no finish line on the floor. The car drives on
  until its front bumper is 0.5 m past it (`finish_overrun`).
* Task 2 drives at most 1.3 m/s (`task2_search_speed`) until both boxes are passed, whatever the slider
  says. Then `task2_final_speed`.
* The simulation has a switch for each of 14 faults, "Disable extras" and "Calibrate camera".

## 4. How each fault is found, and where to see it

| Fault | How it is noticed | Topic (radians) |
|---|---|---|
| wheels not straight at command 0, wrong steering ratio, play, slow servo | the gyro gives the real wheel angle: `atan(wheelbase * yaw rate / speed)`, compared with the commands (`SteeringModel` in `autonomous_driver.py`) | `/compensation/steering_offset` |
| camera turned left / right, late pictures | the lane comes out more and more to one side than the car really drives (`LanePath`, a small Kalman filter) | `/compensation/camera_yaw` |
| camera tilted or leaning | all tapes meet in one point on the horizon, and that point moves in a known way when the gyro says the car turns (`Horizon` in `lane_detector.py`) | `/compensation/camera_tilt`, `/compensation/camera_roll` |
| car put down crooked | the camera. Turned by more than 10 deg: it turns in, stops for half a second, looks again | `/driver/state` |
| slipping wheels | encoders against accelerometer (`ekf_localization.py`) | `/odom/filtered` against `/odom/wheel` |
| wheels of different size | the heading comes from the gyro, never from the wheels | |
| ultrasonic pointing sideways | cannot be noticed. The speed limit in Task 2 leaves room for it | |

Everything is learned again in every run, in the first metres. While something is wrong the car drives
slower by itself (`careful_*`), down to 0.5 m/s. **A car that drives slower than its slider is telling
you that something is not mounted well.** Look at the topics above.

## 5. Order of the first tries on the real car

Do the calibration of the hardware README first (servo centre, motor and encoder signs, encoder scale,
IMU axes, camera distortion). What the car corrects by itself is for the rest that remains, not instead
of a calibration.

1. **IMU.** Start the software when the car already stands still **on the track floor**. In the first
   second the EKF measures the bias of gyro and accelerometer. If the car stands on a box or is tilted
   then, part of gravity is taken as a bias that is wrong later (1 deg = 0.17 m/s2). So for the first
   tries use `ekf_use_accelerometer: false`; the speed then comes from the encoders only. Switch it on
   later and compare `/odom/filtered` with `/odom/wheel` at a steady speed: more than 0.1 m/s apart
   without slip = leave it off.
2. **Camera lens.** Gazebo does not draw lens distortion, so `camera_k1 ... p2` are 0 here. The real
   camera needs its own numbers (`calibrate_camera`), in `hardware.yaml`. Never tested in Gazebo.
3. **Camera mount.** Lens 18 cm above the floor, looking 24 deg down, about 1.5 cm ahead of the
   bumper. Then put the car exactly in the middle of a lane, straight, and calibrate once
   (section 2). Again whenever the camera was touched.
4. **Task 1 at 0.3 m/s**, record a log / rosbag with: `/odom/filtered`, `/odom/wheel`, `/imu/data_raw`,
   `/lane/measurement`, `/lane/valid`, `/lane/tape_end`, `/compensation/steering_offset`,
   `/compensation/camera_yaw`, `/compensation/camera_tilt`, `/compensation/camera_roll`,
   `/driver/state`, `/velocity`, `/steering_angle`, and some pictures.
5. Look at what it has learned. If the steering offset is the same in every run, write it into
   `steering_offset_start_deg`, or better correct the servo centre.
6. Then 0.5, 1.0 m/s and so on. Task 2 the same way, first with one box far away.
7. **Measure and set:** `max_acceleration` (2.0 is what the simulated floor gives), `steering_lags`
   (possible time constants of the servo, 0.12 to 0.24 s here), `floor_friction` (0.6, used for the lane
   change).

If something goes wrong, change one thing at a time and keep the logs.

## 6. Mistakes the simulation showed (all corrected in v4g)

These are worth knowing, because they can come back on the real car in another form.

* **The end of the tapes.** The distance from the wheels is wrong by more than 1 m over 10 m when
  wheels slip, vibrate or are a bit smaller. Once the car stopped 1.75 m too early. Now the camera
  decides, and an end seen from near (< 1.2 m) counts more than one from far away, where thin tape only
  seems to end.
* **A wall behind the end of the tapes was taken for a box** and the car changed lane a third time.
  Now everything behind the end of the tapes is ignored. Something beside the track, in front of the
  ultrasonic, would still be a box for the car: keep the track free.
* **Crooked start + late pictures.** While the car turns, late pictures are wrong. After a big turn
  the car now stops, waits for the last late pictures and looks again.
* **Camera leaning + late pictures.** The delay looked like a different lean of the camera. Now
  the delay is learned at the same time.
* **The lane detector stopped completely** during a run of an early test version. Not seen again in the 194
  runs of v4g, but see "Restart of the nodes" in section 2.
* **Steering learned wrongly.** The offset must not be learned while the wheels are at their stop, or
  at very low speed. A slow servo and a servo with play look almost the same: several possible servos
  are followed at once and the one that fits best is used.

## 7. Known limits

| | |
|---|---|
| camera turned left / right | up to about 12 deg without calibration, 15 deg with it |
| camera leaning to its side | up to about 15 deg (alone) |
| camera tilt | tested up to 5 deg |
| late pictures | up to 0.2 s with all other faults, 0.3 s alone. At 0.4 s it sometimes touches a tape |
| ultrasonic pointing sideways | up to about 6 deg. Further out the box sends the echo away: this is physics |
| box seen in time (1.3 m/s) | seen at 2.4 m or more in all speed tests, 1.74 m is needed |
| stop | 0.45 to 0.6 m past the tapes, up to 1 m with late pictures. Leave more than 1 m free |

**Still open in v4g:**

* The camera turned 5 deg **and** leaning 5 deg **and** pictures 0.2 s late, while the car is put down
  perfectly straight: it can touch a tape. The car speeds up before it knows that the camera is
  turned, and not the car.
* The same with all fourteen faults big but a straight start: about 1 of 10 runs in a fast, simplified
  simulation.
* Seen once: camera 15 deg turned, calibrated, Task 2: touched a tape.

A newer version (v4j) corrects these. It passed every run it had, but its test was stopped halfway, so
it is not in here. Ahmed can ask for it.

**Not tested in v4g on the laptop:** every fault alone, and all pairs of faults. (Every fault alone, small
and big, was fine in earlier versions.)

## 8. What the simulation cannot tell

* light, reflections and dirt of the real floor;
* whether the Raspberry Pi is fast enough. Watch the rate of `/lane/valid`: it should be near 30 Hz, a
  gap above 0.2 s is bad;
* lens distortion;
* the real servo, battery and motor under load, and the vibration of the real MPU6050;
* boxes made of soft material (bags give a weaker echo).

## 9. Test results of v4g (laptop, Gazebo)

194 of 194 runs OK: no tape touched, no box hit, exactly two lane changes in every Task 2.

| Set | Runs | OK | largest error Task 1 / Task 2 | nearest to a box |
|---|---|---|---|---|
| hardest mixes | 9 | 9 | 5.9 / 4.8 cm | 6.3 cm |
| all faults big, all directions | 40 | 40 | 5.1 / 4.7 cm | 4.7 cm |
| all speeds | 42 | 42 | 4.2 / 4.7 cm | 3.8 cm |
| random mixes | 80 | 80 | 3.2 / 4.2 cm | 7.0 cm |
| small and big mixed | 23 | 23 | 4.3 / 4.3 cm | 6.0 cm |

(Error = distance of the rear axle from the lane centre. A tape is touched at about 7.5 cm.)

Time in seconds for each speed on the slider:

| m/s | Task 1 no fault | all small | all big | Task 2 no fault | all small | all big |
|---|---|---|---|---|---|---|
| 0.3 | 33.6 | 34.3 | 37.1 | 27.7 | 28.2 | 31.6 |
| 0.6 | 16.9 | 17.9 | 21.0 | 14.6 | 15.3 | 20.7 |
| 1.0 | 10.3 | 11.9 | 16.7 | 9.3 | 11.0 | 16.3 |
| 1.5 | 7.1 | 9.5 | 15.8 | 7.5 | 10.4 | 14.4 |
| 2.0 | 5.5 | 7.9 | 18.1 | 7.5 | 10.5 | 17.4 |
| 2.5 | 4.8 | 8.4 | 15.4 | 7.5 | 10.0 | 18.9 |
| 3.0 | 4.3 | 8.3 | 15.5 | 7.5 | 9.8 | 16.0 |

The unpacked files of this zip were built and driven once more in Gazebo, with the main settings of
`hardware.yaml` (top speed 2.6 m/s, 0.712 mm per count) and `ekf_use_accelerometer: false`:

| Speed | no fault | 6 small faults (servo offset, play, camera tilted, turned, leaning, late) |
|---|---|---|
| Task 1, 0.3 m/s | OK, 33.7 s | |
| Task 1, 1.0 m/s | OK, 10.3 s, 0.1 cm | OK, 10.8 s, 2.7 cm |
| Task 1, slider 3.0 (2.6 driven) | OK, 4.6 s, 0.1 cm | |
| Task 2, 0.8 m/s | OK, 11.3 s, 0.4 cm | OK, 11.4 s, 2.7 cm |

`amr_ackermann_hw` itself (bridge, web GUI) was only compared with this code, not run with it.

Sizes of "small" and "big": top of `amr_ackermann_sim/tools/scenario_test.py`. With this tool every mix
can be driven again, for example `python3 tools/scenario_test.py "2@0.8:servo_offset=3,camera_yaw=4"`
while the simulation runs.

## 10. Rules of this project

* Ahmed commits and pushes himself. The repository stays private until the submission.
* No numbers in the code: everything is in `config/parameters.yaml` (real car: `hardware.yaml`).
* Corrections may use only what the real car can measure.
