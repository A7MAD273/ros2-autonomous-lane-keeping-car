# Final version: version 16, 24 December 2026, 02:09 (Cairo)

Version 16 = version 15 + one button on the web page, "Obstacle priority" (Task 2, used at the next start):

* **BOTH: Ultrasonic AND Camera** (normal, and again after every start of the car): as in version 15. What the
  ultrasonic hears is no obstacle if the camera sees both tapes go on behind it.
* **ULTRASONIC first**: for small obstacles, which do not hide the tapes (narrower than about 26 cm). If the ultrasonic is
  sure, the camera cannot say no. Sure = heard at least twice at the same place from beyond the slider "Obstacle sure
  from" (normal 1.10 m), and there in at least 5 of the last 8 readings. With 1.10 m the obstacle should be 2 m or more
  ahead at the start.

The slider now goes down to 0.20 m (before: 0.40 m). It is still 1.10 m after every start of the car. The lower it is, the
sooner something else that is heard from near is taken for an obstacle: leave it at 1.10 m on the 10 m track.

The last card of the page has a "Shut down" button for the Raspberry Pi. It asks to type `shutdown` first and refuses while a
run is on. It needs the passwordless sudo of the user that runs the car's program.

Tested in the simulation only: with the button off 28 runs gave exactly the same commands as version 15. With it on,
boxes 10, 18 and 22 cm wide on the 10 m track were passed in 24 of 24 runs, and the recorded echoes of the real runs gave
no wrong lane change. Weak point when it is on: something standing right beside the lane can cause a wrong lane change
(6 of 16 runs with a wide sound cone, 2 of 16 with the button off).

First runs on the real car, at home, 24 December, 01:50, button on and slider at 0.4 to 0.5 m: 6 of 6 changed lane on an echo
from something nearer than the box (one of them had no box at all). With the button off the narrow box itself was only heard from
0.5 m. So the button has not been proven on the real car. Not yet driven with 1.10 m on the 10 m track.

## Version 15, 23 December 2026, 17:08 (Cairo)

Version 15 = version 14 + one slider on the web page, "Obstacle sure from" (0.4 to 1.3 m, normal 1.10 m). It sets
from how far an obstacle must have been heard to be sure (Task 2, used at the next start). Nothing else changed: with
the slider at 1.10 m the simulated runs are the same as with version 14. It is not stored, so after every start of the
car it is 1.10 m again. Use a lower value only for near obstacles on the short home track, about 0.3 m less than the
distance of the obstacle. Not yet driven on the real car when this was written.

## Version 14, frozen on 23 December 2026, 00:53 (Cairo)

Version 14 = simulation v4g + our changes for the real car. It was installed at 00:47. The last runs were
Task 1 at 00:49 and Task 2 at 00:51.

## Identical to the car

The programs and settings files in `esp32/` and `amr_ackermann_hw/` and the robot nodes of `amr_ackermann_sim/` were
compared with the car by SHA-256 in the night of 23 December. The ones that changed during the project:

| File | SHA-256 starts with |
|---|---|
| `amr_ackermann_sim/scripts/autonomous_driver.py` | `97c28c43` (version 15: `d4447f10`) |
| `amr_ackermann_sim/config/parameters.yaml` | `4022d463` |
| `amr_ackermann_sim/scripts/lane_detector.py` | `f2b74a49` |
| `amr_ackermann_sim/scripts/obstacle_detector.py` | `7c86f760` |
| `amr_ackermann_sim/scripts/ekf_localization.py` | `b1de1d09` |
| `amr_ackermann_hw/config/hardware.yaml` | `d7c8a3c1` |
| `amr_ackermann_hw/amr_ackermann_hw/esp32_bridge.py` | `138daa11` |
| `amr_ackermann_hw/amr_ackermann_hw/web_gui.py` | `f3ce2950` (version 15: `08d963b3`) |
| `amr_ackermann_hw/web/index.html` | `dfef3c73` (version 15: `6822b3a3`) |
| `esp32/amr_esp32/amr_esp32.ino` | `2042f499` |

* The firmware is the source of the program that was flashed on 22 December, 01:16. The chip itself was not read back.
* `README.md`, `WIRING.md` and this file were updated for this folder only.
* `setup_hotspot.sh` was not compared with the car. The copy here has no default Wi-Fi password: give your own when you run it.

`saved_on_the_car/` holds what the car keeps outside the code: `calibration.yaml` (motors, encoders, servo; it wins
over `hardware.yaml`) and `camera.json` (camera calibration) belong into `~/.amr/`, `amr-robot.service` into
`/etc/systemd/system/`. If the camera or the servo horn is moved, calibrate again in the web page.

## Main settings of the final version (`hardware.yaml`)

| Setting | Value | Meaning |
|---|---|---|
| `max_velocity` | 2.4 m/s | end of the speed sliders |
| `obstacle_pass_speed`, `obstacle_braking` | 1.0 m/s, 2.0 m/s² | brakes to this speed for an obstacle |
| `obstacle_detection_range`, `obstacle_driver_range` | 3.0 m, 1.33 m | brakes for echoes up to 3 m, changes lane only for nearer than 1.33 m |
| `obstacle_steady_hits` | 5 | of the last 8 readings must hit the same place |
| `obstacle_behind_count` | 2 | echoes from behind a place cancel it |
| `obstacle_stop_distance` | 0.35 m | first seen nearer than this: stop |
| `lane_change_lead`, `lane_change_extra` | true, 0.03 m | steers early for the servo delay, ends 3 cm past the lane centre |
| `finish_run_on`, `finish_room` | 1.0 s, 1.6 m | full speed over the finish, stands about this far behind it |
| `careful_error_start / full / speed` | 0.055 m / 0.11 m / 1.0 m/s | slows down only when this far off the lane centre |
| `steering_offset_drift_deg` | 0.2 °/s | the learned steering correction changes slowly (less drift) |
| `steering_lags`, `steering_plays_deg` | 0.03 to 0.12 s, 0 to 4.5° | delay and free play the car chooses from |

## Other folders

* `runs/all_runs.csv`: 152 runs from 21 to 23 December, read from the car's logs. The last 4 were driven at home after
  the freeze. Empty = not known. `side_max_cm` is the raw camera value with single bad pictures in it, `side_p95_cm`
  is the fairer number. "finish" means that the car stopped by itself, also when that was too early. The version names
  come from the times of the backups. "step 9" is the state of 20:30 to 21:06; the lane detector that we also called
  step 9 was never installed. The raw logs of all runs are in a separate archive on the car
  (`~/code/final_export_20261223/amr_runs_20261223.tar.gz`).

* `history/`: the patches of versions 12, 13b, 14, 15 and 16, and the recorded echoes used to test the obstacle rules.
* `test_tools/`: the car model and the test scripts. They were written for our test computer, so the paths
  in them have to be adapted.
