# 5.4 Hardware Issues and Challenges

This page lists the issues met while bringing the controllers onto the car, in the order they appeared. For each: what the problem was, how it showed on the hardware, its cause, and the solution. All issues are resolved.

| # | Issue | Status |
|---|---|---|
| 1 | Launch failed: package `particle_filter` not found | Resolved |
| 2 | The car started driving again after the run had finished | Resolved |
| 3 | Test area too small for the planned paths and speeds | Resolved |
| 4 | LQG estimates offset from the measurements on the bench | Explained (test artefact) |
| 5 | LQG unstable on the ground: steering switching between its limits | Resolved |
| 6 | The car did not drive reliably at 0.5 m/s on carpet | Resolved (speed dropped) |
| 7 | The car left the figure-8 although the logged error was small | Resolved |
| 8 | VESC driver warning: servo command below the minimum, clipped | Resolved |
| 9 | Repeating an experiment would overwrite its results | Resolved |
| 10 | Right turns limited to 0.263 rad, left/right steering asymmetry | Resolved (recalibration) |

## Issue 1: `particle_filter` not found

- **Issue.** The first hardware launch file took the car's pose from the F1TENTH particle filter (map-based localization).
- **Observed.** The launch stopped immediately with `package 'particle_filter' not found`.
- **Cause.** The particle filter is not part of the `f1tenth_system` driver stack. It is a separate package that needs `range_libc` and a map of the test area.
- **Solution.** The test paths are placed relative to the car's start pose (`path_relative:=true`), so no map is needed: the node uses the VESC odometry `/odom` (frame `odom`) and its own dead reckoning ([Section 5.1](05_1_platform_setup.md#odometry-and-heading)). Map-based localization remains an option for longer runs.

## Issue 2: The car started again after the run

- **Issue.** After reaching the end of the path, the test node did not stay stopped.
- **Observed.** On the bench, at the end of the run the car stopped briefly and then started driving again.
- **Cause.** The end-of-path check was evaluated again at every control step and not latched: while the car came to a stop, the closest point on the path moved back below the end threshold, so the node resumed tracking.
- **Solution.** Each launch is now a single run with explicit phases (waiting → settling → running → stopping → done). Once the run is complete the node only sends zero commands, saves the results (data CSV, plots, summary) and exits, and the launch file shuts down with it.

## Issue 3: Limited test space

- **Issue.** The test area is a few metres wide, and the first test plan used 1.5–2 m paths and speeds up to 7 m/s.
- **Observed.** The larger paths did not fit; in simulation the 1.0 m paths at 5 and 7 m/s were not trackable (errors of 0.7–4 m, steering saturated).
- **Cause.** A circle of radius $R$ needs about $(2R+1)$ m square; the lateral acceleration $v^2/R$ exceeds the tire grip (about 1 g) above about 3 m/s on a 1 m radius, and 5–7 m/s cannot be reached from standstill within one loop.
- **Solution.** Path generator with configurable sizes (`paths/generate_path.py`), 1.0 m circle and figure-8 for the campaign, speeds 1.0–2.0 m/s ([Section 5.3](05_3_experiments_results.md)), with separate start marks and scripts for the circle and the figure-8.

## Issue 4: LQG estimates offset on the bench

- **Issue.** In bench tests (car on a stand, wheels in the air), the LQG's estimated states were offset from the odometry, even at 0.5 m/s.
- **Observed.** Constant offsets between estimated and measured $e_1$, $e_2$, and an $\dot e_2$ innovation that stayed near −0.45 rad/s instead of averaging zero (`_estimation.png`).
- **Cause.** On the stand the two sensors contradict each other. The wheel odometry "drives" the circle (it integrates the wheel speed and the commanded steering), while the gyro measures that the car does not rotate, so $\dot e_2 = r_{IMU} - \kappa v_x = -0.5$ rad/s. No car motion satisfies both, and the Kalman filter settles on a compromise. Tuning cannot fix this.
- **Solution.** Bench runs are used only as software checks (with `use_imu: false` the filter uses the odometry alone, which is self-consistent on the stand). The filter is judged on the ground, where the innovations must average close to zero.

## Issue 5: LQG unstable on the ground (gyro units)

- **Issue.** On the ground the LQR worked, but the LQG could not follow the circle.
- **Observed.** From the start of the run the steering switched between its limits, the car zig-zagged off the path, and the logged gyro yaw rate showed values of ±50–90 "rad/s" (the car reaches about 2.5 rad/s).
- **Cause.** The VESC driver publishes the gyro in **deg/s** on both IMU topics (`/sensors/imu`, `vesc_msgs/VescImuStamped`, and `/sensors/imu/raw`, `sensor_msgs/Imu`): it copies the VESC values without conversion. Used as rad/s, the yaw rate was 57 times too large and the filter followed it. Confirmed from the logs: the gyro matched the odometry yaw rate (correlation 0.89, after a delay of about 0.18 s) with a scale factor of 0.0185 ≈ π/180.
- **Solution.** The node reads `/sensors/imu` (`imu_msg_type: vesc`) and converts with `imu_yaw_rate_scale: 0.0174533`. Two safety checks stop a run with a clear message if the scale is wrong: a gyro bias above 0.2 rad/s after settling, and readings above `imu_max_yaw_rate` (5 rad/s) for 0.2 s. The real gyro noise at standstill is only about 0.003 rad/s.

## Issue 6: 0.5 m/s too slow on carpet

- **Issue.** The campaign included 0.5 m/s.
- **Observed.** At 0.5 m/s the car could not move forward properly, so the runs were not usable.
- **Cause.** The friction (rolling resistance) of the carpet is high compared with the small drive force the speed controller applies at such a low speed (low motor ERPM).
- **Solution.** The campaign uses 1.0, 1.5 and 2.0 m/s; the warm-up runs use 1.0 m/s.

## Issue 7: Figure-8 failed although the logged error was small (odometry heading)

- **Issue.** The car could not drive the figure-8, while the circle tests looked perfect.
- **Observed.** Started at the crossing point, the car did not follow the figure-8. Started slightly to the right, it completed the first loop, but the second loop went in a different direction, and the runs had to be stopped (RB released). Yet the logged trajectory and lateral error (about 3 cm) showed almost perfect tracking.
- **Cause.** The VESC odometry does not measure the heading: `vesc_to_odom` integrates $r = v_x \tan\delta / L$ from the *commanded* steering angle with `wheelbase: 0.25` m. The real car turned differently: the gyro measured about 25 % more rotation than the odometry in left turns at 1 m/s (5–10 % more at 2 m/s) and 8–16 % less in right turns. The controller's errors were computed from the same wrong odometry, so the controller could not notice. On a circle this only makes the real circle smaller (it still looks like a circle). On the figure-8 each loop over- or under-rotates by tens of degrees, the next loop starts in the wrong direction, and the error accumulates: after two laps the odometry heading was off by about 220° and its position by more than 1 m (all final runs). The cause was confirmed in simulation with the car's driver behaviour: the node reported 3 cm while the true distance to the figure-8 was 1.2 m.
- **Solution.** On the car the node dead-reckons its own pose from the wheel speed and the **gyro** yaw rate (`heading_source: imu`, [Section 5.1](05_1_platform_setup.md#odometry-and-heading)), for all controllers. The VESC odometry pose is still logged (`x_odom`, `y_odom`, `yaw_odom`) for comparison. All circle and figure-8 experiments were repeated with this setting. The steering calibration itself was corrected later (issue 10).

## Issue 8: Servo command clipped by the VESC driver

- **Issue.** The controllers could command steering angles that the VESC driver cannot pass to the servo.
- **Observed.** The `vesc_driver_node` reported `servo command value (...) below minimum limit (0.15), clipping`.
- **Cause.** The driver maps the angle to a servo position, $\text{servo} = -1.2135 \delta + 0.5304$, and clips it to [0.15, 0.85] (`vesc.yaml`). This allows only +0.313 rad (left) and −0.263 rad (right), while the controllers used `max_steer: 0.36`. Clipping also meant that the LQG's Kalman filter predicted with a steering angle that was never applied.
- **Solution.** The servo mapping and range are copied into `config/car.yaml` (`steering_to_servo_gain/offset`, `servo_min/max`). The node computes the steering range from them (printed at startup as `Steering limits`), limits every command to it, so the driver never clips, and gives the LQG the steering that was actually sent. Plots and the saturation metric use the real, asymmetric limits.

## Issue 9: Repeated experiments and lost results

- **Issue.** Experiments sometimes had to be repeated after a hardware problem (battery, a stopped run).
- **Observed / risk.** A repeat would have written over the results of the earlier attempt.
- **Cause.** Each experiment has a fixed results folder.
- **Solution.** Before an experiment is repeated, its folder is moved to `_previous_attempts/<name>_<date-time>/`; every attempt is logged in `campaign_log.csv`; the comparison script ignores `_previous_attempts`. The scripts resume where they stopped and skip completed experiments (`--redo` to repeat).

## Issue 10: Right-turn steering limit and left/right asymmetry

- **Issue.** The car's usable steering range is asymmetric: +0.313 rad left, −0.263 rad right (issue 8), and for the same commanded angle the car turns more sharply to the left than to the right (issue 7: gyro/odometry rotation 1.25 left vs 0.90 right at 1 m/s).
- **Observed.** In the final figure-8 runs (lap 2), the steering sits at the right-hand limit for 85–98 % of the right loop (LQR and LQG, all speeds), and the lateral error is larger on the right loop (e.g. LQR at 1.5 m/s: RMS 5.5 cm on the left loop, 8.8 cm on the right loop; [Section 5.3](05_3_experiments_results.md#results)). The circle (a left turn) is not affected.
- **Cause.** The servo range is not centred on the straight-ahead position (`steering_angle_to_servo_offset` = 0.5304 between 0.15 and 0.85), and the servo gain / steering trim in `vesc.yaml` does not match the real wheel angles.
- **Solution.** The steering was recalibrated from the logged driving data. The real steering angle was estimated from the gyro yaw rate and the wheel speed, and a new gain and offset were fitted (−0.88 and 0.577, instead of −1.2135 and 0.5304). The servo range was centred on the straight-ahead position (0.23–0.92), giving ±0.39 rad, and the odometry wheelbase was corrected to 0.3302 m ([Section 5.2](05_2_motor_testing_calibration.md#step-2-steering-servo)). All experiments were repeated. The gyro and odometry rotations now agree to within 2 %, the left and right loops of the figure-8 have similar errors, and the RMS lateral error dropped by 70–86 % in all but one condition ([Section 5.3](05_3_experiments_results.md#a-effect-of-the-steering-calibration)).

---

**Previous:** [5.3 Hardware Experiments and Results](05_3_experiments_results.md)
