# 5. Hardware Setup and Testing

This section describes the F1TENTH (RoboRacer) car, its software stack, and the procedure for testing the path-tracking controllers on it. The same ROS 2 nodes as in simulation ([Section 4.2](04_simulation.md#42-ros-2-simulation)) are used; only the platform configuration changes.

**Contents**

- [5.1 Platform](#51-platform)
- [5.2 Software Stack and Signal Flow](#52-software-stack-and-signal-flow)
- [5.3 Odometry](#53-odometry)
- [5.4 Setup and Calibration](#54-setup-and-calibration)
- [5.5 Running a Test](#55-running-a-test)
- [5.6 Test Procedure](#56-test-procedure)
- [5.7 Results](#57-results)

---

## 5.1 Platform

The F1TENTH car is a 1/10-scale autonomous race car built on a remote-control car chassis.

| Component | Function |
|---|---|
| 1/10 RC chassis with Ackermann steering | Vehicle; steering servo, brushless motor |
| VESC motor controller | Speed control of the motor; drives the steering servo; wheel-speed (ERPM) feedback |
| Onboard computer (NVIDIA Jetson) | Runs ROS 2 and the controllers |
| IMU (gyroscope) | Measured yaw rate for the LQG's Kalman filter (`sensor_msgs/Imu`) |
| 2D LiDAR | Range measurements (not used by the path-tracking controllers; needed for map-based localization) |
| Logitech F710 joystick | Manual driving and the **deadman switches** |
| LiPo battery | Power for the motor and the electronics |

> ✏️ Record the exact components of your car here (chassis, Jetson model, VESC version, LiDAR model), together with the measured parameters of [Section 1.3](01_vehicle_modelling.md#13-f1tenth-model-parameters).

---

## 5.2 Software Stack and Signal Flow

| Layer | Software |
|---|---|
| OS / middleware | Ubuntu 24.04, ROS 2 Jazzy |
| Drivers | [`f1tenth_system`](https://github.com/f1tenth/f1tenth_system) (`jazzy-devel` branch): VESC driver, odometry, joystick, LiDAR, `ackermann_mux` |
| Controllers | `tracking_ros` package (this repository), configured with `config/car.yaml` |

```mermaid
flowchart LR
    vesc["VESC<br/>(motor + servo)"] -- "wheel speed,<br/>steering cmd" --> odom["vesc_to_odom"]
    odom -- "/odom" --> node
    imu["IMU"] -- "imu topic (LQG)" --> node["controller node<br/>lqr / lqg / pure_pursuit / stanley"]
    node -- "/drive" --> mux["ackermann_mux"]
    joy["joystick (F710)"] -- "teleop + deadman" --> mux
    mux -- "selected command" --> a2v["ackermann_to_vesc"]
    a2v -- "ERPM, servo position" --> vesc
```

- The controller publishes its command on `/drive`, the **autonomous (navigation)** input of `ackermann_mux`.
- The mux forwards autonomous commands only while the **RB** button of the F710 joystick is held (navigation deadman). LB is the deadman for manual teleop driving. Releasing RB stops the car.
- `ackermann_to_vesc` converts the speed to motor ERPM (`speed_to_erpm_gain`) and the steering angle to a servo position (`steering_angle_to_servo_gain`, `_offset`). These calibration values decide whether the car actually drives the commanded speed and steering angle.

---

## 5.3 Odometry

The controllers use the **VESC wheel odometry** (`/odom`) for the speed and, by default on the car, the **IMU gyro** for the heading (`heading_source: imu` in `config/car.yaml`). No map or localization is needed.

| Quantity | Source | Notes |
|---|---|---|
| Heading $\psi$, yaw rate $r$ | IMU gyro (`/sensors/imu`), bias calibrated before each run | Measured. With `heading_source: odom`: the VESC's $r = v_x \tan\delta_{cmd} / L_{odom}$, see below |
| Position | Dead reckoning in the node: $\dot x = v_x\cos\psi$, $\dot y = v_x\sin\psi$ | Frame `odom`; drifts slowly |
| $v_x$ | Motor speed (ERPM) | Accurate if `speed_to_erpm_gain` is calibrated |
| $v_y$ | Not measured | Always 0 |

**Why not the odometry heading.** `vesc_to_odom` does not measure the heading: it integrates $r = v_x \tan\delta / L_{odom}$, where $\delta$ is the *commanded* steering angle (converted back from the servo command) and $L_{odom} = 0.25$ m is the `wheelbase` in the driver's `vesc.yaml`. If the real steering angle for a given command, or the real wheelbase, differs from these values, the odometry heading is wrong, while the controller "sees" a perfect path: its errors are computed from the same wrong odometry. On our car, the gyro measured 10–18 % more rotation than the odometry (more at low speed). On a circle this is invisible (the car drives a smaller circle, about 0.85 m instead of 1.0 m, and the error plots look perfect), but on the figure-8 each loop over-rotates by about 60°, the second loop starts in the wrong direction, and the car leaves the figure-8 although the odometry shows a tracking error of 3 cm. The node therefore dead-reckons its own pose from the wheel speed and the gyro. The VESC odometry pose is still logged (`x_odom`, `y_odom`, `yaw_odom`) and drawn in the trajectory plot (grey dotted) for comparison.

Consequences:

- The test paths are placed **relative to the car's start pose** (`path_relative:=true`), so only short-term odometry accuracy matters. Keep runs short (a few metres, one or two laps).
- The reported "actual" trajectory is the node's estimate (wheel speed + gyro), not ground truth. Wheel slip and gyro drift are not visible in it. An external reference (floor markings, video) is needed to check the real path.
- On the bench (wheels off the ground) the odometry still integrates the wheel speed, so bench runs test the software and the commands, not the path tracking.
- The LQR's error rate $\dot e_1$ is approximate (no $v_y$). The **LQG** estimates them instead, using the IMU gyro's measured yaw rate ([Section 3.4](03_control_approaches.md#34-lqg-controller)). The geometric controllers use only the pose and are not affected.
- `base_link` is at the rear axle, so `cg_offset` = $l_r$ = 0.17145 m in `config/car.yaml`.

**Later, map-based localization.** For longer runs or map-frame paths, use a localization package such as the F1TENTH [`particle_filter`](https://github.com/f1tenth/particle_filter). It must be installed separately and needs `range_libc` and a map. Set `pose_topic` to its output (e.g. `/pf/pose/odom`) and `path_frame: map`, and keep `velocity_topic: /odom`.

---

## 5.4 Setup and Calibration

**Software.** On the car's computer, follow the [installation steps in the README](https://github.com/fabeha-raheel/f1tenth-path-tracking#1-installation): clone, Python and ROS dependencies, `PYTHONPATH`, and `colcon build --symlink-install`. After a `git pull`, rebuild when new files were added.

**Pre-test checklist.**

*Safety*

- [ ] Battery charged; you know how to cut power quickly.
- [ ] Deadman switch works: holding **RB** lets autonomous commands through, releasing it stops the car. Test before every session.
- [ ] Open test area with no people inside (see the space needed in Section 5.6).

*Calibration* (wheels off the ground)

- [ ] A positive steering command turns the wheels **left**; at 0 the wheels are straight (servo offset).
- [ ] The commanded steering angle matches the actual wheel angle (servo gain).
- [ ] `max_steer` in `config/car.yaml` matches the real steering limit. To measure it, drive a slow full-lock circle and measure its diameter $D$: $\delta_{\max} = \arctan(L / (D/2))$.
- [ ] A 1.0 m/s command gives about 1 m/s (time the car over a measured distance; `speed_to_erpm_gain`).

*Steering servo range*

The VESC driver converts the steering angle to a servo position, $\text{servo} = g\,\delta + o$, and **clips** it to `[servo_min, servo_max]` ("servo command value ... below minimum limit ..., clipping"). With the `f1tenth_system` defaults ($g = -1.2135$, $o = 0.5304$, range 0.15–0.85) the servo range allows only **+0.313 rad (left)** and **−0.263 rad (right)**, less than `max_steer: 0.36`. The node limits the steering to this range itself, so the driver never clips (the Kalman filter must also know the steering that was really applied).

- [ ] Copy `steering_angle_to_servo_gain`, `steering_angle_to_servo_offset`, `servo_min` and `servo_max` from the car's `f1tenth_stack/config/vesc.yaml` into `steering_to_servo_gain`, `steering_to_servo_offset`, `servo_min`, `servo_max` in `config/car.yaml`. The node prints the resulting `Steering limits` at startup.

*IMU (heading for all controllers, and the LQG filter; settings in `config/car.yaml`)*

The VESC driver publishes the IMU twice: `/sensors/imu` (`vesc_msgs/VescImuStamped`, used by default: `imu_msg_type: vesc`) and `/sensors/imu/raw` (`sensor_msgs/Imu`, `imu_msg_type: imu`). Both carry the same gyro values, **in deg/s** (the driver copies the VESC values without conversion, although `sensor_msgs/Imu` should be in rad/s). The node converts them with `imu_yaw_rate_scale: 0.0174533` (π/180).

- [ ] `ros2 topic echo /sensors/imu --field imu.angular_velocity.z` shows data.
- [ ] Turning the car **left** by hand gives a **positive** value; otherwise set `imu_yaw_rate_sign: -1.0`.
- [ ] Driving the 1 m circle at 1 m/s gives about 57 on the topic (deg/s, i.e. 1 rad/s).
- [ ] Safety checks in the node: a gyro bias above 0.2 rad/s after settling, or readings above `imu_max_yaw_rate` (5 rad/s; the car reaches about 2.5) for 0.2 s, stop the run with a message. Both indicate a wrong `imu_yaw_rate_scale`.
- [ ] At standstill the value is close to 0. The remaining bias is removed automatically: the LQG node keeps the car still for `settle_time` (1 s) before each run and averages the gyro.

*Odometry and communication*

- [ ] `ros2 topic echo /odom --once` shows `header.frame_id: odom`.
- [ ] Pushing the car 1 m forward by hand increases `pose.pose.position.x` on `/odom` by about 1 m.
- [ ] `twist.linear.x` is positive when driving forward; `twist.angular.z` is positive in left turns.
- [ ] `ros2 topic info /drive` shows `ackermann_mux` as a subscriber.

*Vehicle parameters* (`config/car.yaml`, used by all controllers)

- [ ] Mass $m$ with battery, and $l_f$, $l_r$ from axle weights ([Section 1.3](01_vehicle_modelling.md#13-f1tenth-model-parameters)).
- [ ] $I_z$, $C_{\alpha f}$, $C_{\alpha r}$ updated if identified (only the LQR uses them).

---

## 5.5 Running a Test

Terminal 1, the car drivers:

```bash
ros2 launch f1tenth_stack bringup_launch.py
```

Terminal 2, the controller. **Place the car first**: the path is placed at the car's pose when the node starts.

```bash
source ~/f1tenth-path-tracking/ros2_ws/install/setup.bash

ros2 launch tracking_ros tracking.launch.py controller:=pure_pursuit platform:=car \
    path_file:=$HOME/f1tenth-path-tracking/paths/circle_r1.5m.csv path_relative:=true \
    description:="pure pursuit, Ld=0.8, 1.0 m/s, run 1"
```

Use `controller:=lqr`, `controller:=lqg` or `controller:=stanley` for the other controllers, and `laps:=N` for several laps of a closed path. Then:

1. Hold **RB**: the car drives the path.
2. **Each launch is one run.** At the end of a straight path, or after the requested laps, the node stops the car, saves the results and exits, which ends the launch.
3. Release RB at any time to stop the car. Ctrl+C ends the run early; the data recorded so far is still saved.
4. To run another test, reposition the car and launch again.

Settings such as `target_speed` and `max_steer` are in `config/car.yaml`; the controller gains are in `config/<controller>.yaml`. With `--symlink-install`, a relaunch picks up the changes.

---

## 5.6 Test Procedure

**Warm-up** (single launches, Section 5.5), before the campaign:

1. Wheels off the ground: check that the steering reacts sensibly when the car is moved by hand.
2. `straight_3.0m.csv` at 1.0 m/s, then `circle_r1.0m.csv` at 1.0 m/s, with `controller:=lqr` and then `controller:=lqg`. (On carpet the car does not drive reliably at 0.5 m/s.)

**Final-report campaign.** 12 experiments, 2 laps each, run by two scripts because the circle and figure-8 tests have different start positions:

| Script | # | Controller | Path | Speeds [m/s] |
|---|---|---|---|---|
| `run_circle_tests.py` | 1–3 | DBM + LQR | Circle, R = 1.0 m | 1.0, 1.5, 2.0 |
| | 4–6 | DBM + LQG | Circle, R = 1.0 m | 1.0, 1.5, 2.0 |
| `run_figure8_tests.py` | 1–3 | DBM + LQR | Figure-8, R = 1.0 m | 1.0, 1.5, 2.0 |
| | 4–6 | DBM + LQG | Figure-8, R = 1.0 m | 1.0, 1.5, 2.0 |

```bash
python3 experiments/run_circle_tests.py      # from the circle start mark
python3 experiments/run_figure8_tests.py     # from the figure-8 start mark
```

1. Mark the start position and heading on the ground. Circle: the centre is 1.0 m to the car's left. Figure-8: the car starts at the crossing point and drives the left loop first.
2. Put the car on the mark and type **y**: the experiment starts. Hold RB; after 2 laps the car stops and the results are saved, and the script reports the result (completed, last-lap RMS and max $e_1$).
3. Put the car back on the mark and type **y** for the next experiment, until all 6 are done.

At each prompt: **y** starts the next experiment, **r** repeats the previous one (the earlier attempt is kept in `_previous_attempts/`), **s** skips one, and **q** quits. Running the script again resumes where you stopped. Each experiment is named `<model>_<controller>_<path>_Vx_<speed>mps`, e.g. `DBM_LQG_Figure8_Vx_1.5mps`. Both scripts are wrappers around `experiments/run_campaign.py`, which sets `target_speed`, `laps:=2`, `run_name` and `results_dir` for each launch.

**Why these speeds.** On a circle of radius $R$ the lateral acceleration is $v^2/R$. On the 1.0 m paths this is 1 m/s² at 1 m/s and 4 m/s² (0.41 g) at 2 m/s. At 3 m/s it would be 9 m/s² (0.92 g), the limit of the tires' grip, and 5 and 7 m/s would need 2.5 g and 5 g. In simulation, the LQR loses the path completely at 5 and 7 m/s (errors of 0.7–4 m, steering saturated almost all the time). In addition, the car starts from standstill, and 5–7 m/s cannot be reached within a 1 m circle. At the low end, 0.5 m/s was dropped after the first tests: on carpet the motor cannot drive the car smoothly that slowly (rolling resistance and the VESC's low-speed control).

**Space needed.** A circle of radius $R$ is centred $R$ to the **left** of the start position (to the right for `--clockwise` paths) and needs about $(2R + 1)$ m × $(2R + 1)$ m. A figure eight needs about $(4R + 1)$ m × $(2R + 1)$ m. For a straight line, leave 1–2 m after the end for braking.

**Smallest radius.** With $\delta_{\max} = 0.36$ rad, the car's tightest circle has a radius of about 0.89 m ([Section 1.2.7](01_vehicle_modelling.md#127-model-properties)). Circles of 1.0 m or more leave steering margin for the feedback; below about 0.9 m the steering saturates and the car cannot follow the path. Generate other sizes with `python3 paths/generate_path.py circle --radius R`.

---

## 5.7 Results

Single launches are saved in `results/<YYYYmmdd-HHMMSS>_<controller>_<path>/`. Campaign runs are saved by controller and path, with the experiment name as folder name and file prefix:

```
results/final_report/
├── campaign.json, campaign_log.csv
├── DBM_LQR/Circle/DBM_LQR_Circle_Vx_1.0mps/DBM_LQR_Circle_Vx_1.0mps_<file>
├── DBM_LQR/Figure8/...
├── DBM_LQG/Circle/...
└── DBM_LQG/Figure8/...
```

| File | Content |
|---|---|
| `_summary.md` | Description, settings (path, speed, gains, vehicle parameters), metrics for the full run and each lap |
| `_trajectory.png` | Reference vs actual trajectory (wheel speed + gyro; the VESC odometry pose dotted for comparison); $e_1$, $e_2$, steering, speed and yaw rate vs time |
| `_estimation.png` | LQG: measured vs estimated states and Kalman filter innovations |
| `_data.csv` | Odometry, CG errors, commands and controller signals (gains, estimates, innovations) at every step |
| `_model.json` | Model and design at the target speed: $A$, $B_1$, $B_2$, $A_d$, $B_{1d}$, $B_{2d}$, $Q$, $R$, $P$, $K$, closed-loop poles; LQG also $C$, $W$, $V$, $L$, estimator poles, gyro bias |
| `_metrics.json` | Experiment metadata and metrics (machine readable) |
| `_reference_path.csv` | The path that was tracked |

Copy a campaign to a computer with:

```bash
scp -r <user>@<car-ip>:~/f1tenth-path-tracking/results/final_report .
```

**Comparison tables and figures** (CSV and PNG) for the report are generated from the campaign folder:

```bash
python3 experiments/comparative_results_generation.py results/final_report
```

This writes per-run and per-lap metric tables, path+speed × controller tables, the LQG-vs-LQR change in %, Kalman filter statistics, metrics-vs-speed figures, trajectory overlays, time series of $e_1$, $e_2$, steering and speed, and LQG estimation figures to `results/final_report/comparison/`. See the [README](https://github.com/fabeha-raheel/f1tenth-path-tracking#7-comparative-results-tables-and-figures-for-the-report) for the full list.

The hardware results are discussed in Section 6, and practical issues met during testing in Section 7.

---

**Previous:** [4. Simulation Setup and Testing](04_simulation.md)
