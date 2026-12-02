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
    odom -- "/odom" --> node["controller node<br/>lqr / pure_pursuit / stanley"]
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

The controllers use the **VESC wheel odometry** (`/odom`) for both the pose and the velocities. No map or localization is needed.

| Quantity | Source | Notes |
|---|---|---|
| Position, heading | Integrated from wheel speed and steering angle (dead reckoning) | Frame `odom`; drifts over time, mostly in heading |
| $v_x$ | Motor speed (ERPM) | Accurate if `speed_to_erpm_gain` is calibrated |
| Yaw rate $r$ | Computed from $v_x$ and the commanded steering angle ($r = v_x \tan\delta / L$) | Kinematic estimate, not a measurement |
| $v_y$ | Not measured | Always 0 |

Consequences:

- The test paths are placed **relative to the car's start pose** (`path_relative:=true`), so only short-term odometry accuracy matters. Keep runs short (a few metres, one or two laps).
- The reported "actual" trajectory is the odometry's estimate, not ground truth. Slip and drift are not visible in it. An external reference (floor markings, video) is needed to check the real path.
- On the bench (wheels off the ground) the odometry still integrates the wheel speed, so bench runs test the software and the commands, not the path tracking.
- The LQR's error rates $\dot e_1$, $\dot e_2$ are approximate (no $v_y$, kinematic $r$). The geometric controllers use only the pose and are not affected.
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

Use `controller:=stanley` or `controller:=lqr` for the other controllers, and `laps:=N` for several laps of a closed path. Then:

1. Hold **RB**: the car drives the path.
2. **Each launch is one run.** At the end of a straight path, or after the requested laps, the node stops the car, saves the results and exits, which ends the launch.
3. Release RB at any time to stop the car. Ctrl+C ends the run early; the data recorded so far is still saved.
4. To run another test, reposition the car and launch again.

Settings such as `target_speed` and `max_steer` are in `config/car.yaml`; the controller gains are in `config/<controller>.yaml`. With `--symlink-install`, a relaunch picks up the changes.

---

## 5.6 Test Procedure

**Progression** (all with `path_relative:=true`; increase the difficulty only when the previous step works):

1. Wheels off the ground: check that the steering reacts sensibly when the car is moved by hand.
2. `straight_1.0m.csv`, then `straight_3.0m.csv`, at 0.5 m/s, then 1.0 m/s.
3. `circle_r2.0m.csv`, then `circle_r1.5m.csv`, at 1.0 m/s.
4. `figure8_r1.5m.csv` at 1.0 m/s.
5. Tighter paths (`circle_r1.0m.csv`, `figure8_r1.0m.csv`) and higher speeds.

Repeat each step for every controller, with the same paths and speeds as in simulation ([Section 4.3](04_simulation.md#43-test-procedure)).

**Space needed.** A circle of radius $R$ is centred $R$ to the **left** of the start position (to the right for `--clockwise` paths) and needs about $(2R + 1)$ m × $(2R + 1)$ m. A figure eight needs about $(4R + 1)$ m × $(2R + 1)$ m. For a straight line, leave 1–2 m after the end for braking.

**Smallest radius.** With $\delta_{\max} = 0.36$ rad, the car's tightest circle has a radius of about 0.89 m ([Section 1.2.7](01_vehicle_modelling.md#127-model-properties)). Circles of 1.0 m or more leave steering margin for the feedback; below about 0.9 m the steering saturates and the car cannot follow the path. Generate other sizes with `python3 paths/generate_path.py circle --radius R`.

---

## 5.7 Results

Each run is saved on the car in `results/<YYYYmmdd-HHMMSS>_<controller>_<path>/`:

| File | Content |
|---|---|
| `summary.md` | Description, settings (path, speed, gains, vehicle parameters), metrics |
| `trajectory.png` | Reference vs actual (odometry) trajectory; $e_1$, $e_2$, steering and speed vs time |
| `data.csv` | Odometry, CG errors and commands at every control step |
| `reference_path.csv` | The path that was tracked |

Copy them to a computer with:

```bash
scp -r <user>@<car-ip>:~/f1tenth-path-tracking/results/<run folder> .
```

The hardware results are discussed in Section 6, and practical issues met during testing in Section 7.

---

**Previous:** [4. Simulation Setup and Testing](04_simulation.md)
