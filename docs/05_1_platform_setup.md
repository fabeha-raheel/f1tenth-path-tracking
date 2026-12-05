# 5.1 Platform Setup

This page describes the F1TENTH car used in the experiments, its software stack and signal flow, how the car estimates its own pose (odometry), and how to set up and run the controllers on it.

## The car

The F1TENTH (RoboRacer) car is a 1/10-scale autonomous race car built on a remote-control car chassis.

> 📷 **Photos to be added:** the complete car (side and top views) with the main components labelled.

| Component | Model on our car | Function |
|---|---|---|
| Chassis | ✏️ *to be added* | 1/10 RC chassis with Ackermann steering, steering servo and brushless motor |
| Motor controller | ✏️ *VESC model* | Speed control of the motor; drives the steering servo; wheel speed (ERPM) feedback; built-in IMU |
| Onboard computer | ✏️ *Jetson model* | Runs Ubuntu 24.04, ROS 2 Jazzy, the drivers and the controllers |
| IMU (gyroscope) | VESC built-in IMU | Measured yaw rate, for the heading and for the LQG's Kalman filter |
| 2D LiDAR | ✏️ *to be added* | Range measurements (not used by the path-tracking controllers) |
| Joystick | Logitech F710 | Manual driving and the **deadman switches** |
| Battery | ✏️ *LiPo, to be added* | Power for the motor and the electronics |

The vehicle parameters used by the controllers (mass, axle distances, cornering stiffnesses) are listed in [Section 1.4](01_4_model_parameters.md).

## Software stack and signal flow

| Layer | Software |
|---|---|
| OS and middleware | Ubuntu 24.04, ROS 2 Jazzy |
| Drivers | [`f1tenth_system`](https://github.com/f1tenth/f1tenth_system) (`jazzy-devel` branch): VESC driver, odometry, joystick, LiDAR, `ackermann_mux` |
| Controllers | `tracking_ros` package (this repository), configured with `config/car.yaml` |

```mermaid
flowchart LR
    vesc["VESC<br/>(motor + servo + IMU)"] -- "wheel speed,<br/>steering cmd" --> odom["vesc_to_odom"]
    odom -- "/odom" --> node["controller node<br/>lqr / lqg / pure_pursuit"]
    vesc -- "/sensors/imu (gyro)" --> node
    node -- "/drive" --> mux["ackermann_mux"]
    joy["joystick (F710)"] -- "teleop + deadman" --> mux
    mux -- "selected command" --> a2v["ackermann_to_vesc"]
    a2v -- "ERPM, servo position" --> vesc
```

- The controller publishes its command on `/drive`, the **autonomous (navigation)** input of `ackermann_mux`.
- The mux passes autonomous commands only while the **RB** button of the joystick is held (navigation deadman). **LB** is the deadman for manual driving. Releasing RB stops the car.
- `ackermann_to_vesc` converts the speed to motor ERPM (`speed_to_erpm_gain`) and the steering angle to a servo position (`steering_angle_to_servo_gain`, `_offset`). These calibration values decide whether the car really drives the commanded speed and steering angle ([Section 5.2](05_2_motor_testing_calibration.md)).

## Odometry and heading

The car has no external positioning system. The controller node estimates the pose itself:

| Quantity | Source |
|---|---|
| Speed $v_x$ | Wheel speed from the VESC (`/odom`) |
| Yaw rate $r$ and heading $\psi$ | IMU gyro (`/sensors/imu`), bias removed before each run, integrated for the heading (`heading_source: imu`) |
| Position | Dead reckoning in the node: $\dot x = v_x\cos\psi$, $\dot y = v_x\sin\psi$ |
| Lateral velocity $v_y$ | Not measured |

**Why the gyro and not the VESC odometry heading.** `vesc_to_odom` does not measure the heading. It integrates $r = v_x \tan\delta / L_{odom}$, with the *commanded* steering angle $\delta$ and the wheelbase $L_{odom}$ = 0.25 m from the driver's `vesc.yaml`. If the real steering angle differs from the command, the odometry heading is wrong, and the controller cannot notice, because its errors are computed from the same wrong pose. On our car this made the figure-8 fail ([Section 5.4](05_4_hardware_issues.md), issue 7). The VESC odometry pose is still logged (`x_odom`, `y_odom`, `yaw_odom`) for comparison.

Consequences for the tests:

- The test paths are placed **relative to the car's start pose** (`path_relative:=true`), so only the short-term accuracy of the odometry matters. Runs are kept short (one or two laps of a 1 m path).
- The logged "actual" trajectory is the node's own estimate, not ground truth. Wheel slip and gyro drift do not appear in it.
- `base_link` is at the rear axle, so `cg_offset` = $l_r$ = 0.17145 m.
- The LQR computes $\dot e_1$ without a $v_y$ measurement; the LQG estimates it ([Section 3.3](03_3_lqg.md)).

For longer runs or map-frame paths, a map-based localization such as the F1TENTH [`particle_filter`](https://github.com/f1tenth/particle_filter) can be used: set `pose_topic` to its output (e.g. `/pf/pose/odom`) and `path_frame: map`.

## Setup instructions

**1. Install the drivers.** Install `f1tenth_system` on the car's computer as described in its README, and check that the car can be driven manually with the joystick (hold LB):

```bash
ros2 launch f1tenth_stack bringup_launch.py
```

**2. Install this repository** on the car's computer, as in the [README, Section 1](https://github.com/fabeha-raheel/f1tenth-path-tracking#1-installation): clone, install the Python and ROS dependencies, add the repository to `PYTHONPATH`, and build with `colcon build --symlink-install`. After a `git pull`, rebuild if new files were added.

**3. Configure the car** in `ros2_ws/src/tracking_ros/config/car.yaml`:

| Parameter | Value on our car | Meaning |
|---|---|---|
| `pose_topic`, `velocity_topic` | `/odom` | VESC odometry |
| `drive_topic` | `/drive` | Autonomous input of `ackermann_mux` |
| `heading_source` | `imu` | Heading from the gyro (see above) |
| `imu_topic`, `imu_msg_type` | `/sensors/imu`, `vesc` | VESC IMU |
| `imu_yaw_rate_scale`, `imu_yaw_rate_sign` | 0.0174533, 1.0 | Gyro in deg/s → rad/s; left turn positive |
| `cg_offset` | 0.17145 m | Rear axle → CG |
| `max_steer` | 0.36 rad | Steering limit of the controllers |
| `steering_to_servo_gain`, `_offset`, `servo_min`, `servo_max` | −1.2135, 0.5304, 0.15, 0.85 | Copied from `vesc.yaml`; the node computes the real steering limits from them |
| `m`, `iz`, `lf`, `lr`, `c_af`, `c_ar` | [Section 1.4](01_4_model_parameters.md) | Vehicle parameters for the LQR and LQG |

How these values were found is described in [Section 5.2](05_2_motor_testing_calibration.md).

**4. Run a single test.** Terminal 1, the drivers:

```bash
ros2 launch f1tenth_stack bringup_launch.py
```

Terminal 2, the controller. **Place the car first**: the path is placed at the car's pose when the node starts.

```bash
source ~/f1tenth-path-tracking/ros2_ws/install/setup.bash
ros2 launch tracking_ros tracking.launch.py controller:=lqr platform:=car \
    path_file:=$HOME/f1tenth-path-tracking/paths/circle_r1.0m.csv path_relative:=true \
    target_speed:=1.0 laps:=2 description:="LQR, 1 m circle, 1 m/s"
```

Use `controller:=lqg` or `controller:=pure_pursuit` for the other controllers. Then:

1. The node waits about 1 s with the car standing still and measures the gyro bias.
2. Hold **RB**: the car drives the path. Release RB at any time to stop it.
3. After the requested laps (or at the end of a straight path), the node stops the car, saves the results in `results/` and exits. Ctrl+C ends a run early; the data recorded so far is still saved.
4. Reposition the car and launch again for the next run.

---

**Previous:** [5. Hardware Setup and Testing](05_hardware.md) · **Next:** [5.2 Motor Testing and Calibration](05_2_motor_testing_calibration.md)
