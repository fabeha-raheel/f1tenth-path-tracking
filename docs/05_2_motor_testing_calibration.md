# 5.2 Motor Testing and Calibration

Before the controllers can be tested, the car's actuators and sensors must do what the software expects: a steering command of $\delta$ must turn the wheels by $\delta$, a speed command of $v$ must drive the car at $v$, and the gyro must measure the yaw rate in rad/s with the right sign. This page describes the preliminary tests on the bench and the calibration steps, in the order they were done.

**Bench setup.** Put the car on a stand with all four wheels off the ground, start the drivers (`ros2 launch f1tenth_stack bringup_launch.py`) and keep a hand near the joystick. Check that releasing the deadman button stops the motor before every session.

## Step 1: Manual driving and deadman switches

Drive the wheels with the joystick while holding **LB** (manual driving). Then start a controller node and check that its commands reach the wheels only while **RB** is held, and that releasing RB stops them. This confirms the signal flow of [Section 5.1](05_1_platform_setup.md#software-stack-and-signal-flow) through `ackermann_mux`.

## Step 2: Steering servo

The VESC driver converts a steering angle into a servo position with a linear map, and **clips** the result to a range:

```math
\text{servo} = g\,\delta + o, \qquad \text{servo}_{\min} \le \text{servo} \le \text{servo}_{\max}
```

with `steering_angle_to_servo_gain` $g$, `steering_angle_to_servo_offset` $o$, `servo_min` and `servo_max` in the driver's `f1tenth_stack/config/vesc.yaml`. Check, in this order:

1. **Direction:** a positive steering command turns the wheels to the **left**.
2. **Centre (offset $o$):** at a zero command the wheels point straight ahead. Adjust $o$ until the car drives straight.
3. **Gain $g$:** drive a slow full-lock circle in each direction and measure its diameter $D$ (rear axle). The real steering angle is $\delta = \arctan(2L/D)$ with the wheelbase $L$ = 0.33 m. Compare it with the commanded angle and adjust $g$.
4. **Range:** the clipping limits the usable steering angle to

```math
\delta_{\text{left}} = \frac{\text{servo}_{\min} - o}{g}, \qquad \delta_{\text{right}} = \frac{\text{servo}_{\max} - o}{g}
```

With the `f1tenth_system` defaults ($g$ = −1.2135, $o$ = 0.5304, range 0.15–0.85), this gives +0.313 rad to the left and −0.263 rad to the right. The recalibrated values below give **+0.39 / −0.39 rad**, more than the controllers' `max_steer` of 0.36 rad. Copy the four values into `config/car.yaml` (`steering_to_servo_gain`, `steering_to_servo_offset`, `servo_min`, `servo_max`). The node then computes these limits, prints them at startup as `Steering limits`, and limits every command itself, so that the driver never clips and the LQG knows the steering that was really applied ([Section 5.4](05_4_hardware_issues.md), issue 8).

**Recalibration from driving data.** The first campaign used the default values. Its logs showed that the real steering angle differed from the command ([Section 5.4](05_4_hardware_issues.md), issue 10). We estimated the real angle from the gyro and the wheel speed, $\delta \approx \arctan(L\,r/v_x)$, with the command shifted by the 0.16 s steering delay. We used only the parts of the 1 m/s runs where the command was steady, where tire slip is smallest. A linear fit gave $\delta_{\text{real}} \approx 1.38\,\delta_{\text{cmd}} + 0.05$ rad. The wheels were therefore turned about 0.05 rad to the left at a zero command, and the real angle was about 38 % larger than commanded. Converted to the servo map, this gives $g$ = −0.88 and $o$ = 0.577: the wheels point straight at servo position 0.577, not 0.53.

The servo range was then centred on this straight-ahead position, keeping the official width of 0.70: 0.577 ± 0.35 gives **0.23–0.92**. All experiments of [Section 5.3](05_3_experiments_results.md) ran with this range, including the full right-hand limit of 0.36 rad. The new values were written to `vesc.yaml` and to `car.yaml`, together with the correct odometry wheelbase (`wheelbase: 0.3302` instead of 0.25). After the calibration, the gyro and the steering-based odometry agreed to within 2 % on the circle at 1.0–1.5 m/s ([Section 5.3](05_3_experiments_results.md#a-effect-of-the-steering-calibration)).

## Step 3: Motor speed

`ackermann_to_vesc` converts the speed command to a motor speed with `speed_to_erpm_gain` (in `vesc.yaml`), and `vesc_to_odom` converts the measured motor speed back to $v_x$ with the same gain. To check the gain, drive at 1.0 m/s on the ground and time the car over a measured distance (for example 3 m): the measured speed should match the command.

On our car, two observations:

- At **0.5 m/s** the car did not move reliably on the carpet of the test area (the drive force at such a low motor speed is too small for the rolling resistance). The experiments therefore use 1.0, 1.5 and 2.0 m/s ([Section 5.4](05_4_hardware_issues.md), issue 6).
- On the second lap of the experiments, the measured wheel speed was 0.89, 1.35 and 1.82 m/s for commands of 1.0, 1.5 and 2.0 m/s: the motor's speed control stays about 10 % below the command. The controllers use the measured speed, so this does not affect the tracking, but the experiments run slightly slower than their nominal speed.

## Step 4: IMU gyro

The heading and the LQG both use the gyro of the VESC IMU ([Section 5.1](05_1_platform_setup.md#odometry-and-heading)). The driver publishes it on `/sensors/imu`:

```bash
ros2 topic echo /sensors/imu --field imu.angular_velocity.z
```

1. **Units.** The driver publishes the gyro in **deg/s**, although `sensor_msgs/Imu` should be in rad/s. The node converts it with `imu_yaw_rate_scale: 0.0174533` ($\pi/180$). Check: driving the 1 m circle at 1 m/s gives about 57 (deg/s), i.e. 1 rad/s. Using the value as rad/s made the LQG unstable on the first ground tests ([Section 5.4](05_4_hardware_issues.md), issue 5).
2. **Sign.** Turning the car to the **left** by hand must give a **positive** value; otherwise set `imu_yaw_rate_sign: -1.0`.
3. **Bias.** At standstill the reading is close to, but not exactly, zero. The node measures the bias automatically: it keeps the car still for `settle_time` (1 s) before each run and averages the gyro. In the experiments the bias was about 0.008 rad/s, and the noise at standstill about 0.003 rad/s.
4. **Safety checks.** A bias above 0.2 rad/s, or readings above `imu_max_yaw_rate` (5 rad/s; the car reaches about 2.5 rad/s) for 0.2 s, stop the run with a message. Both indicate a wrong scale.

## Step 5: Odometry

Check the wheel odometry with the car on the ground and the drivers running:

- `ros2 topic echo /odom --once` shows `header.frame_id: odom`.
- Pushing the car 1 m forward by hand increases `pose.pose.position.x` by about 1 m, and `twist.linear.x` is positive when driving forward.

## Step 6: Controller tests on the bench

With the wheels still off the ground, run each controller on the test paths at 1 m/s ([Section 5.1](05_1_platform_setup.md#setup-instructions)). We ran the LQR on the 1 m straight line, the 1.0 and 1.5 m circles and the 1 m figure-8, with the description "bench test, wheels off ground" (folders `results/20261129-*`).

On the bench the car does not move, but the wheel odometry still integrates the wheel speed, so the node "drives" the path. These runs check the software, not the tracking:

- the steering reacts in the right direction: turning the car on its stand by hand changes the measured heading, and the controller steers back towards the path;
- the run ends after the requested laps, the car stops and the results are saved (this found [issue 2](05_4_hardware_issues.md#issue-2-the-car-started-again-after-the-run));
- the commands stay within the steering limits.

The LQG cannot be judged on the bench: the wheel odometry says the car turns while the gyro says it does not, and the Kalman filter settles on a compromise ([issue 4](05_4_hardware_issues.md#issue-4-lqg-estimates-offset-on-the-bench)).

**First ground tests.** Finally, on the ground, drive `paths/straight_3.0m.csv` and then `paths/circle_r1.0m.csv` at 1.0 m/s with the LQR and then the LQG. If both work, the car is ready for the experiments of [Section 5.3](05_3_experiments_results.md).

## Calibration values

| Setting | File | Value on our car |
|---|---|---|
| Servo gain, offset, range | `vesc.yaml` → `car.yaml` | −0.88, 0.577, [0.23, 0.92] (steering limits +0.39 / −0.39 rad); before calibration −1.2135, 0.5304, [0.15, 0.85] |
| Odometry wheelbase | `vesc.yaml` | 0.3302 m (was 0.25 m) |
| Controller steering limit `max_steer` | `car.yaml` | 0.36 rad |
| Gyro scale, sign | `car.yaml` | 0.0174533 (deg/s → rad/s), +1 |
| Gyro bias | measured before each run | about 0.008 rad/s |
| Heading source | `car.yaml` | `imu` |
| Rear axle → CG `cg_offset` | `car.yaml` | 0.17145 m |

---

**Previous:** [5.1 Platform Setup](05_1_platform_setup.md) · **Next:** [5.3 Hardware Experiments and Results](05_3_experiments_results.md)
