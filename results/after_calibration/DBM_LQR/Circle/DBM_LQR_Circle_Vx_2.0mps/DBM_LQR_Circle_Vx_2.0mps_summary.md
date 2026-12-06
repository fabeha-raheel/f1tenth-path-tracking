# Run: DBM_LQR_Circle_Vx_2.0mps

**Description:** DBM_LQR_Circle_Vx_2.0mps, car, 2 laps

## Settings

| Setting | Value |
|---|---|
| Controller | LQR |
| Date | 2026-12-06 14:09:42 |
| Platform | car |
| Run ended | completed |
| Path | /home/cortxlab-2/f1tenth-path-tracking/paths/circle_r1.0m.csv (relative to start pose) |
| Path type | closed loop, 2 lap(s) |
| Path length | 6.28 m |
| Pose topic / frame | /odom / odom |
| Heading source | IMU gyro (pose dead-reckoned from wheel speed + gyro) |
| IMU topic / gyro bias | /sensors/imu (vesc, scale +0.0174533) / +0.0079 rad/s, 0 implausible readings rejected |
| Target speed | 2.0 m/s |
| Control rate | 50.0 Hz |
| Q (diag) | [10.0, 0.0, 1.0, 0.0] |
| R | 1.0 |
| Min speed (gain scheduling) | 0.5 m/s |
| LQR gain K at target speed | [2.8546, 0.1202, 1.2690, 0.0211] |
| Max steer | 0.36 rad |
| Steering limits (incl. servo range) | [-0.3600, +0.3600] rad |
| CG offset | 0.17145 m |
| Vehicle (m, iz, lf, lr, c_af, c_ar) | 3.74, 0.04712, 0.15875, 0.17145, 47.137, 50.474 |

## Results

| Metric | Full run | Lap 1 | Lap 2 |
|---|---|---|---|
| Duration | 7.48 s | 4.16 s | 3.30 s |
| RMS lateral error e1 | 1.26 cm | 1.30 cm | 1.22 cm |
| Max \|e1\| | 2.61 cm | 2.61 cm | 2.59 cm |
| RMS heading error e2 | 0.1644 rad | 0.1557 rad | 0.1764 rad |
| Max \|e2\| | 0.2072 rad | 0.2072 rad | 0.2017 rad |
| RMS steering | 0.3332 rad | 0.3189 rad | 0.3534 rad |
| RMS steering rate | 0.240 rad/s | 0.283 rad/s | 0.176 rad/s |
| Mean speed (measured) | 1.63 m/s | 1.50 m/s | 1.83 m/s |
| RMS speed error | 0.612 m/s | 0.764 m/s | 0.173 m/s |
| Steering saturated | 68.0 % of the time | 57.6 % of the time | 82.5 % of the time |

Laps completed: 2

## Files

- `DBM_LQR_Circle_Vx_2.0mps_trajectory.png`: reference vs actual trajectory, errors, steering and speed (grey: stopping phase)
- `DBM_LQR_Circle_Vx_2.0mps_data.csv`: one row per control step; columns: t, x, y, yaw, vx, vy, yaw_rate, x_cg, y_cg, s, progress, e1, e1_dot, e2, e2_dot, kappa, delta, speed_cmd, r_imu, x_odom, y_odom, yaw_odom, K1, K2, K3, K4, delta_fb, delta_ff
- `DBM_LQR_Circle_Vx_2.0mps_reference_path.csv`: x, y, yaw, kappa of the reference path
- `DBM_LQR_Circle_Vx_2.0mps_metrics.json`: experiment metadata and metrics
- `DBM_LQR_Circle_Vx_2.0mps_model.json`: model and controller design at the target speed
