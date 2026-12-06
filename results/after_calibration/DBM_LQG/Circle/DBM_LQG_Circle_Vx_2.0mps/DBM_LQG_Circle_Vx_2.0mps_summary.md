# Run: DBM_LQG_Circle_Vx_2.0mps

**Description:** DBM_LQG_Circle_Vx_2.0mps, car, 2 laps

## Settings

| Setting | Value |
|---|---|
| Controller | LQG |
| Date | 2026-12-06 14:11:11 |
| Platform | car |
| Run ended | completed |
| Path | /home/cortxlab-2/f1tenth-path-tracking/paths/circle_r1.0m.csv (relative to start pose) |
| Path type | closed loop, 2 lap(s) |
| Path length | 6.28 m |
| Pose topic / frame | /odom / odom |
| Heading source | IMU gyro (pose dead-reckoned from wheel speed + gyro) |
| IMU topic / gyro bias | /sensors/imu (vesc, scale +0.0174533) / +0.0080 rad/s, 0 implausible readings rejected |
| Target speed | 2.0 m/s |
| Control rate | 50.0 Hz |
| Q (diag) | [10.0, 0.0, 1.0, 0.0] |
| R | 1.0 |
| W (diag) | [1e-06, 0.001, 1e-06, 0.01] |
| V (diag) | [0.0001, 0.0001, 0.0025] |
| Measurements | e1, e2, e2_dot (IMU) |
| Min speed (gain scheduling) | 0.5 m/s |
| LQR gain K at target speed | [2.8546, 0.1202, 1.2690, 0.0211] |
| Max steer | 0.36 rad |
| Steering limits (incl. servo range) | [-0.3600, +0.3600] rad |
| CG offset | 0.17145 m |
| Vehicle (m, iz, lf, lr, c_af, c_ar) | 3.74, 0.04712, 0.15875, 0.17145, 47.137, 50.474 |

## Results

| Metric | Full run | Lap 1 | Lap 2 |
|---|---|---|---|
| Duration | 7.22 s | 3.88 s | 3.32 s |
| RMS lateral error e1 | 2.09 cm | 2.06 cm | 2.13 cm |
| Max \|e1\| | 4.29 cm | 3.87 cm | 4.29 cm |
| RMS heading error e2 | 0.1704 rad | 0.1573 rad | 0.1849 rad |
| Max \|e2\| | 0.2283 rad | 0.1996 rad | 0.2283 rad |
| RMS steering | 0.3408 rad | 0.3293 rad | 0.3545 rad |
| RMS steering rate | 0.162 rad/s | 0.197 rad/s | 0.108 rad/s |
| Mean speed (measured) | 1.68 m/s | 1.56 m/s | 1.82 m/s |
| RMS speed error | 0.524 m/s | 0.681 m/s | 0.176 m/s |
| Steering saturated | 66.3 % of the time | 52.1 % of the time | 83.2 % of the time |

Laps completed: 2

## Files

- `DBM_LQG_Circle_Vx_2.0mps_trajectory.png`: reference vs actual trajectory, errors, steering and speed (grey: stopping phase)
- `DBM_LQG_Circle_Vx_2.0mps_estimation.png`: measured vs estimated error states and Kalman filter innovations
- `DBM_LQG_Circle_Vx_2.0mps_data.csv`: one row per control step; columns: t, x, y, yaw, vx, vy, yaw_rate, x_cg, y_cg, s, progress, e1, e1_dot, e2, e2_dot, kappa, delta, speed_cmd, r_imu, x_odom, y_odom, yaw_odom, e1_meas, e2_meas, e2_dot_meas, e1_hat, e1_dot_hat, e2_hat, e2_dot_hat, innov_e1, innov_e2, innov_e2_dot, P11, P22, P33, P44, K1, K2, K3, K4, delta_fb, delta_ff
- `DBM_LQG_Circle_Vx_2.0mps_reference_path.csv`: x, y, yaw, kappa of the reference path
- `DBM_LQG_Circle_Vx_2.0mps_metrics.json`: experiment metadata and metrics
- `DBM_LQG_Circle_Vx_2.0mps_model.json`: model and controller design at the target speed
