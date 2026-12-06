# Run: DBM_LQG_Circle_Vx_1.0mps

**Description:** DBM_LQG_Circle_Vx_1.0mps, car, 2 laps

## Settings

| Setting | Value |
|---|---|
| Controller | LQG |
| Date | 2026-12-06 14:10:17 |
| Platform | car |
| Run ended | completed |
| Path | /home/cortxlab-2/f1tenth-path-tracking/paths/circle_r1.0m.csv (relative to start pose) |
| Path type | closed loop, 2 lap(s) |
| Path length | 6.28 m |
| Pose topic / frame | /odom / odom |
| Heading source | IMU gyro (pose dead-reckoned from wheel speed + gyro) |
| IMU topic / gyro bias | /sensors/imu (vesc, scale +0.0174533) / +0.0081 rad/s, 0 implausible readings rejected |
| Target speed | 1.0 m/s |
| Control rate | 50.0 Hz |
| Q (diag) | [10.0, 0.0, 1.0, 0.0] |
| R | 1.0 |
| W (diag) | [1e-06, 0.001, 1e-06, 0.01] |
| V (diag) | [0.0001, 0.0001, 0.0025] |
| Measurements | e1, e2, e2_dot (IMU) |
| Min speed (gain scheduling) | 0.5 m/s |
| LQR gain K at target speed | [2.9951, 0.0669, 1.2709, 0.0113] |
| Max steer | 0.36 rad |
| Steering limits (incl. servo range) | [-0.3600, +0.3600] rad |
| CG offset | 0.17145 m |
| Vehicle (m, iz, lf, lr, c_af, c_ar) | 3.74, 0.04712, 0.15875, 0.17145, 47.137, 50.474 |

## Results

| Metric | Full run | Lap 1 | Lap 2 |
|---|---|---|---|
| Duration | 15.06 s | 8.32 s | 6.72 s |
| RMS lateral error e1 | 1.57 cm | 1.63 cm | 1.50 cm |
| Max \|e1\| | 3.71 cm | 3.71 cm | 2.46 cm |
| RMS heading error e2 | 0.1659 rad | 0.1585 rad | 0.1753 rad |
| Max \|e2\| | 0.2302 rad | 0.2302 rad | 0.2103 rad |
| RMS steering | 0.3088 rad | 0.2970 rad | 0.3237 rad |
| RMS steering rate | 0.136 rad/s | 0.160 rad/s | 0.100 rad/s |
| Mean speed (measured) | 0.81 m/s | 0.74 m/s | 0.90 m/s |
| RMS speed error | 0.297 m/s | 0.381 m/s | 0.103 m/s |
| Steering saturated | 5.6 % of the time | 8.2 % of the time | 2.4 % of the time |

Laps completed: 2

## Files

- `DBM_LQG_Circle_Vx_1.0mps_trajectory.png`: reference vs actual trajectory, errors, steering and speed (grey: stopping phase)
- `DBM_LQG_Circle_Vx_1.0mps_estimation.png`: measured vs estimated error states and Kalman filter innovations
- `DBM_LQG_Circle_Vx_1.0mps_data.csv`: one row per control step; columns: t, x, y, yaw, vx, vy, yaw_rate, x_cg, y_cg, s, progress, e1, e1_dot, e2, e2_dot, kappa, delta, speed_cmd, r_imu, x_odom, y_odom, yaw_odom, e1_meas, e2_meas, e2_dot_meas, e1_hat, e1_dot_hat, e2_hat, e2_dot_hat, innov_e1, innov_e2, innov_e2_dot, P11, P22, P33, P44, K1, K2, K3, K4, delta_fb, delta_ff
- `DBM_LQG_Circle_Vx_1.0mps_reference_path.csv`: x, y, yaw, kappa of the reference path
- `DBM_LQG_Circle_Vx_1.0mps_metrics.json`: experiment metadata and metrics
- `DBM_LQG_Circle_Vx_1.0mps_model.json`: model and controller design at the target speed
