# Run: DBM_LQG_Circle_Vx_1.5mps

**Description:** DBM_LQG_Circle_Vx_1.5mps, car, 2 laps

## Settings

| Setting | Value |
|---|---|
| Controller | LQG |
| Date | 2026-12-02 15:27:14 |
| Platform | car |
| Run ended | completed |
| Path | /home/cortxlab-2/f1tenth-path-tracking/paths/circle_r1.0m.csv (relative to start pose) |
| Path type | closed loop, 2 lap(s) |
| Path length | 6.28 m |
| Pose topic / frame | /odom / odom |
| Target speed | 1.5 m/s |
| Control rate | 50.0 Hz |
| Q (diag) | [10.0, 0.0, 1.0, 0.0] |
| R | 1.0 |
| W (diag) | [1e-06, 0.001, 1e-06, 0.01] |
| V (diag) | [0.0001, 0.0001, 0.0025] |
| Measurements | e1, e2, e2_dot (IMU) |
| IMU topic / gyro bias | /sensors/imu (vesc, scale +0.0174533) / +0.0080 rad/s, 0 implausible readings rejected |
| Min speed (gain scheduling) | 0.5 m/s |
| LQR gain K at target speed | [2.9210, 0.0954, 1.2675, 0.0164] |
| Max steer | 0.36 rad |
| CG offset | 0.17145 m |
| Vehicle (m, iz, lf, lr, c_af, c_ar) | 3.74, 0.04712, 0.15875, 0.17145, 47.137, 50.474 |

## Results

| Metric | Full run | Lap 1 | Lap 2 |
|---|---|---|---|
| Duration | 9.32 s | 4.96 s | 4.34 s |
| RMS lateral error e1 | 4.70 cm | 4.44 cm | 4.98 cm |
| Max \|e1\| | 5.15 cm | 5.15 cm | 5.13 cm |
| RMS heading error e2 | 0.1577 rad | 0.1490 rad | 0.1671 rad |
| Max \|e2\| | 0.1734 rad | 0.1722 rad | 0.1734 rad |
| RMS steering | 0.2528 rad | 0.2454 rad | 0.2609 rad |
| RMS steering rate | 0.068 rad/s | 0.077 rad/s | 0.057 rad/s |
| Mean speed (measured) | 1.26 m/s | 1.19 m/s | 1.34 m/s |
| RMS speed error | 0.355 m/s | 0.461 m/s | 0.165 m/s |
| Steering saturated | 0.0 % of the time | 0.0 % of the time | 0.0 % of the time |

Laps completed: 2

## Files

- `DBM_LQG_Circle_Vx_1.5mps_trajectory.png`: reference vs actual trajectory, errors, steering and speed (grey: stopping phase)
- `DBM_LQG_Circle_Vx_1.5mps_estimation.png`: measured vs estimated error states and Kalman filter innovations
- `DBM_LQG_Circle_Vx_1.5mps_data.csv`: one row per control step; columns: t, x, y, yaw, vx, vy, yaw_rate, x_cg, y_cg, s, progress, e1, e1_dot, e2, e2_dot, kappa, delta, speed_cmd, r_imu, e1_meas, e2_meas, e2_dot_meas, e1_hat, e1_dot_hat, e2_hat, e2_dot_hat, innov_e1, innov_e2, innov_e2_dot, P11, P22, P33, P44, K1, K2, K3, K4, delta_fb, delta_ff
- `DBM_LQG_Circle_Vx_1.5mps_reference_path.csv`: x, y, yaw, kappa of the reference path
- `DBM_LQG_Circle_Vx_1.5mps_metrics.json`: experiment metadata and metrics
- `DBM_LQG_Circle_Vx_1.5mps_model.json`: model and controller design at the target speed
