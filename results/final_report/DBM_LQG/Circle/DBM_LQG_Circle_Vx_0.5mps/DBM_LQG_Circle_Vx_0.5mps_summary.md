# Run: DBM_LQG_Circle_Vx_0.5mps

**Description:** DBM_LQG_Circle_Vx_0.5mps, car, 2 laps

## Settings

| Setting | Value |
|---|---|
| Controller | LQG |
| Date | 2026-12-02 14:11:15 |
| Platform | car |
| Run ended | completed |
| Path | /home/cortxlab-2/f1tenth-path-tracking/paths/circle_r1.0m.csv (relative to start pose) |
| Path type | closed loop, 2 lap(s) |
| Path length | 6.28 m |
| Pose topic / frame | /odom / odom |
| Target speed | 0.5 m/s |
| Control rate | 50.0 Hz |
| Q (diag) | [10.0, 0.0, 1.0, 0.0] |
| R | 1.0 |
| W (diag) | [1e-06, 0.001, 1e-06, 0.01] |
| V (diag) | [0.0001, 0.0001, 0.0025] |
| Measurements | e1, e2, e2_dot (IMU) |
| IMU topic / gyro bias | /sensors/imu/raw / +0.4500 rad/s |
| Min speed (gain scheduling) | 0.5 m/s |
| LQR gain K at target speed | [3.0760, 0.0349, 1.2804, 0.0058] |
| Max steer | 0.36 rad |
| CG offset | 0.17145 m |
| Vehicle (m, iz, lf, lr, c_af, c_ar) | 3.74, 0.04712, 0.15875, 0.17145, 47.137, 50.474 |

## Results

| Metric | Full run | Lap 1 | Lap 2 |
|---|---|---|---|
| Duration | 22.60 s | 11.80 s | 10.78 s |
| RMS lateral error e1 | 4.68 cm | 4.44 cm | 4.92 cm |
| Max \|e1\| | 5.09 cm | 4.99 cm | 5.09 cm |
| RMS heading error e2 | 0.1671 rad | 0.1589 rad | 0.1756 rad |
| Max \|e2\| | 0.1803 rad | 0.1789 rad | 0.1803 rad |
| RMS steering | 0.2541 rad | 0.2475 rad | 0.2612 rad |
| RMS steering rate | 0.083 rad/s | 0.085 rad/s | 0.081 rad/s |
| Mean speed (measured) | 0.52 m/s | 0.50 m/s | 0.54 m/s |
| RMS speed error | 0.096 m/s | 0.126 m/s | 0.043 m/s |
| Steering saturated | 0.0 % of the time | 0.0 % of the time | 0.0 % of the time |

Laps completed: 2

## Files

- `DBM_LQG_Circle_Vx_0.5mps_trajectory.png`: reference vs actual trajectory, errors, steering and speed (grey: stopping phase)
- `DBM_LQG_Circle_Vx_0.5mps_estimation.png`: measured vs estimated error states and Kalman filter innovations
- `DBM_LQG_Circle_Vx_0.5mps_data.csv`: one row per control step; columns: t, x, y, yaw, vx, vy, yaw_rate, x_cg, y_cg, s, progress, e1, e1_dot, e2, e2_dot, kappa, delta, speed_cmd, r_imu, e1_meas, e2_meas, e2_dot_meas, e1_hat, e1_dot_hat, e2_hat, e2_dot_hat, innov_e1, innov_e2, innov_e2_dot, P11, P22, P33, P44, K1, K2, K3, K4, delta_fb, delta_ff
- `DBM_LQG_Circle_Vx_0.5mps_reference_path.csv`: x, y, yaw, kappa of the reference path
- `DBM_LQG_Circle_Vx_0.5mps_metrics.json`: experiment metadata and metrics
- `DBM_LQG_Circle_Vx_0.5mps_model.json`: model and controller design at the target speed
