# Run: DBM_LQG_Figure8_Vx_2.0mps

**Description:** DBM_LQG_Figure8_Vx_2.0mps, car, 2 laps

## Settings

| Setting | Value |
|---|---|
| Controller | LQG |
| Date | 2026-12-06 14:17:36 |
| Platform | car |
| Run ended | completed |
| Path | /home/cortxlab-2/f1tenth-path-tracking/paths/figure8_r1.0m.csv (relative to start pose) |
| Path type | closed loop, 2 lap(s) |
| Path length | 12.56 m |
| Pose topic / frame | /odom / odom |
| Heading source | IMU gyro (pose dead-reckoned from wheel speed + gyro) |
| IMU topic / gyro bias | /sensors/imu (vesc, scale +0.0174533) / +0.0078 rad/s, 0 implausible readings rejected |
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
| Duration | 14.20 s | 7.36 s | 6.82 s |
| RMS lateral error e1 | 3.60 cm | 2.96 cm | 4.19 cm |
| Max \|e1\| | 9.15 cm | 7.50 cm | 9.15 cm |
| RMS heading error e2 | 0.1618 rad | 0.1608 rad | 0.1631 rad |
| Max \|e2\| | 0.2354 rad | 0.2268 rad | 0.2354 rad |
| RMS steering | 0.3370 rad | 0.3322 rad | 0.3425 rad |
| RMS steering rate | 0.707 rad/s | 0.636 rad/s | 0.761 rad/s |
| Mean speed (measured) | 1.76 m/s | 1.69 m/s | 1.83 m/s |
| RMS speed error | 0.385 m/s | 0.500 m/s | 0.166 m/s |
| Steering saturated | 70.9 % of the time | 67.1 % of the time | 75.1 % of the time |

Laps completed: 2

## Files

- `DBM_LQG_Figure8_Vx_2.0mps_trajectory.png`: reference vs actual trajectory, errors, steering and speed (grey: stopping phase)
- `DBM_LQG_Figure8_Vx_2.0mps_estimation.png`: measured vs estimated error states and Kalman filter innovations
- `DBM_LQG_Figure8_Vx_2.0mps_data.csv`: one row per control step; columns: t, x, y, yaw, vx, vy, yaw_rate, x_cg, y_cg, s, progress, e1, e1_dot, e2, e2_dot, kappa, delta, speed_cmd, r_imu, x_odom, y_odom, yaw_odom, e1_meas, e2_meas, e2_dot_meas, e1_hat, e1_dot_hat, e2_hat, e2_dot_hat, innov_e1, innov_e2, innov_e2_dot, P11, P22, P33, P44, K1, K2, K3, K4, delta_fb, delta_ff
- `DBM_LQG_Figure8_Vx_2.0mps_reference_path.csv`: x, y, yaw, kappa of the reference path
- `DBM_LQG_Figure8_Vx_2.0mps_metrics.json`: experiment metadata and metrics
- `DBM_LQG_Figure8_Vx_2.0mps_model.json`: model and controller design at the target speed
