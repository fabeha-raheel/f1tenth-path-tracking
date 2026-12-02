# Run: DBM_LQR_Figure8_Vx_1.5mps

**Description:** DBM_LQR_Figure8_Vx_1.5mps, car, 2 laps

## Settings

| Setting | Value |
|---|---|
| Controller | LQR |
| Date | 2026-12-02 16:25:00 |
| Platform | car |
| Run ended | completed |
| Path | /home/cortxlab-2/f1tenth-path-tracking/paths/figure8_r1.0m.csv (relative to start pose) |
| Path type | closed loop, 2 lap(s) |
| Path length | 12.56 m |
| Pose topic / frame | /odom / odom |
| Heading source | IMU gyro (pose dead-reckoned from wheel speed + gyro) |
| IMU topic / gyro bias | /sensors/imu (vesc, scale +0.0174533) / +0.0076 rad/s, 0 implausible readings rejected |
| Target speed | 1.5 m/s |
| Control rate | 50.0 Hz |
| Q (diag) | [10.0, 0.0, 1.0, 0.0] |
| R | 1.0 |
| Min speed (gain scheduling) | 0.5 m/s |
| LQR gain K at target speed | [2.9210, 0.0954, 1.2675, 0.0164] |
| Max steer | 0.36 rad |
| Steering limits (incl. servo range) | [-0.2624, +0.3125] rad |
| CG offset | 0.17145 m |
| Vehicle (m, iz, lf, lr, c_af, c_ar) | 3.74, 0.04712, 0.15875, 0.17145, 47.137, 50.474 |

## Results

| Metric | Full run | Lap 1 | Lap 2 |
|---|---|---|---|
| Duration | 19.10 s | 9.80 s | 9.28 s |
| RMS lateral error e1 | 7.91 cm | 8.36 cm | 7.41 cm |
| Max \|e1\| | 18.65 cm | 18.65 cm | 14.87 cm |
| RMS heading error e2 | 0.1740 rad | 0.1679 rad | 0.1803 rad |
| Max \|e2\| | 0.4309 rad | 0.2660 rad | 0.4309 rad |
| RMS steering | 0.2410 rad | 0.2346 rad | 0.2476 rad |
| RMS steering rate | 0.605 rad/s | 0.422 rad/s | 0.752 rad/s |
| Mean speed (measured) | 1.32 m/s | 1.28 m/s | 1.36 m/s |
| RMS speed error | 0.263 m/s | 0.340 m/s | 0.143 m/s |
| Steering saturated | 54.7 % of the time | 49.3 % of the time | 60.4 % of the time |

Laps completed: 2

## Files

- `DBM_LQR_Figure8_Vx_1.5mps_trajectory.png`: reference vs actual trajectory, errors, steering and speed (grey: stopping phase)
- `DBM_LQR_Figure8_Vx_1.5mps_data.csv`: one row per control step; columns: t, x, y, yaw, vx, vy, yaw_rate, x_cg, y_cg, s, progress, e1, e1_dot, e2, e2_dot, kappa, delta, speed_cmd, r_imu, x_odom, y_odom, yaw_odom, K1, K2, K3, K4, delta_fb, delta_ff
- `DBM_LQR_Figure8_Vx_1.5mps_reference_path.csv`: x, y, yaw, kappa of the reference path
- `DBM_LQR_Figure8_Vx_1.5mps_metrics.json`: experiment metadata and metrics
- `DBM_LQR_Figure8_Vx_1.5mps_model.json`: model and controller design at the target speed
