# Run: DBM_LQR_Circle_Vx_1.5mps

**Description:** DBM_LQR_Circle_Vx_1.5mps, car, 2 laps

## Settings

| Setting | Value |
|---|---|
| Controller | LQR |
| Date | 2026-12-06 14:09:17 |
| Platform | car |
| Run ended | completed |
| Path | /home/cortxlab-2/f1tenth-path-tracking/paths/circle_r1.0m.csv (relative to start pose) |
| Path type | closed loop, 2 lap(s) |
| Path length | 6.28 m |
| Pose topic / frame | /odom / odom |
| Heading source | IMU gyro (pose dead-reckoned from wheel speed + gyro) |
| IMU topic / gyro bias | /sensors/imu (vesc, scale +0.0174533) / +0.0077 rad/s, 0 implausible readings rejected |
| Target speed | 1.5 m/s |
| Control rate | 50.0 Hz |
| Q (diag) | [10.0, 0.0, 1.0, 0.0] |
| R | 1.0 |
| Min speed (gain scheduling) | 0.5 m/s |
| LQR gain K at target speed | [2.9210, 0.0954, 1.2675, 0.0164] |
| Max steer | 0.36 rad |
| Steering limits (incl. servo range) | [-0.3600, +0.3600] rad |
| CG offset | 0.17145 m |
| Vehicle (m, iz, lf, lr, c_af, c_ar) | 3.74, 0.04712, 0.15875, 0.17145, 47.137, 50.474 |

## Results

| Metric | Full run | Lap 1 | Lap 2 |
|---|---|---|---|
| Duration | 9.52 s | 5.06 s | 4.44 s |
| RMS lateral error e1 | 1.40 cm | 1.32 cm | 1.48 cm |
| Max \|e1\| | 2.20 cm | 2.05 cm | 2.20 cm |
| RMS heading error e2 | 0.1683 rad | 0.1627 rad | 0.1754 rad |
| Max \|e2\| | 0.1975 rad | 0.1971 rad | 0.1975 rad |
| RMS steering | 0.3278 rad | 0.3211 rad | 0.3370 rad |
| RMS steering rate | 0.268 rad/s | 0.310 rad/s | 0.217 rad/s |
| Mean speed (measured) | 1.27 m/s | 1.22 m/s | 1.35 m/s |
| RMS speed error | 0.343 m/s | 0.421 m/s | 0.148 m/s |
| Steering saturated | 17.2 % of the time | 12.7 % of the time | 22.4 % of the time |

Laps completed: 2

## Files

- `DBM_LQR_Circle_Vx_1.5mps_trajectory.png`: reference vs actual trajectory, errors, steering and speed (grey: stopping phase)
- `DBM_LQR_Circle_Vx_1.5mps_data.csv`: one row per control step; columns: t, x, y, yaw, vx, vy, yaw_rate, x_cg, y_cg, s, progress, e1, e1_dot, e2, e2_dot, kappa, delta, speed_cmd, r_imu, x_odom, y_odom, yaw_odom, K1, K2, K3, K4, delta_fb, delta_ff
- `DBM_LQR_Circle_Vx_1.5mps_reference_path.csv`: x, y, yaw, kappa of the reference path
- `DBM_LQR_Circle_Vx_1.5mps_metrics.json`: experiment metadata and metrics
- `DBM_LQR_Circle_Vx_1.5mps_model.json`: model and controller design at the target speed
