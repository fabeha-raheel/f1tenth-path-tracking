# Run: DBM_LQR_Figure8_Vx_1.0mps

**Description:** DBM_LQR_Figure8_Vx_1.0mps, car, 2 laps

## Settings

| Setting | Value |
|---|---|
| Controller | LQR |
| Date | 2026-12-06 14:12:30 |
| Platform | car |
| Run ended | completed |
| Path | /home/cortxlab-2/f1tenth-path-tracking/paths/figure8_r1.0m.csv (relative to start pose) |
| Path type | closed loop, 2 lap(s) |
| Path length | 12.56 m |
| Pose topic / frame | /odom / odom |
| Heading source | IMU gyro (pose dead-reckoned from wheel speed + gyro) |
| IMU topic / gyro bias | /sensors/imu (vesc, scale +0.0174533) / +0.0080 rad/s, 0 implausible readings rejected |
| Target speed | 1.0 m/s |
| Control rate | 50.0 Hz |
| Q (diag) | [10.0, 0.0, 1.0, 0.0] |
| R | 1.0 |
| Min speed (gain scheduling) | 0.5 m/s |
| LQR gain K at target speed | [2.9951, 0.0669, 1.2709, 0.0113] |
| Max steer | 0.36 rad |
| Steering limits (incl. servo range) | [-0.3600, +0.3600] rad |
| CG offset | 0.17145 m |
| Vehicle (m, iz, lf, lr, c_af, c_ar) | 3.74, 0.04712, 0.15875, 0.17145, 47.137, 50.474 |

## Results

| Metric | Full run | Lap 1 | Lap 2 |
|---|---|---|---|
| Duration | 27.94 s | 14.30 s | 13.62 s |
| RMS lateral error e1 | 0.90 cm | 0.92 cm | 0.88 cm |
| Max \|e1\| | 1.62 cm | 1.55 cm | 1.62 cm |
| RMS heading error e2 | 0.1661 rad | 0.1655 rad | 0.1667 rad |
| Max \|e2\| | 0.2092 rad | 0.2004 rad | 0.2092 rad |
| RMS steering | 0.3145 rad | 0.3116 rad | 0.3174 rad |
| RMS steering rate | 0.426 rad/s | 0.383 rad/s | 0.465 rad/s |
| Mean speed (measured) | 0.88 m/s | 0.86 m/s | 0.90 m/s |
| RMS speed error | 0.157 m/s | 0.196 m/s | 0.103 m/s |
| Steering saturated | 4.4 % of the time | 2.7 % of the time | 6.2 % of the time |

Laps completed: 2

## Files

- `DBM_LQR_Figure8_Vx_1.0mps_trajectory.png`: reference vs actual trajectory, errors, steering and speed (grey: stopping phase)
- `DBM_LQR_Figure8_Vx_1.0mps_data.csv`: one row per control step; columns: t, x, y, yaw, vx, vy, yaw_rate, x_cg, y_cg, s, progress, e1, e1_dot, e2, e2_dot, kappa, delta, speed_cmd, r_imu, x_odom, y_odom, yaw_odom, K1, K2, K3, K4, delta_fb, delta_ff
- `DBM_LQR_Figure8_Vx_1.0mps_reference_path.csv`: x, y, yaw, kappa of the reference path
- `DBM_LQR_Figure8_Vx_1.0mps_metrics.json`: experiment metadata and metrics
- `DBM_LQR_Figure8_Vx_1.0mps_model.json`: model and controller design at the target speed
