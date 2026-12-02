# Run: DBM_LQR_Figure8_Vx_1.0mps

**Description:** DBM_LQR_Figure8_Vx_1.0mps, car, 2 laps

## Settings

| Setting | Value |
|---|---|
| Controller | LQR |
| Date | 2026-12-02 16:19:24 |
| Platform | car |
| Run ended | completed |
| Path | /home/cortxlab-2/f1tenth-path-tracking/paths/figure8_r1.0m.csv (relative to start pose) |
| Path type | closed loop, 2 lap(s) |
| Path length | 12.56 m |
| Pose topic / frame | /odom / odom |
| Heading source | IMU gyro (pose dead-reckoned from wheel speed + gyro) |
| IMU topic / gyro bias | /sensors/imu (vesc, scale +0.0174533) / +0.0076 rad/s, 0 implausible readings rejected |
| Target speed | 1.0 m/s |
| Control rate | 50.0 Hz |
| Q (diag) | [10.0, 0.0, 1.0, 0.0] |
| R | 1.0 |
| Min speed (gain scheduling) | 0.5 m/s |
| LQR gain K at target speed | [2.9951, 0.0669, 1.2709, 0.0113] |
| Max steer | 0.36 rad |
| Steering limits (incl. servo range) | [-0.2624, +0.3125] rad |
| CG offset | 0.17145 m |
| Vehicle (m, iz, lf, lr, c_af, c_ar) | 3.74, 0.04712, 0.15875, 0.17145, 47.137, 50.474 |

## Results

| Metric | Full run | Lap 1 | Lap 2 |
|---|---|---|---|
| Duration | 28.42 s | 14.54 s | 13.86 s |
| RMS lateral error e1 | 6.44 cm | 6.32 cm | 6.57 cm |
| Max \|e1\| | 14.23 cm | 13.95 cm | 14.23 cm |
| RMS heading error e2 | 0.1667 rad | 0.1657 rad | 0.1680 rad |
| Max \|e2\| | 0.2498 rad | 0.2490 rad | 0.2498 rad |
| RMS steering | 0.2330 rad | 0.2317 rad | 0.2349 rad |
| RMS steering rate | 0.362 rad/s | 0.297 rad/s | 0.417 rad/s |
| Mean speed (measured) | 0.88 m/s | 0.86 m/s | 0.90 m/s |
| RMS speed error | 0.159 m/s | 0.188 m/s | 0.104 m/s |
| Steering saturated | 44.5 % of the time | 44.1 % of the time | 45.1 % of the time |

Laps completed: 2

## Files

- `DBM_LQR_Figure8_Vx_1.0mps_trajectory.png`: reference vs actual trajectory, errors, steering and speed (grey: stopping phase)
- `DBM_LQR_Figure8_Vx_1.0mps_data.csv`: one row per control step; columns: t, x, y, yaw, vx, vy, yaw_rate, x_cg, y_cg, s, progress, e1, e1_dot, e2, e2_dot, kappa, delta, speed_cmd, r_imu, x_odom, y_odom, yaw_odom, K1, K2, K3, K4, delta_fb, delta_ff
- `DBM_LQR_Figure8_Vx_1.0mps_reference_path.csv`: x, y, yaw, kappa of the reference path
- `DBM_LQR_Figure8_Vx_1.0mps_metrics.json`: experiment metadata and metrics
- `DBM_LQR_Figure8_Vx_1.0mps_model.json`: model and controller design at the target speed
