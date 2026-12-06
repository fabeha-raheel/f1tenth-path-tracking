# Run: KBM_PurePursuit_Figure8_Vx_1.5mps

**Description:** KBM_PurePursuit_Figure8_Vx_1.5mps, car, 2 laps

## Settings

| Setting | Value |
|---|---|
| Controller | Pure Pursuit |
| Date | 2026-12-06 14:20:58 |
| Platform | car |
| Run ended | completed |
| Path | /home/cortxlab-2/f1tenth-path-tracking/paths/figure8_r1.0m.csv (relative to start pose) |
| Path type | closed loop, 2 lap(s) |
| Path length | 12.56 m |
| Pose topic / frame | /odom / odom |
| Heading source | IMU gyro (pose dead-reckoned from wheel speed + gyro) |
| IMU topic / gyro bias | /sensors/imu (vesc, scale +0.0174533) / +0.0081 rad/s, 0 implausible readings rejected |
| Target speed | 1.5 m/s |
| Control rate | 50.0 Hz |
| Lookahead | 0.8 m |
| Lookahead gain | 0.0 s |
| Lookahead limits | [0.3, 3.0] m |
| Max steer | 0.36 rad |
| Steering limits (incl. servo range) | [-0.3600, +0.3600] rad |
| CG offset | 0.17145 m |
| Vehicle (m, iz, lf, lr, c_af, c_ar) | 3.74, 0.04712, 0.15875, 0.17145, 47.137, 50.474 |

## Results

| Metric | Full run | Lap 1 | Lap 2 |
|---|---|---|---|
| Duration | 19.00 s | 9.84 s | 9.14 s |
| RMS lateral error e1 | 3.24 cm | 3.11 cm | 3.37 cm |
| Max \|e1\| | 7.44 cm | 6.89 cm | 7.44 cm |
| RMS heading error e2 | 0.1820 rad | 0.1784 rad | 0.1861 rad |
| Max \|e2\| | 0.2882 rad | 0.2761 rad | 0.2882 rad |
| RMS steering | 0.3082 rad | 0.3053 rad | 0.3115 rad |
| RMS steering rate | 0.309 rad/s | 0.294 rad/s | 0.321 rad/s |
| Mean speed (measured) | 1.32 m/s | 1.28 m/s | 1.36 m/s |
| RMS speed error | 0.268 m/s | 0.342 m/s | 0.137 m/s |
| Steering saturated | 8.5 % of the time | 6.9 % of the time | 10.3 % of the time |

Laps completed: 2

## Files

- `KBM_PurePursuit_Figure8_Vx_1.5mps_trajectory.png`: reference vs actual trajectory, errors, steering and speed (grey: stopping phase)
- `KBM_PurePursuit_Figure8_Vx_1.5mps_data.csv`: one row per control step; columns: t, x, y, yaw, vx, vy, yaw_rate, x_cg, y_cg, s, progress, e1, e1_dot, e2, e2_dot, kappa, delta, speed_cmd, r_imu, x_odom, y_odom, yaw_odom, lookahead, goal_x, goal_y, goal_y_local, kappa_pursuit
- `KBM_PurePursuit_Figure8_Vx_1.5mps_reference_path.csv`: x, y, yaw, kappa of the reference path
- `KBM_PurePursuit_Figure8_Vx_1.5mps_metrics.json`: experiment metadata and metrics
- `KBM_PurePursuit_Figure8_Vx_1.5mps_model.json`: model and controller design at the target speed
