# Run: KBM_PurePursuit_Figure8_Vx_2.0mps

**Description:** KBM_PurePursuit_Figure8_Vx_2.0mps, car, 2 laps

## Settings

| Setting | Value |
|---|---|
| Controller | Pure Pursuit |
| Date | 2026-12-06 14:21:30 |
| Platform | car |
| Run ended | completed |
| Path | /home/cortxlab-2/f1tenth-path-tracking/paths/figure8_r1.0m.csv (relative to start pose) |
| Path type | closed loop, 2 lap(s) |
| Path length | 12.56 m |
| Pose topic / frame | /odom / odom |
| Heading source | IMU gyro (pose dead-reckoned from wheel speed + gyro) |
| IMU topic / gyro bias | /sensors/imu (vesc, scale +0.0174533) / +0.0079 rad/s, 0 implausible readings rejected |
| Target speed | 2.0 m/s |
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
| Duration | 14.70 s | 7.70 s | 6.98 s |
| RMS lateral error e1 | 5.34 cm | 4.46 cm | 6.18 cm |
| Max \|e1\| | 13.39 cm | 7.84 cm | 13.39 cm |
| RMS heading error e2 | 0.1812 rad | 0.1738 rad | 0.1892 rad |
| Max \|e2\| | 0.3160 rad | 0.2745 rad | 0.3160 rad |
| RMS steering | 0.3177 rad | 0.3142 rad | 0.3217 rad |
| RMS steering rate | 0.432 rad/s | 0.389 rad/s | 0.468 rad/s |
| Mean speed (measured) | 1.75 m/s | 1.66 m/s | 1.84 m/s |
| RMS speed error | 0.423 m/s | 0.555 m/s | 0.159 m/s |
| Steering saturated | 30.2 % of the time | 26.2 % of the time | 34.6 % of the time |

Laps completed: 2

## Files

- `KBM_PurePursuit_Figure8_Vx_2.0mps_trajectory.png`: reference vs actual trajectory, errors, steering and speed (grey: stopping phase)
- `KBM_PurePursuit_Figure8_Vx_2.0mps_data.csv`: one row per control step; columns: t, x, y, yaw, vx, vy, yaw_rate, x_cg, y_cg, s, progress, e1, e1_dot, e2, e2_dot, kappa, delta, speed_cmd, r_imu, x_odom, y_odom, yaw_odom, lookahead, goal_x, goal_y, goal_y_local, kappa_pursuit
- `KBM_PurePursuit_Figure8_Vx_2.0mps_reference_path.csv`: x, y, yaw, kappa of the reference path
- `KBM_PurePursuit_Figure8_Vx_2.0mps_metrics.json`: experiment metadata and metrics
- `KBM_PurePursuit_Figure8_Vx_2.0mps_model.json`: model and controller design at the target speed
