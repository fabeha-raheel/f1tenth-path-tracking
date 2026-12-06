# Run: KBM_PurePursuit_Circle_Vx_1.5mps

**Description:** KBM_PurePursuit_Circle_Vx_1.5mps, car, 2 laps

## Settings

| Setting | Value |
|---|---|
| Controller | Pure Pursuit |
| Date | 2026-12-06 14:19:04 |
| Platform | car |
| Run ended | completed |
| Path | /home/cortxlab-2/f1tenth-path-tracking/paths/circle_r1.0m.csv (relative to start pose) |
| Path type | closed loop, 2 lap(s) |
| Path length | 6.28 m |
| Pose topic / frame | /odom / odom |
| Heading source | IMU gyro (pose dead-reckoned from wheel speed + gyro) |
| IMU topic / gyro bias | /sensors/imu (vesc, scale +0.0174533) / +0.0078 rad/s, 0 implausible readings rejected |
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
| Duration | 9.82 s | 5.18 s | 4.62 s |
| RMS lateral error e1 | 2.25 cm | 2.05 cm | 2.46 cm |
| Max \|e1\| | 4.07 cm | 3.92 cm | 4.07 cm |
| RMS heading error e2 | 0.1666 rad | 0.1632 rad | 0.1703 rad |
| Max \|e2\| | 0.2196 rad | 0.2196 rad | 0.2002 rad |
| RMS steering | 0.3173 rad | 0.3102 rad | 0.3251 rad |
| RMS steering rate | 0.100 rad/s | 0.122 rad/s | 0.068 rad/s |
| Mean speed (measured) | 1.28 m/s | 1.21 m/s | 1.35 m/s |
| RMS speed error | 0.337 m/s | 0.443 m/s | 0.146 m/s |
| Steering saturated | 0.0 % of the time | 0.0 % of the time | 0.0 % of the time |

Laps completed: 2

## Files

- `KBM_PurePursuit_Circle_Vx_1.5mps_trajectory.png`: reference vs actual trajectory, errors, steering and speed (grey: stopping phase)
- `KBM_PurePursuit_Circle_Vx_1.5mps_data.csv`: one row per control step; columns: t, x, y, yaw, vx, vy, yaw_rate, x_cg, y_cg, s, progress, e1, e1_dot, e2, e2_dot, kappa, delta, speed_cmd, r_imu, x_odom, y_odom, yaw_odom, lookahead, goal_x, goal_y, goal_y_local, kappa_pursuit
- `KBM_PurePursuit_Circle_Vx_1.5mps_reference_path.csv`: x, y, yaw, kappa of the reference path
- `KBM_PurePursuit_Circle_Vx_1.5mps_metrics.json`: experiment metadata and metrics
- `KBM_PurePursuit_Circle_Vx_1.5mps_model.json`: model and controller design at the target speed
