# Run: KBM_PurePursuit_Circle_Vx_2.0mps

**Description:** KBM_PurePursuit_Circle_Vx_2.0mps, car, 2 laps

## Settings

| Setting | Value |
|---|---|
| Controller | Pure Pursuit |
| Date | 2026-12-06 14:19:29 |
| Platform | car |
| Run ended | completed |
| Path | /home/cortxlab-2/f1tenth-path-tracking/paths/circle_r1.0m.csv (relative to start pose) |
| Path type | closed loop, 2 lap(s) |
| Path length | 6.28 m |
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
| Duration | 7.52 s | 4.04 s | 3.46 s |
| RMS lateral error e1 | 3.72 cm | 3.70 cm | 3.80 cm |
| Max \|e1\| | 6.44 cm | 6.44 cm | 5.48 cm |
| RMS heading error e2 | 0.1657 rad | 0.1651 rad | 0.1688 rad |
| Max \|e2\| | 0.2588 rad | 0.2588 rad | 0.2012 rad |
| RMS steering | 0.3230 rad | 0.3160 rad | 0.3334 rad |
| RMS steering rate | 0.113 rad/s | 0.138 rad/s | 0.080 rad/s |
| Mean speed (measured) | 1.69 m/s | 1.60 m/s | 1.83 m/s |
| RMS speed error | 0.510 m/s | 0.607 m/s | 0.170 m/s |
| Steering saturated | 8.2 % of the time | 15.7 % of the time | 0.0 % of the time |

Laps completed: 2

## Files

- `KBM_PurePursuit_Circle_Vx_2.0mps_trajectory.png`: reference vs actual trajectory, errors, steering and speed (grey: stopping phase)
- `KBM_PurePursuit_Circle_Vx_2.0mps_data.csv`: one row per control step; columns: t, x, y, yaw, vx, vy, yaw_rate, x_cg, y_cg, s, progress, e1, e1_dot, e2, e2_dot, kappa, delta, speed_cmd, r_imu, x_odom, y_odom, yaw_odom, lookahead, goal_x, goal_y, goal_y_local, kappa_pursuit
- `KBM_PurePursuit_Circle_Vx_2.0mps_reference_path.csv`: x, y, yaw, kappa of the reference path
- `KBM_PurePursuit_Circle_Vx_2.0mps_metrics.json`: experiment metadata and metrics
- `KBM_PurePursuit_Circle_Vx_2.0mps_model.json`: model and controller design at the target speed
