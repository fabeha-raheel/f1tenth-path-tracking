# Run: lqr_circle_r1.0m

**Description:** bench test, wheels off ground, 1 m/s

## Settings

| Setting | Value |
|---|---|
| Controller | LQR |
| Date | 2026-11-29 16:52:01 |
| Platform | car |
| Run ended | interrupted before completion |
| Path | /home/cortxlab-2/f1tenth-path-tracking/paths/circle_r1.0m.csv (relative to start pose) |
| Path type | closed loop, 1 lap(s) |
| Path length | 6.28 m |
| Pose topic / frame | /odom / odom |
| Target speed | 1.0 m/s |
| Control rate | 50.0 Hz |
| Q (diag) | [10.0, 0.0, 1.0, 0.0] |
| R | 1.0 |
| Max steer | 0.36 rad |
| CG offset | 0.17145 m |
| Vehicle (m, iz, lf, lr, c_af, c_ar) | 3.74, 0.04712, 0.15875, 0.17145, 47.137, 50.474 |

## Results

| Metric | Value |
|---|---|
| Duration | 28.06 s |
| Distance travelled (odometry) | 3.20 m |
| RMS lateral error e1 | 0.0485 m |
| Max \|e1\| | 0.1376 m |
| RMS heading error e2 | 0.2337 rad |
| Max \|e2\| | 0.5331 rad |
| Mean speed (measured, while driving) | 0.07 m/s |
| Steering saturated | 20.7 % of the time |

## Files

- `trajectory.png`: reference vs actual trajectory, errors, steering and speed (grey: stopping phase)
- `data.csv`: one row per control step; columns: t, x, y, yaw, vx, vy, yaw_rate, x_cg, y_cg, s, progress, e1, e1_dot, e2, e2_dot, kappa, delta, speed_cmd
- `reference_path.csv`: x, y, yaw, kappa of the reference path
