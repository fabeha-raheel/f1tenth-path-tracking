# Run: DBM_LQR_Circle_Vx_1.5mps

**Description:** DBM_LQR_Circle_Vx_1.5mps, car, 2 laps

## Settings

| Setting | Value |
|---|---|
| Controller | LQR |
| Date | 2026-12-02 14:10:19 |
| Platform | car |
| Run ended | completed |
| Path | /home/cortxlab-2/f1tenth-path-tracking/paths/circle_r1.0m.csv (relative to start pose) |
| Path type | closed loop, 2 lap(s) |
| Path length | 6.28 m |
| Pose topic / frame | /odom / odom |
| Target speed | 1.5 m/s |
| Control rate | 50.0 Hz |
| Q (diag) | [10.0, 0.0, 1.0, 0.0] |
| R | 1.0 |
| Min speed (gain scheduling) | 0.5 m/s |
| LQR gain K at target speed | [2.9210, 0.0954, 1.2675, 0.0164] |
| Max steer | 0.36 rad |
| CG offset | 0.17145 m |
| Vehicle (m, iz, lf, lr, c_af, c_ar) | 3.74, 0.04712, 0.15875, 0.17145, 47.137, 50.474 |

## Results

| Metric | Full run | Lap 1 | Lap 2 |
|---|---|---|---|
| Duration | 8.42 s | 4.38 s | 4.02 s |
| RMS lateral error e1 | 3.70 cm | 3.54 cm | 3.88 cm |
| Max \|e1\| | 3.90 cm | 3.89 cm | 3.90 cm |
| RMS heading error e2 | 0.1572 rad | 0.1506 rad | 0.1640 rad |
| Max \|e2\| | 0.1656 rad | 0.1656 rad | 0.1655 rad |
| RMS steering | 0.2516 rad | 0.2458 rad | 0.2578 rad |
| RMS steering rate | 0.120 rad/s | 0.136 rad/s | 0.098 rad/s |
| Mean speed (measured) | 1.41 m/s | 1.36 m/s | 1.46 m/s |
| RMS speed error | 0.249 m/s | 0.343 m/s | 0.043 m/s |
| Steering saturated | 0.0 % of the time | 0.0 % of the time | 0.0 % of the time |

Laps completed: 2

## Files

- `DBM_LQR_Circle_Vx_1.5mps_trajectory.png`: reference vs actual trajectory, errors, steering and speed (grey: stopping phase)
- `DBM_LQR_Circle_Vx_1.5mps_data.csv`: one row per control step; columns: t, x, y, yaw, vx, vy, yaw_rate, x_cg, y_cg, s, progress, e1, e1_dot, e2, e2_dot, kappa, delta, speed_cmd, K1, K2, K3, K4, delta_fb, delta_ff
- `DBM_LQR_Circle_Vx_1.5mps_reference_path.csv`: x, y, yaw, kappa of the reference path
- `DBM_LQR_Circle_Vx_1.5mps_metrics.json`: experiment metadata and metrics
- `DBM_LQR_Circle_Vx_1.5mps_model.json`: model and controller design at the target speed
