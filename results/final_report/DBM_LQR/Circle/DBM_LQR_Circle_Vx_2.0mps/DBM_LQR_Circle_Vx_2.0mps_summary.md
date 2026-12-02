# Run: DBM_LQR_Circle_Vx_2.0mps

**Description:** DBM_LQR_Circle_Vx_2.0mps, car, 2 laps

## Settings

| Setting | Value |
|---|---|
| Controller | LQR |
| Date | 2026-12-02 14:48:20 |
| Platform | car |
| Run ended | completed |
| Path | /home/cortxlab-2/f1tenth-path-tracking/paths/circle_r1.0m.csv (relative to start pose) |
| Path type | closed loop, 2 lap(s) |
| Path length | 6.28 m |
| Pose topic / frame | /odom / odom |
| Target speed | 2.0 m/s |
| Control rate | 50.0 Hz |
| Q (diag) | [10.0, 0.0, 1.0, 0.0] |
| R | 1.0 |
| Min speed (gain scheduling) | 0.5 m/s |
| LQR gain K at target speed | [2.8546, 0.1202, 1.2690, 0.0211] |
| Max steer | 0.36 rad |
| CG offset | 0.17145 m |
| Vehicle (m, iz, lf, lr, c_af, c_ar) | 3.74, 0.04712, 0.15875, 0.17145, 47.137, 50.474 |

## Results

| Metric | Full run | Lap 1 | Lap 2 |
|---|---|---|---|
| Duration | 7.08 s | 3.84 s | 3.22 s |
| RMS lateral error e1 | 4.42 cm | 4.15 cm | 4.69 cm |
| Max \|e1\| | 4.73 cm | 4.71 cm | 4.73 cm |
| RMS heading error e2 | 0.1544 rad | 0.1475 rad | 0.1616 rad |
| Max \|e2\| | 0.1634 rad | 0.1634 rad | 0.1634 rad |
| RMS steering | 0.2542 rad | 0.2489 rad | 0.2598 rad |
| RMS steering rate | 0.184 rad/s | 0.236 rad/s | 0.099 rad/s |
| Mean speed (measured) | 1.72 m/s | 1.64 m/s | 1.81 m/s |
| RMS speed error | 0.409 m/s | 0.535 m/s | 0.190 m/s |
| Steering saturated | 0.0 % of the time | 0.0 % of the time | 0.0 % of the time |

Laps completed: 2

## Files

- `DBM_LQR_Circle_Vx_2.0mps_trajectory.png`: reference vs actual trajectory, errors, steering and speed (grey: stopping phase)
- `DBM_LQR_Circle_Vx_2.0mps_data.csv`: one row per control step; columns: t, x, y, yaw, vx, vy, yaw_rate, x_cg, y_cg, s, progress, e1, e1_dot, e2, e2_dot, kappa, delta, speed_cmd, K1, K2, K3, K4, delta_fb, delta_ff
- `DBM_LQR_Circle_Vx_2.0mps_reference_path.csv`: x, y, yaw, kappa of the reference path
- `DBM_LQR_Circle_Vx_2.0mps_metrics.json`: experiment metadata and metrics
- `DBM_LQR_Circle_Vx_2.0mps_model.json`: model and controller design at the target speed
