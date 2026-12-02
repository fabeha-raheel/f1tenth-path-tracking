# Run: DBM_LQR_Circle_Vx_1.0mps

**Description:** DBM_LQR_Circle_Vx_1.0mps, car, 2 laps

## Settings

| Setting | Value |
|---|---|
| Controller | LQR |
| Date | 2026-12-02 14:09:58 |
| Platform | car |
| Run ended | completed |
| Path | /home/cortxlab-2/f1tenth-path-tracking/paths/circle_r1.0m.csv (relative to start pose) |
| Path type | closed loop, 2 lap(s) |
| Path length | 6.28 m |
| Pose topic / frame | /odom / odom |
| Target speed | 1.0 m/s |
| Control rate | 50.0 Hz |
| Q (diag) | [10.0, 0.0, 1.0, 0.0] |
| R | 1.0 |
| Min speed (gain scheduling) | 0.5 m/s |
| LQR gain K at target speed | [2.9951, 0.0669, 1.2709, 0.0113] |
| Max steer | 0.36 rad |
| CG offset | 0.17145 m |
| Vehicle (m, iz, lf, lr, c_af, c_ar) | 3.74, 0.04712, 0.15875, 0.17145, 47.137, 50.474 |

## Results

| Metric | Full run | Lap 1 | Lap 2 |
|---|---|---|---|
| Duration | 12.46 s | 6.36 s | 6.08 s |
| RMS lateral error e1 | 2.97 cm | 2.86 cm | 3.08 cm |
| Max \|e1\| | 3.11 cm | 3.11 cm | 3.11 cm |
| RMS heading error e2 | 0.1624 rad | 0.1571 rad | 0.1676 rad |
| Max \|e2\| | 0.1691 rad | 0.1690 rad | 0.1691 rad |
| RMS steering | 0.2515 rad | 0.2470 rad | 0.2559 rad |
| RMS steering rate | 0.094 rad/s | 0.120 rad/s | 0.058 rad/s |
| Mean speed (measured) | 0.96 m/s | 0.94 m/s | 0.98 m/s |
| RMS speed error | 0.134 m/s | 0.188 m/s | 0.025 m/s |
| Steering saturated | 0.0 % of the time | 0.0 % of the time | 0.0 % of the time |

Laps completed: 2

## Files

- `DBM_LQR_Circle_Vx_1.0mps_trajectory.png`: reference vs actual trajectory, errors, steering and speed (grey: stopping phase)
- `DBM_LQR_Circle_Vx_1.0mps_data.csv`: one row per control step; columns: t, x, y, yaw, vx, vy, yaw_rate, x_cg, y_cg, s, progress, e1, e1_dot, e2, e2_dot, kappa, delta, speed_cmd, K1, K2, K3, K4, delta_fb, delta_ff
- `DBM_LQR_Circle_Vx_1.0mps_reference_path.csv`: x, y, yaw, kappa of the reference path
- `DBM_LQR_Circle_Vx_1.0mps_metrics.json`: experiment metadata and metrics
- `DBM_LQR_Circle_Vx_1.0mps_model.json`: model and controller design at the target speed
