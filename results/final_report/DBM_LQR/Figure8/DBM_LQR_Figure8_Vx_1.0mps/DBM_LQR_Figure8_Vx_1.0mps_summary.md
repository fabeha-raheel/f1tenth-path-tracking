# Run: DBM_LQR_Figure8_Vx_1.0mps

**Description:** DBM_LQR_Figure8_Vx_1.0mps, car, 2 laps

## Settings

| Setting | Value |
|---|---|
| Controller | LQR |
| Date | 2026-12-02 15:46:49 |
| Platform | car |
| Run ended | interrupted before completion |
| Path | /home/cortxlab-2/f1tenth-path-tracking/paths/figure8_r1.0m.csv (relative to start pose) |
| Path type | closed loop, 2 lap(s) |
| Path length | 12.56 m |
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
| Duration | 61.58 s | 14.88 s | 46.68 s |
| RMS lateral error e1 | 9.24 cm | 2.67 cm | 10.48 cm |
| Max \|e1\| | 10.84 cm | 3.02 cm | 10.84 cm |
| RMS heading error e2 | 0.4551 rad | 0.1551 rad | 0.5142 rad |
| Max \|e2\| | 0.5304 rad | 0.1888 rad | 0.5304 rad |
| RMS steering | 0.3304 rad | 0.2415 rad | 0.3537 rad |
| RMS steering rate | 0.148 rad/s | 0.210 rad/s | 0.121 rad/s |
| Mean speed (measured) | 0.24 m/s | 0.82 m/s | 0.06 m/s |
| RMS speed error | 0.852 m/s | 0.263 m/s | 0.965 m/s |
| Steering saturated | 71.6 % of the time | 0.0 % of the time | 94.0 % of the time |

Laps completed: 1

## Files

- `DBM_LQR_Figure8_Vx_1.0mps_trajectory.png`: reference vs actual trajectory, errors, steering and speed (grey: stopping phase)
- `DBM_LQR_Figure8_Vx_1.0mps_data.csv`: one row per control step; columns: t, x, y, yaw, vx, vy, yaw_rate, x_cg, y_cg, s, progress, e1, e1_dot, e2, e2_dot, kappa, delta, speed_cmd, K1, K2, K3, K4, delta_fb, delta_ff
- `DBM_LQR_Figure8_Vx_1.0mps_reference_path.csv`: x, y, yaw, kappa of the reference path
- `DBM_LQR_Figure8_Vx_1.0mps_metrics.json`: experiment metadata and metrics
- `DBM_LQR_Figure8_Vx_1.0mps_model.json`: model and controller design at the target speed
