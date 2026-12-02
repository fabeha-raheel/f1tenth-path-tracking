# Run: DBM_LQR_Figure8_Vx_1.0mps

**Description:** DBM_LQR_Figure8_Vx_1.0mps, car, 2 laps

## Settings

| Setting | Value |
|---|---|
| Controller | LQR |
| Date | 2026-12-02 15:43:17 |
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
| Duration | 31.48 s | 15.04 s | 16.42 s |
| RMS lateral error e1 | 7.42 cm | 2.64 cm | 9.95 cm |
| Max \|e1\| | 17.85 cm | 3.02 cm | 17.85 cm |
| RMS heading error e2 | 0.3046 rad | 0.1545 rad | 0.3948 rad |
| Max \|e2\| | 0.5097 rad | 0.1914 rad | 0.5097 rad |
| RMS steering | 0.2929 rad | 0.2411 rad | 0.3334 rad |
| RMS steering rate | 0.205 rad/s | 0.200 rad/s | 0.206 rad/s |
| Mean speed (measured) | 0.43 m/s | 0.80 m/s | 0.09 m/s |
| RMS speed error | 0.721 m/s | 0.305 m/s | 0.954 m/s |
| Steering saturated | 39.4 % of the time | 0.0 % of the time | 75.5 % of the time |

Laps completed: 1

## Files

- `DBM_LQR_Figure8_Vx_1.0mps_trajectory.png`: reference vs actual trajectory, errors, steering and speed (grey: stopping phase)
- `DBM_LQR_Figure8_Vx_1.0mps_data.csv`: one row per control step; columns: t, x, y, yaw, vx, vy, yaw_rate, x_cg, y_cg, s, progress, e1, e1_dot, e2, e2_dot, kappa, delta, speed_cmd, K1, K2, K3, K4, delta_fb, delta_ff
- `DBM_LQR_Figure8_Vx_1.0mps_reference_path.csv`: x, y, yaw, kappa of the reference path
- `DBM_LQR_Figure8_Vx_1.0mps_metrics.json`: experiment metadata and metrics
- `DBM_LQR_Figure8_Vx_1.0mps_model.json`: model and controller design at the target speed
