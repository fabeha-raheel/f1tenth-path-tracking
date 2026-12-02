# Run: DBM_LQR_Circle_Vx_2.0mps

**Description:** DBM_LQR_Circle_Vx_2.0mps, car, 2 laps

## Settings

| Setting | Value |
|---|---|
| Controller | LQR |
| Date | 2026-12-02 14:10:39 |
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
| Duration | 6.88 s | 3.88 s | 2.98 s |
| RMS lateral error e1 | 4.57 cm | 4.18 cm | 5.03 cm |
| Max \|e1\| | 5.07 cm | 5.07 cm | 5.07 cm |
| RMS heading error e2 | 0.1460 rad | 0.1335 rad | 0.1608 rad |
| Max \|e2\| | 0.1628 rad | 0.1626 rad | 0.1628 rad |
| RMS steering | 0.2450 rad | 0.2321 rad | 0.2607 rad |
| RMS steering rate | 0.141 rad/s | 0.159 rad/s | 0.112 rad/s |
| Mean speed (measured) | 1.70 m/s | 1.52 m/s | 1.94 m/s |
| RMS speed error | 0.683 m/s | 0.907 m/s | 0.062 m/s |
| Steering saturated | 0.0 % of the time | 0.0 % of the time | 0.0 % of the time |

Laps completed: 2

## Files

- `DBM_LQR_Circle_Vx_2.0mps_trajectory.png`: reference vs actual trajectory, errors, steering and speed (grey: stopping phase)
- `DBM_LQR_Circle_Vx_2.0mps_data.csv`: one row per control step; columns: t, x, y, yaw, vx, vy, yaw_rate, x_cg, y_cg, s, progress, e1, e1_dot, e2, e2_dot, kappa, delta, speed_cmd, K1, K2, K3, K4, delta_fb, delta_ff
- `DBM_LQR_Circle_Vx_2.0mps_reference_path.csv`: x, y, yaw, kappa of the reference path
- `DBM_LQR_Circle_Vx_2.0mps_metrics.json`: experiment metadata and metrics
- `DBM_LQR_Circle_Vx_2.0mps_model.json`: model and controller design at the target speed
