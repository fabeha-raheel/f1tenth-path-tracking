# Run: DBM_LQR_Figure8_Vx_2.0mps

**Description:** DBM_LQR_Figure8_Vx_2.0mps, car, 2 laps

## Settings

| Setting | Value |
|---|---|
| Controller | LQR |
| Date | 2026-12-02 16:22:12 |
| Platform | car |
| Run ended | completed |
| Path | /home/cortxlab-2/f1tenth-path-tracking/paths/figure8_r1.0m.csv (relative to start pose) |
| Path type | closed loop, 2 lap(s) |
| Path length | 12.56 m |
| Pose topic / frame | /odom / odom |
| Heading source | IMU gyro (pose dead-reckoned from wheel speed + gyro) |
| IMU topic / gyro bias | /sensors/imu (vesc, scale +0.0174533) / +0.0075 rad/s, 0 implausible readings rejected |
| Target speed | 2.0 m/s |
| Control rate | 50.0 Hz |
| Q (diag) | [10.0, 0.0, 1.0, 0.0] |
| R | 1.0 |
| Min speed (gain scheduling) | 0.5 m/s |
| LQR gain K at target speed | [2.8546, 0.1202, 1.2690, 0.0211] |
| Max steer | 0.36 rad |
| Steering limits (incl. servo range) | [-0.2624, +0.3125] rad |
| CG offset | 0.17145 m |
| Vehicle (m, iz, lf, lr, c_af, c_ar) | 3.74, 0.04712, 0.15875, 0.17145, 47.137, 50.474 |

## Results

| Metric | Full run | Lap 1 | Lap 2 |
|---|---|---|---|
| Duration | 15.08 s | 7.88 s | 7.18 s |
| RMS lateral error e1 | 10.81 cm | 9.66 cm | 11.94 cm |
| Max \|e1\| | 21.55 cm | 16.54 cm | 21.55 cm |
| RMS heading error e2 | 0.1725 rad | 0.1536 rad | 0.1912 rad |
| Max \|e2\| | 0.5308 rad | 0.2145 rad | 0.5308 rad |
| RMS steering | 0.2474 rad | 0.2359 rad | 0.2594 rad |
| RMS steering rate | 0.897 rad/s | 0.583 rad/s | 1.148 rad/s |
| Mean speed (measured) | 1.72 m/s | 1.62 m/s | 1.84 m/s |
| RMS speed error | 0.470 m/s | 0.630 m/s | 0.164 m/s |
| Steering saturated | 58.1 % of the time | 47.6 % of the time | 69.7 % of the time |

Laps completed: 2

## Files

- `DBM_LQR_Figure8_Vx_2.0mps_trajectory.png`: reference vs actual trajectory, errors, steering and speed (grey: stopping phase)
- `DBM_LQR_Figure8_Vx_2.0mps_data.csv`: one row per control step; columns: t, x, y, yaw, vx, vy, yaw_rate, x_cg, y_cg, s, progress, e1, e1_dot, e2, e2_dot, kappa, delta, speed_cmd, r_imu, x_odom, y_odom, yaw_odom, K1, K2, K3, K4, delta_fb, delta_ff
- `DBM_LQR_Figure8_Vx_2.0mps_reference_path.csv`: x, y, yaw, kappa of the reference path
- `DBM_LQR_Figure8_Vx_2.0mps_metrics.json`: experiment metadata and metrics
- `DBM_LQR_Figure8_Vx_2.0mps_model.json`: model and controller design at the target speed
