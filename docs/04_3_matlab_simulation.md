# 4.3 MATLAB Simulation

The `matlab/` folder re-implements the models and controllers of this repository in MATLAB, for two purposes:

1. **Linear analysis** of the design: open-loop and closed-loop poles, controllability and observability, LQR gains, steady-state errors, the Kalman filter and the stability margins of the LQR and LQG loops.
2. **A nonlinear simulation study**: pure pursuit, LQR and LQG on the nonlinear dynamic bicycle model, over the full test matrix of the experiments, plus a speed sweep, a feedforward test and an estimation test.

Both scripts print their results as tables and save the figures, so the analysis can be reproduced for a report.

## Requirements and files

- MATLAB R2016b or newer. `linear_analysis.m` also needs the **Control System Toolbox**; `tracking_study.m` needs no toolbox.
- The scripts also run in GNU Octave 8 (with the `control` package for `linear_analysis.m`). The results below were produced this way.

| File | Contents |
|---|---|
| `matlab/f1tenth_params.m` | `P = f1tenth_params()`: vehicle parameters ([Section 1.4](01_4_model_parameters.md)), controller settings ([Section 3](03_control_approaches.md)) and simulated sensor noise, in one struct |
| `matlab/error_model.m` | `[A, B1, B2] = error_model(P, vx)`: the linear error model ([Section 2.3](02_3_linearization_discretization.md)) |
| `matlab/simulate_tracking.m` | `res = simulate_tracking(controller, path, speed, opts)`: one closed-loop run on the nonlinear model |
| `matlab/linear_analysis.m` | Script: linear analysis (parts 1 to 6 below) |
| `matlab/tracking_study.m` | Script: nonlinear simulation study (parts 1 to 5 below) |

All values are the same as in the Python package and the ROS 2 config files. To change a setting (for example the LQR weights), edit `f1tenth_params.m` or change the field of `P` before a run. The results are saved in `matlab/results/`.

## The simulation model

`simulate_tracking.m` follows the standalone Python simulation ([Section 4.1](04_1_standalone_simulation.md)):

| Part | Implementation |
|---|---|
| Plant | Nonlinear dynamic bicycle model ([Section 1.2](01_2_dynamic_bicycle_model.md)), linear tires with a friction limit, RK4 with a 1 ms step |
| Controllers | `'lqr'`, `'lqg'`, `'pure_pursuit'`, at 50 Hz, with zero-order hold. LQR and LQG: gain scheduling and curvature feedforward ([Section 3.2](03_2_lqr.md)); the LQG Kalman filter measures $e_1$, $e_2$ and $\dot e_2$ (gyro), in Joseph form ([Section 3.3](03_3_lqg.md)). Pure pursuit uses the rear-axle pose ([Section 3.1](03_1_pure_pursuit.md)). |
| Paths | `'circle'`, `'figure8'` (radius `opts.radius`, default 1 m), `'straight'`, or a CSV file (for example a track centerline) |
| Measurements | With `opts.noise` (default on): position 5 mm, heading 0.005 rad, gyro 0.03 rad/s (standard deviations) |
| Steering limit | 0.36 rad, as on the car |
| Metrics | True CG errors ([Section 2.5](02_5_performance_metrics.md)) over the **last lap** (`opts.laps`, default 2) |

The LQR gain is computed with the discrete Riccati equation for every speed, as in Python. With the same settings, the MATLAB and Python simulations give the same gains, and tracking errors that agree to within about a millimetre (the small differences come from the path sampling and the noise samples).

A single run:

```matlab
cd matlab
r = simulate_tracking('lqg', 'figure8', 1.5);      % 1 m figure eight, 1.5 m/s, 2 laps, with noise
disp(r.metrics)                                     % rms_e1, max_e1 [m], rms_e2 [rad], sat [%], lap_time [s]
plot(r.t, r.e1)                                     % logged: t, X, Y, psi, vx, e1, e1_dot, e2, e2_dot, delta, x_hat

opts = struct('noise', false, 'laps', 1, 'e1_init', 0.3);
r = simulate_tracking('lqr', 'circle', 2.0, opts);  % no noise, start 0.3 m left of the path
```

## Part A: Linear analysis

Run `linear_analysis` from the `matlab/` folder. It works on the linear error model at constant speeds; the steps below show its output.

**1. Open-loop model.** The eigenvalues of $A$ and the rank of the controllability matrix $[B_1, AB_1, A^2B_1, A^3B_1]$ and of the observability matrices for the LQG measurements:

```text
    vx | open-loop eigenvalues of A                   | ctrb | obs3 | obs2
   1.0 | [-113 -52.5 0 0]                             |    4 |    4 |    4
   1.5 | [-74.7 -35.7 0 0]                            |    4 |    4 |    4
   2.0 | [-55.3 -27.5 0 0]                            |    4 |    4 |    4
```

Two eigenvalues are always at 0, so the open loop is not asymptotically stable: without feedback, a lateral or heading error never decays. The system is controllable, and observable with or without the gyro (obs3: $[e_1, e_2, \dot e_2]$, obs2: $[e_1, e_2]$) ([Section 2.4](02_4_error_model_properties.md)).

**2. LQR gains and closed-loop poles** (`dlqr` on the ZOH-discretized model, poles as $s = \ln(z)/T_s$):

```text
    vx |       k1       k2       k3       k4 | closed-loop poles (continuous equivalent) [1/s]
   1.0 |    2.995    0.067    1.271    0.011 | [-2.76-1.38i -2.76+1.38i -52.5+0i -113+0i]
   1.5 |    2.921    0.095    1.268    0.016 | [-4.08-2.14i -4.08+2.14i -35.6+0i -74.6+0i]
   2.0 |    2.855    0.120    1.269    0.021 | [-5.33-2.99i -5.33+2.99i -27.4+0i -54.9+0i]
```

The feedback moves the two poles at 0 to a well-damped pair that gets faster with speed, and leaves the two fast vehicle poles almost unchanged. The gains change with speed, which is why the controller is gain-scheduled. The figures `lqr_gains.png` and `lqr_closed_loop_poles.png` show the gains and poles from 0.5 to 3 m/s.

**3. Steady state on a 1 m circle.** The steady state of the closed loop, $x_{ss} = (I - A_d + B_{1d}K)^{-1}(B_{1d}\delta_{ff} + B_{2d}\dot\psi_{des})$, with and without the feedforward $\delta_{ff}$:

```text
    vx | delta_ss[rad] | e1 no FF[cm] |   e1 FF [cm] |     e2 [deg]
   1.0 |        0.333 |        -4.60 |         0.00 |        -8.80
   1.5 |        0.336 |        -5.82 |        -0.00 |        -7.53
   2.0 |        0.341 |        -7.50 |        -0.00 |        -5.74
```

Without feedforward the car runs 5–8 cm outside the circle. The feedforward removes this error. The heading error remains; it is a property of the vehicle (the side slip at the CG), not of the controller ([Section 2.4](02_4_error_model_properties.md)).

**4. Kalman filter.** The steady-state filter gain $L$ (from the dual Riccati equation) and the estimator poles, the eigenvalues of $(I - LC)A_d$:

```text
vx = 1.0 m/s: estimator poles [-5.62-0.382i -5.62+0.382i -52.5+0i -194+0i] [1/s]
vx = 1.5 m/s: estimator poles [-6.21-0.311i -6.21+0.311i -35.2+0i -156+0i] [1/s]
vx = 2.0 m/s: estimator poles [-138 -26.2 -7.52 -6.29] [1/s]
```

The slowest estimator poles are faster than the dominant LQR poles (twice as fast at 1 m/s, slightly faster at 2 m/s), so the estimate converges before the controller has corrected the error.

**5. Stability margins.** The loop is broken at the steering input. For the LQR, the loop gain is $K(zI - A_d)^{-1}B_{1d}$. For the LQG, the LQR acts on the estimate, so the loop also contains the filter (the compensator from the measurements $y$ to the steering):

```text
    vx | LQR GM[dB] LQR PM[deg] | LQG GM[dB] LQG PM[deg]
   1.0 |       25.5       69.9 |       36.4       55.3
   1.5 |       22.4       67.9 |       30.8       56.2
   2.0 |       20.2       65.9 |       27.4       57.1
```

Both loops are robust. The LQG has about 12° less phase margin than the LQR: a known property of LQG, which does not keep the guaranteed margins of full-state LQR. It has more gain margin, because the filter lowers the loop gain at high frequencies (Figure 4.1).

<p align="center">
  <img src="figures/matlab_loop_gain.png" alt="Loop gain of the LQR and LQG" width="720">
</p>
<p align="center"><em>Figure 4.1: Loop gain at the steering input at 1.5 m/s (<code>loop_gain_lqr_lqg.png</code>). The LQG (orange) crosses 0 dB at a lower frequency and with less phase than the LQR (blue).</em></p>

**6. Response to an initial offset** of 0.1 m (linear model, no saturation, `lqr_initial_offset.png`):

```text
vx = 1.0 m/s: e1 within 2 cm after 0.70 s, peak steering 0.300 rad
vx = 1.5 m/s: e1 within 2 cm after 0.50 s, peak steering 0.292 rad
vx = 2.0 m/s: e1 within 2 cm after 0.40 s, peak steering 0.285 rad
```

The time to converge drops with speed, but the distance travelled while converging stays about the same (0.7–0.8 m).

## Part B: Nonlinear simulation study

Run `tracking_study` from the `matlab/` folder (a few minutes). It uses `simulate_tracking` for every run.

**1. Test matrix.** The conditions of the hardware experiments: 1 m circle and figure eight, 1.0, 1.5 and 2.0 m/s, 2 laps, start on the path, with measurement noise. Metrics over lap 2 (also saved as `test_matrix.csv`):

| Path | Speed [m/s] | Pure pursuit RMS $e_1$ [cm] | LQR RMS $e_1$ [cm] | LQG RMS $e_1$ [cm] | Saturated [%] PP / LQR / LQG |
|---|---|---|---|---|---|
| Circle | 1.0 | 3.07 | 0.12 | 0.21 | 0 / 4 / 0 |
| Circle | 1.5 | 4.73 | 0.12 | 0.13 | 0 / 12 / 0 |
| Circle | 2.0 | 6.81 | 0.15 | 0.12 | 0 / 17 / 0 |
| Figure 8 | 1.0 | 5.46 | 0.42 | 0.33 | 9 / 5 / 0 |
| Figure 8 | 1.5 | 6.42 | 0.32 | 0.29 | 14 / 8 / 0 |
| Figure 8 | 2.0 | 8.35 | 0.13 | 0.33 | 22 / 19 / 0 |

- Pure pursuit tracks with errors of several centimetres, growing with speed (it ignores tire slip).
- LQR and LQG stay below 0.5 cm. They are designed on (almost) the same model as the plant, so this is their best case.
- The LQR passes the sensor noise to the steering command, which often hits the limit. The LQG filters it and never saturates, for the same tracking error.

Figures: `test_matrix_rms_e1.png` (bar chart) and `figure8_2mps.png` (trajectories, errors and steering on the figure eight at 2 m/s).

**2. Speed sweep** on the figure eight, 1.0 to 3.0 m/s (RMS $e_1$ in cm / steering saturated in %):

```text
     v |     Pure pursuit              LQR              LQG
  1.00 |     5.46 /   8.9     0.42 /   4.9     0.33 /   0.0
  1.50 |     6.42 /  14.2     0.32 /   7.7     0.29 /   0.0
  2.00 |     8.35 /  21.6     0.13 /  18.5     0.33 /   0.0
  2.50 |    11.43 /  27.6     0.25 /  31.9     0.45 /   5.7
  2.75 |    13.32 /  30.0     2.44 /  51.5     1.23 /  16.7
  3.00 |    15.22 /  32.7     5.70 /  62.7     2.42 /  42.8
```

(the script also runs 1.25, 1.75 and 2.25 m/s). Above about 2.5 m/s, the 1 m figure eight needs more steering than the car has (0.36 rad), and the lateral acceleration $v^2/R$ approaches the friction limit (9 m/s² at 3 m/s, limit about 10.3 m/s²). All controllers then lose accuracy: at 3 m/s the RMS error is about 6 cm for the LQR, 2.4 cm for the LQG and 15 cm for pure pursuit (Figure 4.2).

<p align="center">
  <img src="figures/matlab_speed_sweep.png" alt="Speed sweep on the figure eight" width="720">
</p>
<p align="center"><em>Figure 4.2: Speed sweep on the 1 m figure eight (<code>speed_sweep.png</code>): RMS lateral error (top, log scale) and steering saturation (bottom).</em></p>

**3. Curvature feedforward.** LQR on the circle without noise, mean $e_1$ on lap 2:

```text
v = 1.0 m/s: mean e1 with FF   0.11 cm, without FF  -4.22 cm
v = 1.5 m/s: mean e1 with FF   0.09 cm, without FF  -5.29 cm
v = 2.0 m/s: mean e1 with FF  -0.00 cm, without FF  -6.55 cm
```

This confirms the linear result of Part A, step 3, on the nonlinear model.

**4. LQG estimation.** The Kalman filter estimate compared with the true error state (figure eight, 1.5 m/s, Figure 4.3). RMS estimation errors:

```text
e1 0.18 cm, e1_dot 0.032 m/s, e2 0.0046 rad, e2_dot 0.114 rad/s
```

$\dot e_1$ is not measured but is estimated well. The largest errors in $\dot e_2$ occur at the crossing of the figure eight, where the curvature changes sign in one step.

<p align="center">
  <img src="figures/matlab_lqg_estimation.png" alt="LQG estimate vs true error state" width="720">
</p>
<p align="center"><em>Figure 4.3: True error state (black) and Kalman filter estimate (red), LQG on the figure eight at 1.5 m/s (<code>lqg_estimation.png</code>).</em></p>

**5. Race track (optional).** Set `track_file` at the top of the script to a centerline CSV, for example the Levine centerline from the ROS 2 simulator ([Section 4.2](04_2_ros2_simulation.md)):

```matlab
track_file = '~/sim_ws/src/f1tenth_gym_ros/maps/levine_centerline.csv';
```

Result at 2.0 m/s (1 lap, `track.png`):

```text
Pure pursuit RMS e1 2.24 cm, max e1 8.14 cm, saturated 0.0 %
LQR          RMS e1 0.17 cm, max e1 0.75 cm, saturated 1.4 %
LQG          RMS e1 0.18 cm, max e1 0.85 cm, saturated 1.1 %
```

## Summary of the analysis

- The error model is controllable and observable at all test speeds, with two open-loop poles at the origin.
- The LQR gives well-damped closed-loop poles that scale with speed, zero steady-state lateral error with feedforward, and margins of at least 20 dB and 65°.
- The Kalman filter converges faster than the controller. The LQG has a smaller phase margin than the LQR (about 55°), but filters the sensor noise and keeps the steering out of saturation.
- On the nonlinear model, LQR and LQG track the test paths more than 10 times more accurately than pure pursuit, up to about 2.5 m/s on the 1 m paths. Above that, the steering limit and tire friction limit all controllers.

---

**Previous:** [4.2 ROS 2 Simulation](04_2_ros2_simulation.md) · **Next:** [5. Hardware Testing and Experimentation](05_hardware.md)
