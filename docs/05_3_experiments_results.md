# 5.3 Hardware Experiments and Results

This page describes the experiments that were run on the car, the results that were obtained, and what they show. The results and discussion are written in the style of a research paper.

## Planned experiments

The experiments compare the **LQR** and the **LQG** controllers (both designed on the dynamic bicycle model, DBM) with **pure pursuit** (kinematic bicycle model, KBM) as the baseline, under identical conditions:

| Factor | Values |
|---|---|
| Controllers | DBM + LQR, DBM + LQG; baseline KBM + pure pursuit (fixed lookahead $L_d$ = 0.8 m, as in simulation) |
| Paths | Circle and figure-8 of radius 1.0 m (`paths/circle_r1.0m.csv`, `paths/figure8_r1.0m.csv`) |
| Speeds | 1.0, 1.5, 2.0 m/s (all controllers) |
| Laps | 2 per experiment; the comparison uses **lap 2**, after the start from standstill |
| Metrics | RMS and maximum lateral error $e_1$, RMS heading error $e_2$, RMS steering rate, steering saturation ([Section 2.5](02_5_performance_metrics.md)) |

**Why these paths and speeds.** The test area is a few metres wide: a circle of radius $R$ needs about $(2R + 1)$ m × $(2R + 1)$ m, and a figure-8 about $(4R + 1)$ m × $(2R + 1)$ m. On a 1 m radius, the lateral acceleration $v^2/R$ is 1 m/s² at 1 m/s and 4 m/s² at 2 m/s. At 3 m/s it would reach the tire friction limit (about 10 m/s²). The car could not drive reliably at 0.5 m/s on the carpet ([Section 5.2](05_2_motor_testing_calibration.md#step-3-motor-speed)). The circle tests a constant curvature in one direction. The figure-8 tests a curvature that changes sign at the crossing, and right turns.

## Running the experiments

Each experiment is one launch of a controller node ([Section 5.1](05_1_platform_setup.md#setup-instructions)). Three scripts run the experiments in order and keep a log, so a session can be stopped and resumed:

| Script | Experiments |
|---|---|
| `experiments/run_circle_tests.py` | LQR at 1.0, 1.5, 2.0 m/s, then LQG at 1.0, 1.5, 2.0 m/s, on the circle |
| `experiments/run_figure8_tests.py` | The same on the figure-8 |
| `experiments/run_pure_pursuit_tests.py` | Pure pursuit, circle then figure-8 |

The final campaign was saved in its own folder, `after_calibration`:

```bash
python3 experiments/run_circle_tests.py --campaign after_calibration          # from the circle start mark
python3 experiments/run_figure8_tests.py --campaign after_calibration         # from the figure-8 start mark
python3 experiments/run_pure_pursuit_tests.py --campaign after_calibration --speeds 1.0 1.5 2.0
```

Procedure:

1. Mark the start position and heading on the floor (tape at the rear axle and along the car). Circle: the centre is 1.0 m to the car's left. Figure-8: the car starts at the crossing point and drives the left loop first.
2. Put the car on the mark and type **y** at the prompt. Hold **RB**: the car drives 2 laps, stops, and the results are saved. The script reports the last-lap RMS and maximum $e_1$.
3. Put the car back on the mark and type **y** for the next experiment. **r** repeats the previous experiment (the earlier attempt is kept in `_previous_attempts/`), **s** skips one, **q** quits.

Each experiment is saved in `results/<campaign>/<model>_<controller>/<path>/<name>/`, for example `DBM_LQG/Figure8/DBM_LQG_Figure8_Vx_1.5mps/`. The folder contains a summary, a trajectory plot, an estimation plot (LQG only), the data of every control step and the metrics. The comparison tables and figures are generated with:

```bash
python3 experiments/comparative_results_generation.py results/after_calibration --segment lap2 \
    --out results/after_calibration/comparison_lap2
```

## Results

All 18 experiments (3 controllers × 2 paths × 3 speeds) were run on 6 December 2026 and completed both laps. The pose came from wheel-speed and gyro dead reckoning ([Section 5.1](05_1_platform_setup.md#odometry-and-heading)), with the recalibrated steering of [Section 5.2](05_2_motor_testing_calibration.md#step-2-steering-servo). The measured mean speeds were 0.90, 1.36 and 1.83 m/s for the commands of 1.0, 1.5 and 2.0 m/s, and they were the same for all controllers to within 0.01 m/s. All metrics are for lap 2.

### A. Effect of the steering calibration

An earlier campaign (2 December 2026) used the default `f1tenth_system` steering calibration. That calibration gave asymmetric limits (+0.313 / −0.263 rad), a trim of about 0.05 rad to the left, and about 30 % less wheel angle than modelled ([Section 5.4](05_4_hardware_issues.md), issue 10). Table 5.1 compares the LQR and LQG under both calibrations. The last column measures how well the commanded steering matches the real steering: it is the yaw rotation measured by the gyro over lap 2 of the circle, divided by the rotation that the VESC odometry computes from the steering command.

<p align="center"><em>Table 5.1: RMS lateral error e<sub>1</sub> [cm] before and after the steering calibration (lap 2).</em></p>

| Speed | Circle LQR | Circle LQG | Figure-8 LQR | Figure-8 LQG | Gyro / odometry rotation (circle, LQR) |
|---|---|---|---|---|---|
| 1.0 m/s | 5.0 → **0.9** | 7.8 → **1.5** | 6.4 → **0.9** | 6.9 → **1.6** | 1.25 → **1.00** |
| 1.5 m/s | 5.7 → **1.5** | 9.1 → **2.1** | 7.4 → **2.1** | 8.5 → **2.5** | 1.19 → **0.98** |
| 2.0 m/s | 6.6 → **1.2** | 10.3 → **2.1** | 12.0 → **10.3** | 21.5 → **4.2** | 1.12 → **0.92** |

The calibration reduced the error by 70–86 % (a factor of 3.5–7) in all conditions except the LQR on the figure-8 at 2.0 m/s. Before the calibration, the car ran 5–10 cm inside the circle, and on the figure-8 the steering sat at the right-hand limit for 85–98 % of the right loop. After the calibration, the gyro and odometry rotations agree to within 2 % at 1.0–1.5 m/s. The two sets of experiments are therefore not comparable; all further results are from the calibrated car.

### B. Circle

<p align="center"><em>Table 5.2: Circle, R = 1.0 m, lap 2. Mean e<sub>1</sub> &gt; 0: inside the circle.</em></p>

| Speed | Controller | RMS $e_1$ [cm] | Max $\lvert e_1 \rvert$ [cm] | Mean $e_1$ [cm] | RMS steering rate [°/s] | Saturated [%] |
|---|---|---|---|---|---|---|
| 1.0 m/s | LQR | **0.9** | **1.5** | +0.9 | 14.6 | 6 |
| | LQG | 1.5 | 2.5 | +1.4 | 5.7 | 2 |
| | Pure pursuit | 1.2 | 2.1 | −0.4 | 4.5 | 0 |
| 1.5 m/s | LQR | **1.5** | **2.2** | +1.4 | 12.4 | 22 |
| | LQG | 2.1 | 3.3 | +2.0 | 6.6 | 18 |
| | Pure pursuit | 2.5 | 4.1 | −2.3 | 3.9 | 0 |
| 2.0 m/s | LQR | **1.2** | **2.6** | +0.7 | 10.1 | 82 |
| | LQG | 2.1 | 4.3 | +0.7 | 6.2 | 83 |
| | Pure pursuit | 3.8 | 5.5 | −3.6 | 4.6 | 0 |

All three controllers kept the car within 6 cm of the circle (Figure 5.1). The LQR had the smallest error at every speed, between 0.9 and 1.5 cm RMS. The two model-based controllers ran slightly inside the circle (mean $e_1$ of +0.7 to +2.0 cm), and their error did not grow with speed. The error of pure pursuit grew steadily with speed (1.2, 2.5, 3.8 cm), as an increasing offset **outside** the circle (mean $e_1$ of −0.4, −2.3, −3.6 cm). At 2.0 m/s, the LQR's RMS error was 68 % lower than that of pure pursuit. The model-based controllers were at the steering limit for most of the lap at 2.0 m/s (82–83 %), but their tracking error stayed small; this is explained in Section E.

<p align="center">
  <img src="figures/hw_trajectories_circle.png" alt="Circle trajectories" width="100%">
</p>
<p align="center"><em>Figure 5.1: Reference and measured CG trajectories on the 1 m circle, lap 2, at 1.0, 1.5 and 2.0 m/s.</em></p>

### C. Figure-8

<p align="center"><em>Table 5.3: Figure-8, R = 1.0 m, lap 2. RMS e<sub>1</sub> is also given separately for the left and the right loop.</em></p>

| Speed | Controller | RMS $e_1$ [cm] | Max $\lvert e_1 \rvert$ [cm] | RMS $e_1$ left / right loop [cm] | RMS steering rate [°/s] | Saturated [%] |
|---|---|---|---|---|---|---|
| 1.0 m/s | LQR | **0.9** | **1.6** | 0.9 / 0.8 | 26.6 | 6 |
| | LQG | 1.6 | 2.9 | 1.3 / 1.8 | 21.3 | 10 |
| | Pure pursuit | 3.8 | 9.8 | 3.6 / 3.9 | 12.3 | 3 |
| 1.5 m/s | LQR | **2.1** | 5.5 | 2.5 / 1.6 | 43.1 | 33 |
| | LQG | 2.5 | **5.4** | 2.6 / 2.4 | 32.6 | 29 |
| | Pure pursuit | 3.4 | 7.4 | 3.6 / 3.1 | 18.4 | 10 |
| 2.0 m/s | LQR | 10.3 | 25.4 | 12.5 / 7.6 | 66.1 | 76 |
| | LQG | **4.2** | **9.2** | 4.6 / 3.8 | 43.6 | 75 |
| | Pure pursuit | 6.2 | 13.4 | 7.2 / 5.0 | 26.8 | 35 |

At 1.0 and 1.5 m/s, both model-based controllers were more accurate than pure pursuit. At 1.0 m/s, the LQR had 77 % less RMS error than pure pursuit and 84 % less maximum error. The left and right loops now had about the same errors, which confirms that the left/right asymmetry of the old calibration was removed.

Pure pursuit's largest errors occurred at the crossing of the figure-8 (Figures 5.2 and 5.3). With a lookahead of 0.8 m, its goal point moves onto the next loop before the car reaches the crossing. The car therefore starts to turn early and cuts the corner by up to 10 cm.

At 2.0 m/s, the ranking changed. The LQG had the smallest error (4.2 cm RMS, 9.2 cm maximum), followed by pure pursuit (6.2 cm). The LQR had the largest error (10.3 cm), almost entirely from a single excursion of 25 cm outside the left loop just after the crossing (Figure 5.3, at 1.1 laps).

<p align="center">
  <img src="figures/hw_trajectories_figure8.png" alt="Figure-8 trajectories" width="100%">
</p>
<p align="center"><em>Figure 5.2: Reference and measured CG trajectories on the 1 m figure-8, lap 2. The car starts at the crossing (0, 0) and drives the upper (left) loop first.</em></p>

<p align="center">
  <img src="figures/hw_lateral_error_figure8.png" alt="Figure-8 lateral error" width="100%">
</p>
<p align="center"><em>Figure 5.3: Lateral error along lap 2 of the figure-8. The crossings are at 1.0, 1.5 and 2.0 laps.</em></p>

<p align="center">
  <img src="figures/hw_steering_figure8.png" alt="Figure-8 steering" width="100%">
</p>
<p align="center"><em>Figure 5.4: Steering command along lap 2 of the figure-8. Dotted: steering limit ±0.36 rad (±20.6°).</em></p>

### D. Speed dependence and control effort

Figure 5.5 summarises the metrics against speed. The steering activity followed the same order on every path and at every speed: LQR > LQG > pure pursuit. On the circle, the LQG's RMS steering rate was 38–61 % lower than the LQR's, and on the figure-8 it was 20–34 % lower. Pure pursuit had the smoothest steering, 21–44 % below the LQG.

The RMS heading error was 9–11° for every controller and speed, and it does not separate the controllers. On a curve it is dominated by the vehicle's sideslip angle, which no controller can remove (Section E).

<p align="center">
  <img src="figures/hw_metrics_vs_speed.png" alt="Metrics vs speed" width="80%">
</p>
<p align="center"><em>Figure 5.5: RMS and maximum lateral error, RMS heading error and RMS steering rate against the commanded speed (lap 2).</em></p>

### E. Steady-state cornering: model vs measurement

On the circle, the mean steering angle and the mean heading error over lap 2 can be compared with the steady-state values $\delta_{ss}$ and $e_{2,ss}$ that the DBM predicts ([Section 2.4](02_4_error_model_properties.md)). Table 5.4 makes this comparison. The "demand" column is the LQR command before the steering limit is applied (feedforward plus feedback).

<p align="center"><em>Table 5.4: Steady cornering on the 1 m circle, lap 2: DBM prediction vs measurement (LQR runs).</em></p>

| Speed | $\delta_{ss}$ model [rad] | $\delta$ measured [rad] | $e_{2,ss}$ model [rad] | $e_2$ measured [rad] | LQR demand [rad] |
|---|---|---|---|---|---|
| 1.0 m/s | 0.333 | 0.324 | −0.154 | −0.174 | 0.327 |
| 1.5 m/s | 0.336 | 0.333 | −0.131 | −0.175 | 0.338 |
| 2.0 m/s | 0.341 | 0.349 | −0.100 | −0.175 | 0.399 |

The steering that the car needed agreed with the model to within 0.01 rad at all three speeds. This independently confirms the steering calibration. The heading error did not agree. The model predicts that the car's sideslip decreases with speed. On the car, the heading error stayed at −0.175 rad, almost exactly the kinematic value $-l_r/R$ = −0.171 rad, which means the rear tires slipped less than the model assumes. The LQR feeds back $-k_3 e_2$ with $k_3 \approx$ 1.28. The extra 0.075 rad of heading error at 2.0 m/s therefore adds about 0.1 rad to the command, so the controller asks for 0.40 rad (the LQG for 0.44 rad), although 0.35 rad is enough to follow the circle. The command is clipped at 0.36 rad, which is why the circle is "saturated" for 82 % of lap 2 at 2.0 m/s while the tracking error stays small: the clipped command is still close to what the car needs.

### F. LQG state estimation

The Kalman filter's innovations (measurement minus prediction) stayed small: RMS 0.4–1.4 cm in $e_1$ and 0.8–1.4° in $e_2$. They grew with speed, consistent with the growing model mismatch of Section E. The filter had no visible bias. At 1.0 m/s, the estimate of $e_1$ differed from the measurement by 0.3–0.4 cm RMS. The per-run estimation plots are in the run folders (`*_estimation.png`), and the statistics are in `comparison_lap2/tables/lqg_estimation.csv`.

## Discussion

**1. Calibration mattered more than the choice of controller.** Recalibrating the steering reduced the tracking error by a factor of 3.5–7, much more than the differences between the controllers. A model-based controller computes the steering the model needs. If the actuator does not deliver that steering, the result is a constant offset that the controller has no means of removing: there is no integral action, and the error states are measured relative to the same wrong model. This is also why the LQG was hurt most by the old calibration (Table 5.1): it uses the model both to control and to estimate. For model-based path tracking on small-scale platforms, an accurate steering map is therefore a prerequisite, not a refinement.

**2. Within the actuator limits, the model-based design outperformed the geometric baseline.** At 1.0 and 1.5 m/s, the LQR achieved 0.9–2.1 cm RMS error on both paths, 26–77 % less than pure pursuit. The LQG was 25–59 % more accurate than pure pursuit on the figure-8, but not on the circle at 1.0 m/s. Two properties of the DBM design explain the advantage:

- The **curvature feedforward** supplies the steady-state steering for each curvature, including the tire-slip correction. Pure pursuit computes its steering from geometry alone, with no tire model. As the speed increases, its kinematic steering is not enough, and the car drifts outwards (mean $e_1$ of −3.6 cm at 2.0 m/s).
- The **path curvature is a known input**, not a disturbance. The LQR therefore reverses the steering exactly at the figure-8 crossing. Pure pursuit reacts to the curvature change one lookahead distance early, and this is its largest error source on the figure-8 (up to 10 cm).

**3. At 2.0 m/s, the limit was the actuator's authority, not the controller.** On a 1 m radius at 1.83 m/s, the car needs 0.35 rad of steady steering, 97 % of the 0.36 rad limit. There is almost no steering left to correct an error. On the figure-8, after each crossing the steering must swing through 0.7 rad. The steering delay of about 0.16 s (estimated from the logs) alone corresponds to 0.3 m of travel at this speed, before the servo travel time is added. An error therefore builds up after the crossing, and with the steering already at its limit it can only be corrected slowly. In the LQR run this produced the 25 cm excursion outside the left loop. While the steering was saturated, the car's heading turned towards the path ($e_2$ rose from −0.15 to +0.11 rad, against −0.175 rad in steady cornering). Once the command left the limit, the LQR's feedback on $e_1$ and $e_2$ cut the steering from 0.36 to 0.08 rad (Figure 5.4, 1.2 laps). The yaw rate dropped from 2.0 to 0.4 rad/s, which caused the second error peak: an overshoot after a saturated recovery.

The LQG's filtered state estimate made its response less aggressive (34 % lower steering rate). It recovered without this overshoot. Pure pursuit asked for less steering (0.31–0.33 rad mean on the circle, while it ran slightly outside it) and was saturated less often. Its fixed lookahead acts like a low-gain controller, which reduces this risk. It does not remove the outward offset.

**4. The LQR–LQG trade-off.** In simulation, the two controllers performed almost the same ([Section 4.3](04_3_matlab_simulation.md)). On the car:

- **Accuracy:** on the circle at every speed, and on the figure-8 up to 1.5 m/s, the LQR was more accurate (the LQG's RMS error was 19–77 % larger).
- **Steering smoothness:** the LQG was always smoother (20–61 % lower steering rate).
- **2.0 m/s figure-8:** the LQG was the most accurate controller of all (−59 % against the LQR).

The Kalman filter thus trades some accuracy at low speed (its estimates lag the true state slightly, and it relies on the model's prediction) for smoother steering and better behaviour near the actuator limits. Which controller is preferable depends on whether the operating point leaves steering margin.

**5. Model fidelity.** The steady-state steering of the DBM matched the car, but its sideslip did not (Table 5.4). The vehicle parameters are the f1tenth_gym values ([Section 1.4](01_4_model_parameters.md)), not identified for this car and its carpet. The rear cornering stiffness on the carpet appears to be higher than the model's. Identifying the tire parameters, or adding integral action on $e_1$ (and correcting the feedforward with the measured $e_2$), would reduce the steady-state demand at 2 m/s and give back steering margin.

**6. Limitations.**

- **One run per condition.** Each condition was run once, so no confidence intervals can be given. The variation between laps gives an idea of the spread. For example, the LQR on the figure-8 at 2.0 m/s had 4.2 cm RMS error in lap 1 and 10.3 cm in lap 2 (`comparison_lap1_all_speeds`). Differences of less than about 1 cm between controllers should not be over-interpreted.
- **The errors are measured by the car itself.** The pose comes from dead reckoning with wheel speed and the gyro. Wheel slip and gyro drift are not included in the reported errors, and an external reference (motion capture or overhead video) would be needed to measure the true path.
- **Pure pursuit was not tuned on the car.** It used the lookahead from simulation. A speed-dependent lookahead may reduce its outward drift, but this would also remove the "untuned baseline" character of the comparison.
- **The speed was about 9 % below the command.** All controllers ran at the same measured speeds, so the comparison is fair, but the nominal speeds of 1.5 and 2.0 m/s are slightly optimistic.

## Summary

- Eighteen experiments were run on the car: LQR, LQG and pure pursuit on a 1 m circle and figure-8 at 1.0, 1.5 and 2.0 m/s, 2 laps each. All completed.
- Recalibrating the steering reduced the tracking errors of the LQR and the LQG by a factor of 3.5–7, to 0.9–2.5 cm RMS at 1.0–1.5 m/s. The gyro and odometry rotations now agree to within 2 %.
- At 1.0–1.5 m/s, the DBM + LQR was the most accurate controller (0.9–2.1 cm RMS), with 26–77 % less error than pure pursuit. Pure pursuit drifted outwards with speed and cut the figure-8 crossing.
- At 2.0 m/s, the 1 m paths need 97 % of the available steering. The controllers were then limited by the actuator: the DBM + LQG was the most accurate on the figure-8 (4.2 cm RMS), and the LQR overshot after a saturated recovery (10.3 cm).
- The LQG always gave smoother steering than the LQR. Pure pursuit gave the smoothest steering, but the least accurate tracking on the figure-8 up to 1.5 m/s and on the circle at 1.5–2.0 m/s.
- The DBM predicted the steady steering to within 0.01 rad, but underestimated the heading error at speed. Identifying the tire parameters and adding integral action are the main next steps.

**Data.** All runs are in [`results/after_calibration/`](https://github.com/fabeha-raheel/f1tenth-path-tracking/tree/main/results/after_calibration). The comparison folders there are:

| Folder | Content |
|---|---|
| `comparison_lap2/` | Lap 2, used on this page |
| `comparison_lap1_all_speeds/` | Lap 1, all speeds |
| `comparison_pure_pursuit_lap1/` | Lap 1, 1.0 and 2.0 m/s only (generated during the session) |

The runs before the calibration are in [`results/final_report/`](https://github.com/fabeha-raheel/f1tenth-path-tracking/tree/main/results/final_report).

---

**Previous:** [5.2 Motor Testing and Calibration](05_2_motor_testing_calibration.md) · **Next:** [5.4 Hardware Issues and Challenges](05_4_hardware_issues.md)
