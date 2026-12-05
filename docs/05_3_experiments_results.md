# 5.3 Hardware Experiments and Results

This page describes the experiments that were planned and run on the car, the results that were obtained, and what they show.

## Planned experiments

The experiments compare the **LQR** and the **LQG** controllers (both designed on the dynamic bicycle model, DBM) under identical conditions, with **pure pursuit** (kinematic bicycle model, KBM) as the baseline:

| Factor | Values |
|---|---|
| Controllers | DBM + LQR, DBM + LQG; baseline KBM + pure pursuit |
| Paths | Circle and figure-8 of radius 1.0 m (`paths/circle_r1.0m.csv`, `paths/figure8_r1.0m.csv`) |
| Speeds | 1.0, 1.5, 2.0 m/s (pure pursuit: 1.0 and 2.0 m/s) |
| Laps | 2 per experiment; the comparison uses **lap 2**, after the start from standstill |
| Metrics | RMS and maximum lateral error $e_1$, RMS heading error $e_2$, steering saturation ([Section 2.5](02_5_performance_metrics.md)) |

**Why these paths and speeds.** The test area is a few metres wide: a circle of radius $R$ needs about $(2R + 1)$ m × $(2R + 1)$ m, and a figure-8 about $(4R + 1)$ m × $(2R + 1)$ m. On a 1 m radius, the lateral acceleration $v^2/R$ is 1 m/s² at 1 m/s and 4 m/s² at 2 m/s; at 3 m/s it would reach the tire friction limit (about 10 m/s²). The car could not drive reliably at 0.5 m/s on the carpet ([Section 5.2](05_2_motor_testing_calibration.md#step-3-motor-speed)). The circle tests a constant curvature (one direction); the figure-8 tests a curvature that changes sign at the crossing, and right turns.

## Running the experiments

Each experiment is one launch of a controller node ([Section 5.1](05_1_platform_setup.md#setup-instructions)). Three scripts run them in order and keep a log, so a session can be stopped and resumed:

| Script | Experiments |
|---|---|
| `experiments/run_circle_tests.py` | LQR at 1.0, 1.5, 2.0 m/s, then LQG at 1.0, 1.5, 2.0 m/s, on the circle |
| `experiments/run_figure8_tests.py` | The same on the figure-8 |
| `experiments/run_pure_pursuit_tests.py` | Pure pursuit at 1.0 and 2.0 m/s, circle then figure-8 |

```bash
python3 experiments/run_circle_tests.py          # from the circle start mark
python3 experiments/run_figure8_tests.py         # from the figure-8 start mark
python3 experiments/run_pure_pursuit_tests.py    # circle mark first; it says when to move to the figure-8 mark
```

Procedure:

1. Mark the start position and heading on the floor (tape at the rear axle and along the car). Circle: the centre is 1.0 m to the car's left. Figure-8: the car starts at the crossing point and drives the left loop first.
2. Put the car on the mark and type **y** at the prompt. Hold **RB**: the car drives 2 laps, stops, and the results are saved. The script reports the last-lap RMS and maximum $e_1$.
3. Put the car back on the mark and type **y** for the next experiment. **r** repeats the previous experiment (the earlier attempt is kept in `_previous_attempts/`), **s** skips one, **q** quits.

Each experiment is saved in `results/final_report/<model>_<controller>/<path>/<name>/`, for example `DBM_LQG/Figure8/DBM_LQG_Figure8_Vx_1.5mps/`, with a summary, a trajectory plot, an estimation plot (LQG), the data of every control step and the metrics. The comparison tables and figures are generated with:

```bash
python3 experiments/comparative_results_generation.py results/final_report --segment lap2
```

## Results

The final LQR and LQG experiments were run on 2 December 2026, with the gyro-based heading ([Section 5.1](05_1_platform_setup.md#odometry-and-heading)) and the calibration of [Section 5.2](05_2_motor_testing_calibration.md). All 12 experiments completed both laps. The data is in [`results/final_report/`](https://github.com/fabeha-raheel/f1tenth-path-tracking/tree/main/results/final_report).

**Circle, R = 1.0 m** (lap 2):

| Speed (measured) | Controller | RMS $e_1$ [cm] | Max $\lvert e_1 \rvert$ [cm] | Mean $e_1$ [cm] | Saturated [%] |
|---|---|---|---|---|---|
| 1.0 m/s (0.89) | LQR | 5.0 | 5.5 | 5.0 | 0 |
| | LQG | 7.8 | 8.5 | 7.8 | 0 |
| 1.5 m/s (1.35) | LQR | 5.7 | 6.3 | 5.7 | 0 |
| | LQG | 9.1 | 10.1 | 9.1 | 0 |
| 2.0 m/s (1.82) | LQR | 6.6 | 7.5 | 6.6 | 0 |
| | LQG | 10.3 | 11.2 | 10.3 | 0 |

**Figure-8, R = 1.0 m** (lap 2; RMS $e_1$ also split into the left and the right loop):

| Speed (measured) | Controller | RMS $e_1$ [cm] | Max $\lvert e_1 \rvert$ [cm] | RMS $e_1$ left / right loop [cm] | Saturated [%] (right loop) |
|---|---|---|---|---|---|
| 1.0 m/s (0.90) | LQR | 6.4 | 13.7 | 4.7 / 7.5 | 45 (86) |
| | LQG | 6.9 | 11.4 | 7.2 / 6.7 | 47 (85) |
| 1.5 m/s (1.36) | LQR | 7.4 | 14.9 | 5.5 / 8.8 | 60 (98) |
| | LQG | 8.5 | 13.4 | 8.7 / 8.3 | 64 (97) |
| 2.0 m/s (1.83) | LQR | 12.0 | 24.1 | 10.3 / 13.4 | 80 (98) |
| | LQG | 21.5 | 43.9 | 15.0 / 26.1 | 82 (89) |

**Pure pursuit baseline:** the experiments are planned with `run_pure_pursuit_tests.py`; their results will be added here. In simulation, pure pursuit had errors of 3–7 cm on the circle and 5–8 cm on the figure-8 ([Section 3.1](03_1_pure_pursuit.md)).

## Discussion

**1. Both controllers track the paths, with errors of 5–10 cm.** All runs stayed on the 1 m circle and figure-8 for both laps. The errors grow with speed, as expected.

**2. On the circle, the error is a constant offset.** The RMS and the mean of $e_1$ are equal: the car runs a circle of the right shape, 5–10 cm inside the path (positive $e_1$ = left of the path, inside a left turn). The controllers have no integral action, so a constant model error leaves a constant offset. The feedforward assumes the steering angle and the tire behaviour of the model; the real car turns more sharply than the model for the same steering command (in left turns the gyro measured up to 25 % more rotation than the VESC computes from the steering command, [Section 5.4](05_4_hardware_issues.md), issue 7). An integral term on $e_1$, or a recalibrated steering, would remove this offset.

**3. The LQR had smaller errors than the LQG on the car.** In simulation the two were equal ([Section 4.3](04_3_matlab_simulation.md)); on the car the LQG's offset on the circle was about 60 % larger. The LQG predicts the error state with the model, so a model error affects its estimate as well as its feedforward. Its advantage, the filtering of noise, was visible in the steering: on the circle its steering rate was about half that of the LQR (RMS 0.10 vs 0.21 rad/s at 1 m/s).

**4. On the figure-8, the right loop is limited by the steering.** The right-hand steering limit of the car is only 0.263 rad ([Section 5.2](05_2_motor_testing_calibration.md#step-2-steering-servo)). On the right loop the steering was at this limit for 85–98 % of the time, at every speed, so the controller could not correct the error there: the car drifted outside the right loop. At 2 m/s this also disturbed the following left loop, and the LQG's error grew to 21.5 cm RMS (44 cm maximum). The circle (a left turn, limit 0.313 rad) was never saturated.

**5. The car is not the model.** Simulation predicted errors below 0.5 cm ([Section 4.1](04_1_standalone_simulation.md)); the car had 5–20 cm. The main differences are the steering calibration and asymmetric steering range, the speed (about 10 % below the command), the servo and motor dynamics, and the floor. The vehicle parameters are the f1tenth_gym values, not identified for this car.

**6. The errors are measured by the car itself.** The pose comes from wheel speed and gyro dead reckoning ([Section 5.1](05_1_platform_setup.md#odometry-and-heading)). Wheel slip and gyro drift are not included in the logged errors. An external reference (floor markings, video or motion capture) would be needed to measure the true path.

## Summary

- Twelve LQR and LQG experiments were run on the car: a 1 m circle and figure-8 at 1.0, 1.5 and 2.0 m/s, 2 laps each. All completed.
- Both controllers followed the paths with RMS lateral errors of 5–10 cm on the circle and 6–12 cm on the figure-8 (LQG at 2 m/s: 21.5 cm).
- On the car, the LQR was more accurate than the LQG; the LQG gave smoother steering.
- The main limitations were the car, not the controllers: a steering calibration that makes the car turn more sharply than the model (constant offset on the circle), and a right-hand steering limit that saturates the figure-8's right loop.
- Next steps: the pure pursuit baseline experiments, steering recalibration and identification of the vehicle parameters, and integral action on the lateral error.

---

**Previous:** [5.2 Motor Testing and Calibration](05_2_motor_testing_calibration.md) · **Next:** [5.4 Hardware Issues and Challenges](05_4_hardware_issues.md)
