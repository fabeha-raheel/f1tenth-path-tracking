# 4.1 Standalone Simulation

The standalone simulation runs the controllers on the **nonlinear dynamic bicycle model** in plain Python, without ROS 2. Use it to check that the vehicle models behave as expected and that the controllers track the test paths, before moving to the ROS 2 simulator or the car.

It only needs Python with NumPy, SciPy and Matplotlib ([README, Section 1.2](https://github.com/fabeha-raheel/f1tenth-path-tracking#12-python-dependencies)). All commands are run from the repository root. Every script has a `--help` option.

## How it works

| Part | Implementation |
|---|---|
| Plant ("the car") | `NonlinearDynamicBicycle` ([Section 1.2](01_2_dynamic_bicycle_model.md)): linear tires with a friction limit ($\mu$ = 1.0489), steering limit $\delta_{\max}$ |
| Integration | RK4 with a 1 ms time step |
| Controller | Runs at 50 Hz. The steering command is held constant between two controller steps (zero-order hold). |
| Speed | A proportional speed controller holds the target speed. |
| Measurements | Exact by default. With `--noise`: position noise 5 mm, heading noise 0.005 rad and gyro noise 0.03 rad/s (standard deviations), as on the car. |
| Metrics | True CG errors $e_1$, $e_2$ ([Section 2.5](02_5_performance_metrics.md)), after the first 2 s |
| Parameters | f1tenth_gym values ([Section 1.4](01_4_model_parameters.md)); controller settings as in `config/*.yaml` |

As in the ROS 2 nodes, the LQR and LQG receive the CG error state, and pure pursuit receives the rear-axle pose. The LQG measures only $e_1$, $e_2$ and $\dot e_2$ (from the gyro) and estimates $\dot e_1$ ([Section 3.3](03_3_lqg.md)).

| Script | Purpose |
|---|---|
| `experiments/compare_linear_nonlinear.py` | Step 1: compares the linear and nonlinear vehicle models |
| `experiments/sim_path_tracking.py` | Steps 2 and 3: runs LQR, LQG and pure pursuit on the same path, prints the metrics and saves a figure |
| `experiments/sim_lqr_nonlinear.py` | LQR only, with the option to switch off the curvature feedforward |
| `paths/generate_path.py` | Generates test paths (straight lines, circles, figure eights of any size) |

## Step 1: Verify the vehicle model

The controllers are designed on the **linear** model and tested on the **nonlinear** one. Check that the two agree where they should:

```bash
python3 experiments/compare_linear_nonlinear.py
python3 experiments/compare_linear_nonlinear.py --speed 3.0 --steps 0.05 0.3
```

The script applies the same steering step to both models and plots the lateral velocity and the yaw rate. For a small step the responses are identical. For a large step at high speed they start to differ, because the small-angle approximations no longer hold:

```text
step 0.050 rad at 3.0 m/s: steady yaw rate linear 0.422, nonlinear 0.422 rad/s (0.0 % difference)
step 0.300 rad at 3.0 m/s: steady yaw rate linear 2.533, nonlinear 2.487 rad/s (1.9 % difference)
```

The resulting figure and its discussion are in [Section 1.3](01_3_linearization_discretization.md).

## Step 2: Verify the controllers

Run the three controllers on a test path:

```bash
# Default: figure eight of radius 1.5 m, 1 m/s, starting 0.3 m left of the path
python3 experiments/sim_path_tracking.py

# Circle of radius 1 m, starting 0.3 m off the path: watch the error converge
python3 experiments/sim_path_tracking.py --path circle --radius 1.0 --speed 1.5 --show
```

A controller works if:

- the lateral error $e_1$ converges after the initial offset, without oscillating;
- on a circle, $e_1$ settles close to zero for the LQR and LQG (feedforward), while the heading error $e_2$ settles to a constant, non-zero value ([Section 2.4](02_4_error_model_properties.md));
- the steering stays mostly inside the limit (the `saturated` column).

The figure (`path_tracking_comparison.png` by default, or the file given with `--out`) shows the trajectories, $e_1$, $e_2$ and the steering command of every controller.

## Step 3: Reproduce the hardware test conditions

The car experiments use the 1 m paths from `paths/`, 2 laps, 1.0 to 2.0 m/s, start on the path, and the car's steering limit of 0.36 rad. Add `--noise` to include sensor noise:

```bash
python3 experiments/sim_path_tracking.py --path-file paths/figure8_r1.0m.csv --speed 2.0 \
    --laps 2 --e1-init 0 --max-steer 0.36 --noise --out figure8_2mps.png
```

Output:

```text
Path: figure8_r1.0m (closed, 2 lap(s)), speed 2.0 m/s, initial offset 0.0 m, with measurement noise  (metrics after the first 2 s)
     controller |   RMS e1 [cm] | max |e1| [cm] |  RMS e2 [rad] | saturated [%] |      time [s]
            LQR |         0.207 |         1.017 |         0.109 |        16.168 |        13.340
            LQG |         0.353 |         1.463 |         0.110 |         3.898 |        13.320
   Pure pursuit |         8.164 |        13.149 |         0.149 |        15.948 |        13.900
```

Results for the three test speeds on the figure eight (RMS $e_1$ in cm, steering saturated in %):

| Speed | Pure pursuit | LQR | LQG |
|---|---|---|---|
| 1.0 m/s | 5.07 (6 %) | 0.38 (4 %) | 0.38 (0 %) |
| 1.5 m/s | 6.12 (12 %) | 0.26 (8 %) | 0.30 (0 %) |
| 2.0 m/s | 8.16 (16 %) | 0.21 (16 %) | 0.35 (4 %) |

How to read the results:

- **Pure pursuit** has an error of several centimetres that grows with speed, because it ignores the tire slip ([Section 3.1](03_1_pure_pursuit.md)).
- **LQR and LQG** stay below 0.5 cm RMS. The model is almost exact here, so this is the best case.
- With noise, the **LQR** passes the gyro noise straight to the steering, so the command often hits the limit. The **LQG** filters the measurements and saturates much less, for a similar error.

## Step 4: Try a race-track centerline

Any CSV file with $x, y$ in the first two columns can be used as the path. For example, the centerline of the Levine track (61.8 m), which comes with the ROS 2 simulator ([Section 4.2](04_2_ros2_simulation.md)):

```bash
python3 experiments/sim_path_tracking.py --noise --speed 2.0 \
    --path-file ~/sim_ws/src/f1tenth_gym_ros/maps/levine_centerline.csv
```

```text
     controller |   RMS e1 [cm] | max |e1| [cm] |  RMS e2 [rad] | saturated [%] |      time [s]
            LQR |         0.125 |         0.406 |         0.028 |         0.385 |        31.120
            LQG |         0.160 |         0.705 |         0.028 |         0.386 |        31.080
   Pure pursuit |         2.217 |         7.986 |         0.046 |         0.000 |        31.100
```

Levine is easier than the 1 m test paths: its tightest corners have a radius of about 0.9 m, but most of the lap is straight.

## Main options

| Option | Meaning | Default |
|---|---|---|
| `--controllers` | Any of `lqr`, `lqg`, `pure_pursuit` | all three |
| `--path`, `--radius` | Synthetic path: `circle`, `figure8` or `straight`, and its radius [m] | `figure8`, 1.5 |
| `--path-file` | CSV path file (overrides `--path`) | none |
| `--speed`, `--laps` | Target speed [m/s], laps of a closed path | 1.0, 1 |
| `--e1-init` | Initial lateral offset of the CG [m] | 0.3 |
| `--max-steer` | Steering limit [rad] (car: 0.36) | 0.4189 |
| `--noise`, `--seed` | Measurement noise on/off, and its random seed | off, 0 |
| `--lqr-q`, `--lqr-r` | LQR weights (also used by the LQG) | 10 0 1 0, 1 |
| `--lqg-w`, `--lqg-v` | Kalman filter noise covariances | as in `lqg.yaml` |
| `--pp-lookahead` | Pure pursuit lookahead distance [m] | 0.8 |
| `--out`, `--show` | Output figure, and show it in a window | `path_tracking_comparison.png` |

Examples for tuning:

```bash
python3 experiments/sim_path_tracking.py --controllers lqr --lqr-q 20 0 2 0 --lqr-r 1
python3 experiments/sim_path_tracking.py --controllers pure_pursuit --pp-lookahead 0.6
python3 experiments/sim_lqr_nonlinear.py --path figure8 --speed 2.0 --no-feedforward
```

## Limitations

The standalone simulation has no actuator dynamics (the steering and the motor react instantly), no communication delay, and the "car" has exactly the parameters the controllers assume. It shows the best case for each controller. The ROS 2 simulator ([Section 4.2](04_2_ros2_simulation.md)) uses its own vehicle model, and the car ([Section 5](05_hardware.md)) adds all the real effects.

---

**Previous:** [4. Simulation Setup and Testing](04_simulation.md) · **Next:** [4.2 ROS 2 Simulation](04_2_ros2_simulation.md)
