# 2.5 Performance Metrics

All controllers are compared with the same metrics, computed from the logged data of each run. The errors $e_1$ and $e_2$ are the CG errors of [Section 2.1](02_1_path_tracking_problem.md).

**Metrics.** For the $N$ samples $k$ of a run segment:

| Metric | Definition | What it shows |
|---|---|---|
| RMS lateral error | $\sqrt{\frac{1}{N}\sum_k e_{1,k}^2}$ | Overall tracking accuracy (main metric) |
| Max. lateral error | $\max_k \lvert e_{1,k}\rvert$ | Worst deviation, e.g. after a curvature change |
| Mean lateral error | $\frac{1}{N}\sum_k e_{1,k}$ | Steady offset to one side of the path |
| RMS / max. heading error | Same for $e_2$ | Heading accuracy. Includes the unavoidable $e_{2,ss}$ on curves ([Section 2.4](02_4_error_model_properties.md)) |
| RMS / max. steering | Same for $\delta$ | Steering effort |
| RMS steering rate | RMS of $(\delta_k - \delta_{k-1})/T_s$ | Smoothness of the steering (chatter) |
| Steering saturation | Percentage of samples at the steering limit | Whether the path is feasible for the car |
| Mean speed, RMS speed error | Measured $v_x$, and its RMS error to `target_speed` | Whether the car drove at the intended speed |

**Segments.** On the car and in the ROS 2 simulator, the metrics are computed

- for the **full run**, excluding the final stopping phase (speed command 0), and
- for **each lap** of a closed path, using the distance travelled along the path.

Lap 1 starts from standstill, so it includes the start-up. Later laps show the steady tracking performance. When comparing controllers, use the same segment for all of them.

> **On the real car**, the errors are computed from the car's own estimate of its pose (wheel speed and gyro, [Section 5.1](05_1_platform_setup.md#odometry-and-heading)), not from an external measurement. They do not include the drift of this estimate.

**Implementation and usage.**

| Where | What |
|---|---|
| `compute_metrics()` in `ros2_ws/src/tracking_ros/tracking_ros/run_logger.py` | Computes all metrics above, for the full run and for each lap. It does not depend on ROS. |
| `RunLogger.save()` (same file) | Called at the end of every ROS 2 run. Writes `<run>_metrics.json` (machine readable) and `<run>_summary.md` (human readable) in the run's results folder. |
| `experiments/comparative_results_generation.py` | Reads the results of many runs, recomputes the metrics and writes comparison tables and figures. |
| `metrics()` in `experiments/sim_path_tracking.py` | Simplified metrics for the standalone simulation; skips the first 2 s (initial offset transient). |

Compare the runs of a campaign, using lap 1 of each run, at 1.0 and 2.0 m/s:

```bash
python3 experiments/comparative_results_generation.py results/final_report --speeds 1.0 2.0 --segment lap1 --out results/final_report/comparison_lap1
```

`--segment` is `full`, `lapN` (e.g. `lap2`) or `last` (the last completed lap, the default). The tables are written to `<out>/tables/` and the figures to `<out>/figures/`.

Read the metrics of one run in Python:

```python
import json

with open("DBM_LQR_Circle_Vx_1.0mps_metrics.json") as f:
    run = json.load(f)

full = run["metrics"]["full_run"]
lap1 = run["metrics"]["laps"][0]
print(full["rms_e1_m"], lap1["rms_e1_m"], lap1["steering_saturation_pct"])
print(run["metadata"]["controller"])
```

---

**Previous:** [2.4 Properties of the Error Model](02_4_error_model_properties.md) · **Next:** [3. Path Tracking Control Approaches](03_control_approaches.md)
