# 3.1 Pure Pursuit (Baseline)

> **Pure pursuit is the baseline of this project.** It is the standard path-tracking method of the F1TENTH course (Lab 5 [3]) and is widely used because it is simple and robust. The LQR and LQG controllers ([Sections 3.2](03_2_lqr.md) and [3.3](03_3_lqg.md)) are compared against it.

Pure pursuit [2] "pursues" a goal point on the path a fixed distance ahead of the car. It uses only the car's pose and the wheelbase.

<p align="center">
  <img src="figures/pure_pursuit.svg" alt="Pure pursuit geometry" width="560">
</p>
<p align="center"><em>Figure 3.1: Pure pursuit geometry. The car follows the circular arc through the rear axle and the goal point G at distance L<sub>d</sub>.</em></p>

**How it works.** At every control step:

1. Find the closest point on the path to the **rear axle**.
2. From there, move forward along the path to the **goal point** $G$, at a straight-line distance $L_d$ (the **lookahead distance**) from the rear axle.
3. Compute the lateral offset $y_G$ of the goal point in the car frame ($x$ forward, $y$ left).
4. The circular arc that starts at the rear axle, tangent to the car's heading, and passes through $G$ has curvature

    ```math
    \kappa = \frac{2 y_G}{L_d^2} .
    ```

5. Convert this curvature to a steering angle with the kinematic bicycle model ([Section 1.1](01_1_kinematic_bicycle_model.md)), and limit it to the steering range:

    ```math
    \delta = \operatorname{sat}\big(\arctan(L \kappa)\big).
    ```

**Lookahead distance.** $L_d$ is the only tuning parameter (default 0.8 m). A **short** lookahead tracks more tightly but reacts strongly to small errors, oscillates with noise and delays, and saturates the steering more often. A **long** lookahead steers smoothly but cuts corners where the curvature changes. Optionally, $L_d$ can grow with speed: $L_d = \operatorname{clip}(L_{d,0} + k_v v, L_{d,\min}, L_{d,\max})$.

## Limitations at higher speeds

Pure pursuit is expected to lose accuracy, and may fail to follow the path, at speeds of **2 m/s and above** on the 1 m test paths. This is a known weakness of geometric controllers [4], and the reasons all come from the kinematic basis:

1. **No tire slip.** The steering law $\delta = \arctan(L\kappa)$ assumes the wheels roll without slipping. On a 1 m circle at 2 m/s the lateral acceleration is $v^2/R$ = 4 m/s², about 40 % of the friction limit. The tires then slip noticeably and the car understeers, so the same steering angle produces a wider turn and the car drifts outwards. The error grows roughly with $v^2$.
2. **No vehicle dynamics.** The controller assumes the car's heading responds instantly to the steering. In reality the lateral and yaw motion, and the steering servo (about 0.15–0.2 s delay on our car), lag behind the command. At 2 m/s the car travels 0.3–0.4 m during this delay, about half the lookahead distance, so the corrections arrive late and the car tends to oscillate around the path.
3. **Fixed geometric gain.** The lookahead acts like a fixed feedback gain on the lateral error. A value that works at 1 m/s is too aggressive or too sluggish at another speed; pure pursuit has no model to adjust it.
4. **Corner cutting and steering saturation.** At the figure-8's crossing, the curvature changes sign. The goal point moves to the other loop before the car gets there, so the car cuts the corner and then needs large steering, which saturates.

The LQR and LQG address 1–3 directly: they are designed on the dynamic model (tire slip, lateral and yaw dynamics), use a speed-dependent gain, and add a feedforward term for the curvature.

**Simulation** on the nonlinear model (`experiments/sim_path_tracking.py`, 1 m paths, 2 laps, starting on the path, steering limit 0.36 rad):

| Path | Speed | Pure pursuit RMS $e_1$ | Pure pursuit steering saturated | LQR RMS $e_1$ |
|---|---|---|---|---|
| Circle | 1.0 m/s | 3.0 cm | 0 % | 0.17 cm |
| Circle | 1.5 m/s | 4.7 cm | 0 % | 0.09 cm |
| Circle | 2.0 m/s | 6.7 cm | 0 % | 0.01 cm |
| Figure-8 | 1.0 m/s | 5.0 cm | 6 % | 0.34 cm |
| Figure-8 | 1.5 m/s | 6.1 cm | 11 % | 0.26 cm |
| Figure-8 | 2.0 m/s | 8.2 cm | 17 % | 0.17 cm |

The pure pursuit error more than doubles from 1 to 2 m/s, even in simulation. The simulation has no sensor noise, servo delay or floor slip, so on the real car the difference is expected to be larger. Part of the error at low speed is geometric: pure pursuit keeps its **rear axle** on the circle, so the CG lies about 1.5 cm outside a 1 m circle.

**Implementation and usage.**

| Item | Where |
|---|---|
| Controller | `tracking_core/controllers/pure_pursuit.py`: `PurePursuitController(wheelbase, lookahead=0.8, lookahead_gain=0.0, lookahead_min=0.3, lookahead_max=3.0, max_steer=0.4189)` |
| One step | `.compute(path, x, y, yaw, v)` with the rear-axle pose. Returns a `PurePursuitResult` with `delta`, `kappa`, `lookahead` and the goal point. |
| ROS 2 node | `ros2_ws/src/tracking_ros/tracking_ros/pure_pursuit_node.py`. Publishes the goal point on `/pure_pursuit/goal` (RViz marker). |
| Parameters | `ros2_ws/src/tracking_ros/config/pure_pursuit.yaml`: `lookahead`, `lookahead_gain`, `lookahead_min`, `lookahead_max` |

Example: one step for a car at the start of a 1 m circle, 5 cm to the right of it.

```python
from tracking_core.controllers.pure_pursuit import PurePursuitController
from tracking_core.planning.path_generators import circle
from tracking_core.planning.reference_path import ReferencePath

path = ReferencePath(*circle(radius=1.0)[:2], closed=True)
pp = PurePursuitController(wheelbase=0.3302, lookahead=0.8, max_steer=0.36)

res = pp.compute(path, x=0.0, y=-0.05, yaw=0.0, v=1.0)   # rear-axle pose
print(res.delta, res.goal_x, res.goal_y)
```

Run it in the standalone simulation, or in ROS 2 (simulator or car):

```bash
python3 experiments/sim_path_tracking.py --controllers pure_pursuit lqr --path figure8 --radius 1.0 --speed 2.0
```

```bash
ros2 launch tracking_ros tracking.launch.py controller:=pure_pursuit platform:=sim
```

The baseline experiments on the car (circle and figure-8 at 1.0 and 2.0 m/s) are run with `experiments/run_pure_pursuit_tests.py` ([Section 5.3](05_3_experiments_results.md)).

## References

Numbering as in the [Section 3 reference list](03_control_approaches.md#references).

2. R. C. Coulter, "Implementation of the Pure Pursuit Path Tracking Algorithm," Carnegie Mellon University, Robotics Institute, Tech. Rep. CMU-RI-TR-92-01, 1992.
3. F1TENTH / RoboRacer, "Lab 5: SLAM and Pure Pursuit," https://github.com/f1tenth/f1tenth_lab5_template
4. J. M. Snider, "Automatic Steering Methods for Autonomous Automobile Path Tracking," Carnegie Mellon University, Robotics Institute, Tech. Rep. CMU-RI-TR-09-08, 2009.

---

**Previous:** [3. Path Tracking Control Approaches](03_control_approaches.md) · **Next:** [3.2 LQR Controller](03_2_lqr.md)
