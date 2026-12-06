# 3. Path Tracking Control Approaches

This section presents the three path-tracking controllers of this repository. All of them solve the problem of [Section 2](02_problem_formulation.md): compute the steering angle $\delta$ at every step so that the car follows the reference path.

- **Pure pursuit** is the **baseline**. It is a geometric controller based on the kinematic bicycle model ([Section 1.1](01_1_kinematic_bicycle_model.md)).
- **LQR** and **LQG** are the controllers developed in this project. They are model-based controllers designed on the linear error model ([Section 2.3](02_3_linearization_discretization.md)), which is derived from the dynamic bicycle model ([Section 1.2](01_2_dynamic_bicycle_model.md)).

## Contents

- **[3. Path Tracking Control Approaches](03_control_approaches.md)** (this page): comparison and common structure.
    - **[3.1 Pure Pursuit (Baseline)](03_1_pure_pursuit.md)**: how the baseline works, and why it is limited at higher speeds.
    - **[3.2 LQR Controller](03_2_lqr.md)**: optimal state feedback with curvature feedforward.
    - **[3.3 LQG Controller](03_3_lqg.md)**: a Kalman filter that estimates the error state, combined with the LQR.

## Comparison

| | Pure pursuit (baseline) | LQR | LQG |
|---|---|---|---|
| **Idea** | Steer along the circular arc to a point on the path a fixed distance ahead | Optimal linear state feedback on the error state, plus curvature feedforward | Kalman filter estimates the error state; LQR acts on the estimate |
| **Model** | Kinematic bicycle (wheelbase only) | Linear dynamic error model | Linear dynamic error model |
| **Point that is controlled** | Rear axle | CG | CG |
| **Measurements used** | Pose | Pose, speed, yaw rate (lateral velocity from a no-slip assumption) | Pose, speed, gyro yaw rate |
| **Tuning parameters** | Lookahead distance $L_d$ | Weights $Q$, $R$ | $Q$, $R$, and noise covariances $W$, $V$ |
| **Handles curvature by** | Looking ahead | Feedforward | Feedforward |
| **Main limitation** | Ignores tire slip and vehicle dynamics: errors grow with speed | Needs the full error state, but $\dot e_1$ and $\dot e_2$ are not measured directly | Depends on the model and on the noise tuning |

## Common structure

All controllers are run in the same way, so that their results are directly comparable:

- **Inputs** at each step: the car's pose and velocities, and the reference path.
- **Output:** the steering angle $\delta$, limited to the steering range of the car.
- **Speed:** a constant `target_speed`, held by the motor controller (VESC). The controllers only steer.
- **Rate:** 50 Hz ($T_s$ = 0.02 s).
- **Evaluation:** whatever point a controller regulates, the logged tracking errors are always those of the **CG** ([Section 2.5](02_5_performance_metrics.md)).

**Code structure.** The controller algorithms are plain Python and do not depend on ROS 2. Each ROS 2 node is a small class built on a common base node, which handles the path, odometry, IMU, logging and results.

```text
tracking_core/controllers/
├── pure_pursuit.py          # PurePursuitController
├── lqr.py                   # LQRController
└── lqg.py                   # LQGController (uses LQRController)
ros2_ws/src/tracking_ros/
├── tracking_ros/
│   ├── path_tracking_node.py  # common base node
│   ├── pure_pursuit_node.py
│   ├── lqr_node.py
│   └── lqg_node.py
└── config/
    ├── pure_pursuit.yaml      # controller parameters
    ├── lqr.yaml
    ├── lqg.yaml
    ├── sim.yaml               # platform parameters (simulator)
    └── car.yaml               # platform parameters (real car)
```

Every controller is started with the same launch file, choosing it with `controller:=`, for example in the simulator:

```bash
ros2 launch tracking_ros tracking.launch.py controller:=lqr platform:=sim
```

## References

1. R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed. New York: Springer, 2012. Chapter 3 (lateral control: state feedback, steady-state error, feedforward).
2. R. C. Coulter, "Implementation of the Pure Pursuit Path Tracking Algorithm," Carnegie Mellon University, Robotics Institute, Tech. Rep. CMU-RI-TR-92-01, 1992.
3. F1TENTH / RoboRacer, "Lab 5: SLAM and Pure Pursuit," https://github.com/f1tenth/f1tenth_lab5_template
4. J. M. Snider, "Automatic Steering Methods for Autonomous Automobile Path Tracking," Carnegie Mellon University, Robotics Institute, Tech. Rep. CMU-RI-TR-09-08, 2009.
5. B. D. O. Anderson and J. B. Moore, *Optimal Control: Linear Quadratic Methods*. Englewood Cliffs, NJ: Prentice Hall, 1990.

---

**Previous:** [2.5 Performance Metrics](02_5_performance_metrics.md) · **Next:** [3.1 Pure Pursuit (Baseline)](03_1_pure_pursuit.md)
